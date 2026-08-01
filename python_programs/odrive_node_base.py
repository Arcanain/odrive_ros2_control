#!/usr/bin/env python3
"""ODrive を使う rclpy ノードの共通部分。

odrive_link.py が「USB 接続の状態機械」（rclpy 非依存）を担当するのに対し、
こちらは「ROS ノードとして ODrive を安全に扱う」側を担当する:

    * ROS パラメータの宣言と検証
    * arm 手順（ウォッチドッグの有効化順序、エラークリア順序、再基準化）
    * 毎 tick の USB I/O（指令書き込み・feed・位置読み出し・健全性確認）
    * cmd_vel デッドマン
    * 位置差分からの twist 生成（vel_estimate は使わない）
    * 終了時の disarm

これらは実機で何度も踏み抜いた順序依存の塊なので、ノード 7 本にコピーせず
1 箇所に置く。各ノードは自分固有の部分（車体寸法、odom/TF の出し方、
IMU や GPS の扱い）だけを持つ。

使い方:

    class MyNode(OdriveNodeBase, Node):
        def __init__(self):
            super().__init__('my_node')
            ... 車体寸法・odom メッセージ・publisher の初期化 ...
            self.init_odrive_link()          # パラメータ宣言 + 接続開始
            self.timer = self.create_timer(0.05, self.update)

        def callback_vel(self, msg):
            self.target_linear_vel = msg.linear.x
            self.target_angular_vel = msg.angular.z
            self.note_cmd_vel()              # デッドマン用

        def update(self):
            current_time = self.get_clock().now().to_msg()
            pos_sample = self.odrive_tick()  # 切断中は None
            self.calcodom(current_time, pos_sample)

        def fini(self):
            self.fini_odrive()

必要な属性（init_odrive_link() より前に設定しておくこと）:
    tire_tread, tire_circumference, encoder_cpr,
    target_linear_vel, target_angular_vel, old_pos_r, old_pos_l, vel_r, vel_l
"""
import collections
import time
import traceback

from odrive.enums import AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE

from python_programs.odrive_link import OdriveLink, COMM_ERRORS


class OdriveNodeBase(object):
    """ODrive ノードの共通実装（rclpy.node.Node と多重継承して使う mixin）。"""

    # ------------------------------------------------------------------
    # 初期化
    # ------------------------------------------------------------------
    def init_odrive_link(self, timer_period=0.05):
        """パラメータを宣言し、バックグラウンド接続を開始する。

        ブロックしない。ODrive が繋がっていなくてもノードは即座に spin へ
        入り、odom/TF の配信を始める。接続と arm はワーカースレッドが行う。
        """
        self._timer_period = timer_period

        self.declare_parameter('watchdog_timeout', 0.5)  #[s] ODrive hardware watchdog
        self.declare_parameter('serial_number', '')      # '' = accept any ODrive
        self.declare_parameter('find_timeout', 5.0)      #[s] per find_any() attempt
        self.declare_parameter('cmd_vel_timeout', 0.5)   #[s] deadman; 0 = disabled
        # twist の移動平均 tick 数（20Hz なので 5 = 0.25 秒窓、遅れ約 0.13 秒）。
        # 実機実測 (0.15 m/s 走行時 / linear std, angular std):
        #    vel_estimate 使用 (旧)  0.058, 0.166   応答 0.18s
        #    window=1  (平均なし)    0.070, 0.220   応答 0.22s
        #    window=5                0.0092, 0.0442 応答 0.43s   <- 既定
        #    window=10               0.0054, 0.0246 応答 0.57s
        # ノイズを更に下げたければ 10、応答を優先するなら 1〜3。
        self.declare_parameter('vel_filter_window', 5)

        self.watchdog_timeout = float(
            self.get_parameter('watchdog_timeout').value)
        serial_number = str(self.get_parameter('serial_number').value)
        find_timeout = float(self.get_parameter('find_timeout').value)

        # 制御周期の 5 tick を下回るとジッタで誤トリップする
        min_watchdog = 5.0 * timer_period
        if self.watchdog_timeout < min_watchdog:
            self.get_logger().warn(
                "watchdog_timeout %.3fs is below 5 control periods; clamping to %.2fs"
                % (self.watchdog_timeout, min_watchdog))
            self.watchdog_timeout = min_watchdog

        self.cmd_vel_timeout = float(
            self.get_parameter('cmd_vel_timeout').value)
        if self.cmd_vel_timeout < 0.0:
            self.cmd_vel_timeout = 0.0
        if self.cmd_vel_timeout == 0.0:
            self.get_logger().warn(
                "cmd_vel_timeout=0 -> deadman DISABLED. "
                "テレオペやプランナが落ちてもロボットは最後の指令で走り続けます")
        elif self.cmd_vel_timeout < 0.2:
            self.get_logger().warn(
                "cmd_vel_timeout %.2fs is short; 10Hz 配信だと 1-2 発の取りこぼしで"
                " 停止します" % self.cmd_vel_timeout)
        # 単調時計を使う。NTP による実時計の飛びで誤トリップ/検知漏れを
        # 起こさせないため（安全機能なので実時刻との一致は不要）。
        self._last_cmd_time = None
        self._cmd_stale = False

        # twist は位置差分の移動平均から作る（詳細は _windowed_velocity）。
        # window+1 サンプル保持し、区間の実経過時間で割る。
        self.vel_filter_window = max(1, int(
            self.get_parameter('vel_filter_window').value))
        self._vel_window = collections.deque(maxlen=self.vel_filter_window + 1)

        self._tick = 0
        self._last_gen = -1

        self.link = OdriveLink(self.get_logger(), self._arm_odrive,
                               serial_number=serial_number,
                               find_timeout=find_timeout)
        self.link.start()

    def odrive_setup(self):
        """Deprecated: 接続と arm はバックグラウンドリンクが担当する。

        旧 main() が呼んでいたので、外部から呼ばれても壊れないよう残す。
        """
        self.get_logger().warn(
            "odrive_setup() is a no-op; the link arms asynchronously")

    # ------------------------------------------------------------------
    # cmd_vel デッドマン
    # ------------------------------------------------------------------
    def note_cmd_vel(self):
        """cmd_vel を受信したことを記録する。callback_vel から呼ぶ。"""
        self._last_cmd_time = time.monotonic()

    def _check_cmd_vel_timeout(self):
        """cmd_vel が途絶えたら指令をゼロにする（デッドマン）。

        ODrive のハードウェアウォッチドッグは USB が生きている限り
        odrive_tick() が feed し続けるので、「テレオペやプランナだけが
        落ちた」ケースを検知できない。実機でも publisher を止めた後も
        ロボットが 0.23 m/s で回り続けることを確認している。その穴を塞ぐ。

        CLOSED_LOOP のまま速度 0 を指令する（IDLE には落とさない）。保持
        トルクが残るので、斜面で勝手に転がり出すことがない。
        """
        if self.cmd_vel_timeout <= 0.0:
            return                      # 明示的に無効化されている
        if self._last_cmd_time is None:
            return                      # まだ一度も受信していない（起動直後）

        age = time.monotonic() - self._last_cmd_time
        if age < self.cmd_vel_timeout:
            if self._cmd_stale:
                self._cmd_stale = False
                self.get_logger().info("cmd_vel resumed")
            return

        if not self._cmd_stale:
            self._cmd_stale = True
            self.get_logger().warn(
                "cmd_vel stale for %.2fs -> stopping (deadman)" % age)
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0

    # ------------------------------------------------------------------
    # arm（OdriveLink のワーカースレッドから呼ばれる）
    # ------------------------------------------------------------------
    def _arm_odrive(self, odrv, first):
        """例外を投げるとその接続は破棄され、リンクが再試行する。"""
        axes = (odrv.axis0, odrv.axis1)

        # 1. 触る前に状態を記録。診断ログの整形ミスで arm 全体を失敗させ、
        #    無限リトライに落とさないよう独立してガードする。
        try:
            self.get_logger().info(
                "ODrive serial=%s vbus=%.1fV a0.err=0x%x a1.err=0x%x "
                "m0=0x%x m1=0x%x e0=0x%x e1=0x%x"
                % (format(odrv.serial_number, 'X'), odrv.vbus_voltage,
                   axes[0].error, axes[1].error,
                   axes[0].motor.error, axes[1].motor.error,
                   axes[0].encoder.error, axes[1].encoder.error))
        except COMM_ERRORS:
            raise                       # 通信断はリンク側に処理させる
        except Exception as e:
            self.get_logger().warn("could not read ODrive diagnostics: %r" % (e,))

        # 2. 再設定中に絶対に回さない。
        #    input_vel はウォッチドッグのトリップではリセットされない。断線後も
        #    ODrive は最後の指令速度を保持しているので、ゼロにせず再 arm すると
        #    ロボットが断線前の速度に飛びかかる。
        for ax in axes:
            ax.requested_state = AXIS_STATE_IDLE
            ax.controller.input_vel = 0.0

        # 2b. ★ウォッチドッグを「先に」止める。
        #     有効かつカウンタ切れのまま clear_errors() すると、ファームは
        #     次の制御周期(8kHz)で即座に 0x800 を再ラッチするため、
        #     CLOSED_LOOP_CONTROL が永久に拒否される。
        #     切断中は feed が止まるので、再接続時のボードは必ずこの状態。
        #     実機で発見: clear_errors() 直後に errors=0x800/0x800 のままで
        #     arm が延々失敗した。
        for ax in axes:
            ax.config.enable_watchdog = False

        # 3. ラッチしたエラーをクリア。WATCHDOG_TIMER_EXPIRED は axis.error だが
        #    瞬停では motor/encoder 側にもラッチする。どれか一つでも非ゼロだと
        #    CLOSED_LOOP_CONTROL は拒否される。
        try:
            odrv.clear_errors()                 # 0.5.1+
        except AttributeError:
            odrv.error = 0
            for ax in axes:
                ax.error = 0
                ax.motor.error = 0
                ax.encoder.error = 0
                ax.controller.error = 0
                ax.sensorless_estimator.error = 0

        # 3b. 実際にクリアできたか確認する。ここが 0 にならないなら、上で
        #     ウォッチドッグを止め損ねているか、モータ/エンコーダ側の実エラー
        #     （過電流・断線など）。"closed-loop refused" より原因が分かる。
        residual = [(i, ax.error, ax.motor.error, ax.encoder.error)
                    for i, ax in enumerate(axes)
                    if ax.error or ax.motor.error or ax.encoder.error]
        if residual:
            raise RuntimeError(
                "errors did not clear: "
                + "; ".join("axis%d axis=0x%x motor=0x%x enc=0x%x" % r
                            for r in residual))

        # 4. エンコーダのゼロ化は初回接続のみ。再接続ではやらない
        if first:
            axes[0].encoder.set_linear_count(0)
            axes[1].encoder.set_linear_count(0)

        # 5. ウォッチドッグ: timeout -> feed -> enable。
        #    カウンタは電源投入直後 0 なので、feed せずに enable すると即トリップする。
        for ax in axes:
            ax.config.watchdog_timeout = self.watchdog_timeout
            ax.watchdog_feed()
            ax.config.enable_watchdog = True

        # 6. arm して検証。requested_state はあくまで「要求」で、エラーが
        #    ラッチしたままだと軸は黙って IDLE に落ちる。
        for ax in axes:
            ax.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL

        armed = False
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            for ax in axes:
                ax.watchdog_feed()      # このポーリング中もウォッチドッグは生きている
            if all(ax.current_state == AXIS_STATE_CLOSED_LOOP_CONTROL for ax in axes):
                armed = True
                break
            time.sleep(0.05)
        if not armed:
            # エンコーダエラーで落ち続ける場合は ODrive 自体が再起動している。
            # ENCODER_OFFSET_CALIBRATION の自動実行はしない（モータが回るため）。
            raise RuntimeError(
                "closed-loop refused: states=%d/%d errors=0x%x/0x%x enc=0x%x/0x%x"
                % (axes[0].current_state, axes[1].current_state,
                   axes[0].error, axes[1].error,
                   axes[0].encoder.error, axes[1].encoder.error))

        # 7. 再基準化は最後。初回差分が ~0 になり x/y/theta は無傷で引き継がれる。
        #    ODrive が電源断していれば pos_estimate は ~0 で返るが、それを基準に
        #    取り直すので差分はやはり ~0 になる。古い基準を保持すると x/y に
        #    巨大な偽ジャンプが入る。
        #    ロック不要: link はこの関数が返ってから初めて odrv を公開するので、
        #    odrive_tick() はまだ切断側の分岐にいて old_pos_* に触れない。
        self.old_pos_r = self.encoder_cpr * axes[0].encoder.pos_estimate
        self.old_pos_l = self.encoder_cpr * axes[1].encoder.pos_estimate
        self.vel_r = 0.0
        self.vel_l = 0.0
        self.on_odrive_rebaseline()

    def on_odrive_rebaseline(self):
        """再基準化フック。ODrive 以外の基準を持つノードが上書きする。

        既定では何もしない。IMU でヨーを積分するノードは、切断期間の回転が
        再接続直後の 1 tick にまとめて乗らないよう pre_imu_yaw を進める。
        """

    def _on_link_down(self, reason):
        """executor スレッド専用。"""
        if self.link.report_failure(self._last_gen, reason):
            # 古い指令を捨てる。再接続時に断線前の速度で走り出さないように。
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

    # ------------------------------------------------------------------
    # 毎 tick の USB I/O
    # ------------------------------------------------------------------
    def odrive_tick(self):
        """指令を書き、feed し、位置を読む。

        戻り値は (pos_r_turn, pos_l_turn)。切断中・通信失敗時は None なので、
        呼び出し側の calcodom() は姿勢を凍結して配信だけ継続すること。
        USB I/O をここに集約しているので、calcodom() は純粋な計算＋配信になり
        「切断中に odom/TF が止まる」ことが構造的に起きない。
        """
        # 指令が古くなっていれば、USB へ書く前にゼロにする
        self._check_cmd_vel_timeout()
        # 1 tick に 1 回だけ。以降は必ずローカルの odrv を使う（tick 途中で
        # ハンドルが差し替わると新旧が混在するため）。
        odrv, self._last_gen = self.link.acquire()

        if odrv is None:
            self.get_logger().warn("ODrive disconnected; holding pose and stopping",
                                   throttle_duration_sec=5.0)
            return None

        right_vel, left_vel = self.calc_relative_vel(self.target_linear_vel,
                                                     self.target_angular_vel)
        try:
            odrv.axis0.controller.input_vel = right_vel
            odrv.axis1.controller.input_vel = -left_vel
            # feed は指令の「後」。書き込みが失敗したら feed もされず、
            # ODrive 側が我々を止めてくれる。
            odrv.axis0.watchdog_feed()
            odrv.axis1.watchdog_feed()

            # vel_estimate は読まない。Hall + cpr=90 では PLL 推定が
            # 暴れるため、twist は pos_estimate の差分から作る
            # （_windowed_velocity）。USB 往復も 2 回減る。
            pos_sample = (odrv.axis0.encoder.pos_estimate,
                          odrv.axis1.encoder.pos_estimate)

            self._tick = (self._tick + 1) % 20
            if self._tick == 0:     # 約 1 Hz のヘルスチェック
                # USB は生きているが軸が IDLE に落ちたケースを拾う。
                # これがないと通信は正常なのに一生動かない状態になる。
                s0 = odrv.axis0.current_state
                s1 = odrv.axis1.current_state
                if (s0 != AXIS_STATE_CLOSED_LOOP_CONTROL or
                        s1 != AXIS_STATE_CLOSED_LOOP_CONTROL):
                    self.get_logger().error(
                        "axis left closed loop (%d/%d, err 0x%x/0x%x) -> re-arm"
                        % (s0, s1, odrv.axis0.error, odrv.axis1.error))
                    self._on_link_down("axis not armed")
            return pos_sample
        except COMM_ERRORS as e:
            self._on_link_down(e)
            return None
        except (SystemExit, KeyboardInterrupt):
            raise
        except BaseException as e:
            # ★フォールバック。libfibre は通信断で素の Exception や
            #   ctypes.ArgumentError、切断後の EmptyInterface 由来の
            #   AttributeError / TypeError も投げるため、COMM_ERRORS を
            #   網羅することは原理的にできない。ここで取りこぼすとタイマー
            #   コールバックの例外が executor まで抜けて rclpy.spin() が死に、
            #   ノードごと落ちる（実機の抜線でこれが起きた）。
            #   想定外の型はトレースバック付きで残し、バグを隠さない。
            #   切断遷移後は odrv が None になるので 1 回しか出ない。
            #
            # ★★ ログ出力自体も try で包む。
            #    ここは「例外でノードを殺さない」ための最後の砦なので、
            #    砦の中で例外を出したら意味がない。実際に一度やらかした:
            #    rclpy のロガーは logging モジュールと違い exc_info= を
            #    受け付けず、TypeError を投げてノードが落ちた。USB リセット
            #    1 回目で再現し、モータが止まったまま復帰しなくなる。
            try:
                self.get_logger().error(
                    "unexpected error in USB block (%s); treating as link down\n%s"
                    % (type(e).__name__, traceback.format_exc()))
            except BaseException:
                pass
            self._on_link_down(e)
            return None

    def calc_relative_vel(self, target_linear_vel, target_angular_vel):
        # Convert to each circumferential velocity
        circumferential_right_vel = target_linear_vel + (self.tire_tread / 2.0) * target_angular_vel #[m/s]
        circumferential_left_vel  = target_linear_vel - (self.tire_tread / 2.0) * target_angular_vel #[m/s]

        # Convert to each rotational velocity
        right_vel = circumferential_right_vel / self.tire_circumference #[turn/s]
        left_vel  = circumferential_left_vel / self.tire_circumference  #[turn/s]

        return right_vel, left_vel

    # ------------------------------------------------------------------
    # twist
    # ------------------------------------------------------------------
    def push_velocity_sample(self, d, th):
        """1 tick 分の移動量を窓に積む。calcodom の接続時分岐から呼ぶ。"""
        self._vel_window.append((time.monotonic(), d, th))

    def reset_velocity_window(self):
        """切断時に窓を捨てる。

        残すと再接続時に「切断期間をまたいだ移動量 / 短い経過時間」という
        巨大な速度が 1 発出る。
        """
        self._vel_window.clear()
        self.vel_r = 0.0
        self.vel_l = 0.0

    def _windowed_velocity(self):
        """位置差分の移動平均から twist を求める。

        ODrive の encoder.vel_estimate は使わない。Hall + cpr=90 では PLL
        推定が暴れ、実機実測で「静止中なのに」linear std 0.165 m/s /
        angular std 0.53 rad/s（±30°/s 相当）のノイズが乗った。同じ区間で
        pos_estimate 由来の pose は 6.7 秒で 0.0068 m しか動いておらず、
        位置信号は正確だった。

        したがって pose 積分に使っている d/th をそのまま平均する。利点:
          * ノイズ源そのものを使わない（フィルタで後追いするより素直）
          * publish する twist の積分が pose と厳密に一致する
          * vel_estimate の読み取り 2 回分の USB 往復が不要になる
        代償はウィンドウ長の半分の遅れ（既定 5 tick = 0.25s -> 約 0.13s）。
        vel_filter_window=1 で平均なし（1 count = 7mm の量子化がそのまま
        ±0.14 m/s のノイズになるので実用外）、10 でより滑らか。
        """
        w = self._vel_window
        if len(w) < 2:
            return 0.0, 0.0
        span = w[-1][0] - w[0][0]
        if span <= 1e-6:
            return 0.0, 0.0
        # w[0] は区間の「入口」なので、その中身は前区間の移動量。除外する。
        sum_d = 0.0
        sum_th = 0.0
        for i in range(1, len(w)):
            sum_d += w[i][1]
            sum_th += w[i][2]
        return sum_d / span, sum_th / span

    # ------------------------------------------------------------------
    # 終了
    # ------------------------------------------------------------------
    def fini_odrive(self):
        self.get_logger().info("shutdown...")

        # 1. 制御 tick を先に止める（disarm と input_vel 書き込みを競合させない）
        try:
            self.timer.cancel()
        except Exception:
            pass

        # 2. worker を停止・join してから残ったハンドルを受け取る。
        #    先に join しないと、モータをゼロにした直後に worker が新しい
        #    ハンドルを arm して公開し、終了後もロボットが生きたまま残る。
        odrv = self.link.stop(join_timeout=4.0)
        if odrv is None:
            self.get_logger().warn("ODrive not connected at shutdown; nothing to disarm")
            return

        # 3. 速度ゼロ -> IDLE -> ウォッチドッグ無効化 の順。先に無効化すると、
        #    途中でハングしたときにウォッチドッグなしでモータが回ったまま残る。
        #    各ステップを独立にガードし、axis0 の失敗で axis1 を飛ばさない。
        steps = (
            ("a0 vel",  lambda: setattr(odrv.axis0.controller, "input_vel", 0.0)),
            ("a1 vel",  lambda: setattr(odrv.axis1.controller, "input_vel", 0.0)),
            ("a0 idle", lambda: setattr(odrv.axis0, "requested_state", AXIS_STATE_IDLE)),
            ("a1 idle", lambda: setattr(odrv.axis1, "requested_state", AXIS_STATE_IDLE)),
            ("a0 wdog", lambda: setattr(odrv.axis0.config, "enable_watchdog", False)),
            ("a1 wdog", lambda: setattr(odrv.axis1.config, "enable_watchdog", False)),
        )
        for label, step in steps:
            try:
                step()
            except (SystemExit, KeyboardInterrupt):
                raise
            except BaseException as e:
                # libfibre は asyncio.CancelledError (BaseException 派生) も投げる
                self.get_logger().warn("fini %s failed: %r" % (label, e))


def run_odrive_node(node_class, args=None):
    """ODrive ノードの共通 main()。

    Ctrl-C でも必ず fini() を通す。旧実装は KeyboardInterrupt を捕まえて
    いなかったため、終了時にトレースバックが出ていた。
    """
    import rclpy
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.fini()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
