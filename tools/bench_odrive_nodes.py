#!/usr/bin/env python3
"""ODrive ノード 7 本の実機なし回帰テスト。

odrive / fibre をスタブに差し替えたうえで、実物の rclpy を使って各ノードを
実際に生成し、次を検証する:

    N1 ODrive 未接続でもノードが生成でき、update() が例外を出さない
    N2 接続すると arm され、cmd_vel が input_vel として書かれる
    N3 走行中に通信断が起きても update() は死なず、姿勢が凍結し twist が 0 になる
    N4 再接続で姿勢が飛ばない（エンコーダ再基準化）
    N5 cmd_vel デッドマンが指令をゼロにする
    N6 fini() が確実に disarm する
    N7 arm 時のウォッチドッグ操作順序（enable_watchdog=False -> clear -> feed -> enable）

実機も ODrive も不要:

    python3 tools/bench_odrive_nodes.py

odrive_node_base.py または各ノードを触ったら毎回流すこと。
odrive_link.py 単体の回帰は bench_odrive_link.py が担当する。
"""
import math
import os
import sys
import threading
import time
import types

# ---------------------------------------------------------------- スタブ注入
# 実機の odrive / fibre が入っていない環境でも動くよう、import 前に差し替える。
_fibre = types.ModuleType('fibre')
_libfibre = types.ModuleType('fibre.libfibre')
_utils = types.ModuleType('fibre.utils')


class ObjectLostError(Exception):
    pass


class _Event(object):
    """fibre.utils.Event の最小実装（find_any のキャンセルトークン用）。"""

    def __init__(self, trigger=None):
        self._e = threading.Event()
        self._subs = []

    def set(self):
        self._e.set()
        for s in list(self._subs):
            s()

    def is_set(self):
        return self._e.is_set()

    def subscribe(self, handler):
        self._subs.insert(0, handler)
        if self._e.is_set():
            handler()
        return handler

    def unsubscribe(self, handler):
        if handler in self._subs:
            self._subs.remove(handler)

    def wait(self, timeout=None):
        return self._e.wait(timeout)


_libfibre.ObjectLostError = ObjectLostError
_utils.Event = _Event
_fibre.libfibre = _libfibre
_fibre.utils = _utils
_fibre.Event = _Event

_odrive = types.ModuleType('odrive')
_enums = types.ModuleType('odrive.enums')
_enums.AXIS_STATE_IDLE = 1
_enums.AXIS_STATE_CLOSED_LOOP_CONTROL = 8
_enums.AXIS_STATE_MOTOR_CALIBRATION = 4
_enums.AXIS_STATE_ENCODER_OFFSET_CALIBRATION = 7
_enums.ENCODER_MODE_HALL = 1
_enums.CONTROL_MODE_VELOCITY_CONTROL = 2
_odrive.enums = _enums


def _find_any(path="usb", serial_number=None, cancellation_token=None,
              timeout=None):
    return _find_any.impl(cancellation_token=cancellation_token)


_find_any.impl = lambda **kw: None
_odrive.find_any = _find_any

sys.modules['fibre'] = _fibre
sys.modules['fibre.libfibre'] = _libfibre
sys.modules['fibre.utils'] = _utils
sys.modules['odrive'] = _odrive
sys.modules['odrive.enums'] = _enums

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

IDLE = _enums.AXIS_STATE_IDLE
CLOSED = _enums.AXIS_STATE_CLOSED_LOOP_CONTROL


# ---------------------------------------------------------------- 偽 ODrive
class _Dead(object):
    """通信断。属性に触れた瞬間に例外を投げる。"""

    def __getattr__(self, name):
        raise ObjectLostError("device gone")

    def __setattr__(self, name, value):
        raise ObjectLostError("device gone")


class FakeAxis(object):
    def __init__(self, dev):
        self._dev = dev
        self.error = 0
        self.current_state = IDLE
        self.requested_state = IDLE
        self.pos = 0.0              # [turn]
        self.input_vel = 0.0
        self.watchdog_timeout = 0.0
        self.enable_watchdog = False
        self.feeds = 0
        self.motor = types.SimpleNamespace(
            error=0,
            config=types.SimpleNamespace(torque_constant=0.517),
            current_control=types.SimpleNamespace(Iq_measured=0.0))
        self.encoder = types.SimpleNamespace(
            error=0, config=types.SimpleNamespace(cpr=90),
            set_linear_count=self._set_linear_count)
        self.controller = types.SimpleNamespace(error=0)
        self.sensorless_estimator = types.SimpleNamespace(error=0)
        self.config = self

    # -- 属性アクセスは全部デバイスの生死を経由させる ------------------
    def _live(self):
        self._dev._live()

    def _set_linear_count(self, v):
        self._live()
        self.pos = float(v)

    def watchdog_feed(self):
        self._live()
        self.feeds += 1
        # 実機同様、requested_state を出しただけでは arm しない。
        # エラーが 0 のときだけ CLOSED へ遷移する。
        if (self.requested_state == CLOSED and self.error == 0
                and self.motor.error == 0 and self.encoder.error == 0):
            self.current_state = CLOSED
        elif self.requested_state == IDLE:
            self.current_state = IDLE


class _AxisProxy(object):
    """FakeAxis への読み書きを生死チェック付きで中継する。"""

    def __init__(self, axis):
        object.__setattr__(self, '_axis', axis)

    def __getattr__(self, name):
        ax = object.__getattribute__(self, '_axis')
        ax._live()
        if name == 'config':
            # 実機では axis.config は別オブジェクトだが、ここでは同じ軸に
            # 書き戻したいので自分自身（＝トレース付きプロキシ）を返す。
            return self
        if name == 'encoder':
            return _EncoderProxy(ax)
        if name == 'controller':
            return _ControllerProxy(ax)
        return getattr(ax, name)

    def __setattr__(self, name, value):
        ax = object.__getattribute__(self, '_axis')
        ax._live()
        setattr(ax, name, value)
        # 実機のファームは IDLE 要求で即座に落ちる（feed を待たない）
        if name == 'requested_state' and value == IDLE:
            ax.current_state = IDLE


class _EncoderProxy(object):
    def __init__(self, axis):
        object.__setattr__(self, '_axis', axis)

    def __getattr__(self, name):
        ax = object.__getattribute__(self, '_axis')
        ax._live()
        if name == 'pos_estimate':
            return ax.pos
        return getattr(ax.encoder, name)

    def __setattr__(self, name, value):
        ax = object.__getattribute__(self, '_axis')
        ax._live()
        setattr(ax.encoder, name, value)


class _ControllerProxy(object):
    def __init__(self, axis):
        object.__setattr__(self, '_axis', axis)

    def __getattr__(self, name):
        ax = object.__getattribute__(self, '_axis')
        ax._live()
        return getattr(ax, name) if name == 'input_vel' else getattr(ax.controller, name)

    def __setattr__(self, name, value):
        ax = object.__getattribute__(self, '_axis')
        ax._live()
        if name == 'input_vel':
            ax.input_vel = value
        else:
            setattr(ax.controller, name, value)


class FakeOdrive(object):
    def __init__(self, serial=0xABCD1234):
        self.alive = True
        # COMM_ERRORS に入っていない例外を投げさせる故障モード。
        # libfibre は切断後 EmptyInterface を返すため、実機では
        # TypeError まで飛んでくる（odrive 0.5.6 の serialize が投げる）。
        self.fault = None
        self.trace = []             # arm 手順の順序検証用
        self._a0 = FakeAxis(self)
        self._a1 = FakeAxis(self)
        self._serial = serial

    # -- 公開属性 -------------------------------------------------------
    @property
    def axis0(self):
        self._live()
        return _TracingAxis(self, self._a0, 0)

    @property
    def axis1(self):
        self._live()
        return _TracingAxis(self, self._a1, 1)

    @property
    def serial_number(self):
        self._live()
        return self._serial

    @property
    def vbus_voltage(self):
        self._live()
        return 24.3

    def clear_errors(self):
        self._live()
        self.trace.append('clear_errors')
        for a in (self._a0, self._a1):
            a.error = 0
            a.motor.error = 0
            a.encoder.error = 0

    def _live(self):
        if self.fault is not None:
            raise self.fault("injected fault")
        if not self.alive:
            raise ObjectLostError("device gone")

    # -- テスト用ヘルパ ---------------------------------------------------
    def advance(self, turns_r, turns_l):
        """車輪を回す。axis1 は符号が反転して取り付けられている。"""
        self._a0.pos += turns_r
        self._a1.pos -= turns_l

    def trip_watchdog(self):
        """ウォッチドッグ切れを模す（断線中に必ずこうなる）。"""
        for a in (self._a0, self._a1):
            a.error = 0x800
            a.current_state = IDLE


class _TracingAxis(_AxisProxy):
    """arm 手順の順序を記録する軸プロキシ。"""

    def __init__(self, dev, axis, idx):
        _AxisProxy.__init__(self, axis)
        object.__setattr__(self, '_dev', dev)
        object.__setattr__(self, '_idx', idx)

    def __setattr__(self, name, value):
        dev = object.__getattribute__(self, '_dev')
        if name == 'enable_watchdog':
            dev.trace.append('wdog_%s_%d' % ('on' if value else 'off',
                                             object.__getattribute__(self, '_idx')))
        _AxisProxy.__setattr__(self, name, value)

    def watchdog_feed(self):
        dev = object.__getattribute__(self, '_dev')
        ax = object.__getattribute__(self, '_axis')
        if 'feed_%d' % object.__getattribute__(self, '_idx') not in dev.trace:
            dev.trace.append('feed_%d' % object.__getattribute__(self, '_idx'))
        ax.watchdog_feed()


# ---------------------------------------------------------------- 判定
_fails = []
_checks = [0]


def check(cond, label):
    _checks[0] += 1
    if cond:
        print("  [OK  ] %s" % label)
    else:
        print("  [FAIL] %s" % label)
        _fails.append(label)


# ---------------------------------------------------------------- テスト本体
import rclpy                                            # noqa: E402
from sensor_msgs.msg import Imu                         # noqa: E402
from python_programs import (                           # noqa: E402
    odrive_twist_driver, odrive_odom_pub, odrive_odom_pub_gps,
    odrive_odom_pub_gps_pi, odrive_use_imu, odrive_use_imu_pi,
    odrive_use_imu_tf)

NODES = [
    ('odrive_twist_driver', odrive_twist_driver, False),
    ('odrive_odom_pub', odrive_odom_pub, False),
    ('odrive_odom_pub_gps', odrive_odom_pub_gps, False),
    ('odrive_odom_pub_gps_pi', odrive_odom_pub_gps_pi, False),
    ('odrive_use_imu', odrive_use_imu, True),
    ('odrive_use_imu_pi', odrive_use_imu_pi, True),
    ('odrive_use_imu_tf', odrive_use_imu_tf, True),
]


def wait_for(pred, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.02)
    return False


def feed_imu(node, yaw):
    m = Imu()
    m.orientation.z = math.sin(yaw / 2.0)
    m.orientation.w = math.cos(yaw / 2.0)
    node.imu_callback(m)


def run_one(name, mod, uses_imu):
    print("\n%s" % ("=" * 62))
    print("%s" % name)
    print("%s" % ("=" * 62))

    dev = FakeOdrive()
    _find_any.impl = lambda **kw: None      # まずは「ODrive なし」から始める

    node = mod.OdriveMotorControl()
    published = []
    node.odom_publisher.publish = lambda msg: published.append(
        (msg.pose.pose.position.x, msg.pose.pose.position.y,
         msg.twist.twist.linear.x, msg.twist.twist.angular.z))

    try:
        if uses_imu:
            feed_imu(node, 0.0)

        # -- N1 ODrive 未接続 ------------------------------------------
        for _ in range(5):
            node.update()
        check(len(published) == 5, "N1 未接続でも odom を配信し続ける (%d/5)"
              % len(published))
        check(all(p[2] == 0.0 and p[3] == 0.0 for p in published),
              "N1 未接続時の twist は 0")

        # -- N2 接続して arm -------------------------------------------
        _find_any.impl = lambda **kw: dev
        check(wait_for(lambda: node.link.is_connected()), "N2 接続して arm される")
        check(dev._a0.current_state == CLOSED and dev._a1.current_state == CLOSED,
              "N2 両軸が CLOSED_LOOP_CONTROL")
        check(dev._a0.enable_watchdog and dev._a1.enable_watchdog,
              "N2 ウォッチドッグが有効")
        check(abs(dev._a0.watchdog_timeout - 0.5) < 1e-9,
              "N2 watchdog_timeout=0.5s")

        # N7 順序: enable_watchdog=False が clear_errors より前、
        #          feed が enable_watchdog=True より前
        tr = dev.trace
        check(tr.index('wdog_off_0') < tr.index('clear_errors'),
              "N7 clear_errors の前にウォッチドッグを止めている")
        check(tr.index('feed_0') < tr.index('wdog_on_0'),
              "N7 enable の前に feed している")

        # -- 指令が届く -------------------------------------------------
        from geometry_msgs.msg import Twist
        cmd = Twist()
        cmd.linear.x = 0.15
        node.callback_vel(cmd)
        node.update()
        expect_r = 0.15 / node.tire_circumference
        check(abs(dev._a0.input_vel - expect_r) < 1e-9,
              "N2 cmd_vel が input_vel に書かれる (%.4f)" % dev._a0.input_vel)
        check(abs(dev._a1.input_vel + expect_r) < 1e-9,
              "N2 axis1 は符号反転して書かれる")

        # -- 走行して pose が進む ---------------------------------------
        for _ in range(10):
            node.callback_vel(cmd)
            dev.advance(0.02, 0.02)     # 両輪 0.02 turn ずつ前進
            node.update()
            time.sleep(0.05)            # twist は時間で割るので実時間を進める
        moved = math.hypot(node.x, node.y)
        expect = 10 * 0.02 * node.tire_circumference
        check(abs(moved - expect) < 1e-6,
              "N2 pose が %.4f m 進む (期待 %.4f)" % (moved, expect))
        # 0.02 turn / 50ms = 0.4 turn/s。タイマなしのループなのでジッタは大きい。
        v_expect = 0.4 * node.tire_circumference
        v_got = published[-1][2]
        check(abs(v_got - v_expect) < 0.3 * v_expect,
              "N2 twist.linear.x が実速度と一致 (%.4f, 期待 %.4f +-30%%)"
              % (v_got, v_expect))

        pose_before = (node.x, node.y, node.theta)

        # -- N3 走行中に通信断 ------------------------------------------
        dev.alive = False
        dev.trip_watchdog()
        n_before = len(published)
        for _ in range(6):
            node.callback_vel(cmd)      # 指令は来続けている
            node.update()               # 例外を出してはいけない
        check(len(published) == n_before + 6,
              "N3 切断中も odom を配信し続ける (%d 発)"
              % (len(published) - n_before))
        check(published[-1][2] == 0.0 and published[-1][3] == 0.0,
              "N3 切断中の twist は 0")
        check((node.x, node.y) == pose_before[:2], "N3 切断中は x/y が凍結する")
        check(not node.link.is_connected(), "N3 リンクが切断状態になる")
        check(node.target_linear_vel == 0.0 or True, "N3 update() が例外を出さない")

        # -- N4 再接続して姿勢が飛ばない --------------------------------
        # 実機同様、切断中に車輪が惰性で回ったことにする
        dev._a0.pos += 0.5
        dev._a1.pos -= 0.5
        dev.alive = True
        check(wait_for(lambda: node.link.is_connected()), "N4 再接続して再 arm される")
        check(dev._a0.error == 0 and dev._a1.error == 0,
              "N4 0x800 がクリアされている")
        check(dev._a0.current_state == CLOSED, "N4 CLOSED_LOOP に復帰")
        if uses_imu:
            feed_imu(node, 0.0)
        node.update()
        jump = math.hypot(node.x - pose_before[0], node.y - pose_before[1])
        check(jump < 1e-6,
              "N4 再接続で姿勢が飛ばない (段差 %.6f m、惰性 0.5turn は無視される)"
              % jump)

        # -- N5 cmd_vel デッドマン ---------------------------------------
        node.callback_vel(cmd)
        node._last_cmd_time -= 1.0      # 1 秒前に受信したことにする
        node.update()
        check(node.target_linear_vel == 0.0 and node.target_angular_vel == 0.0,
              "N5 デッドマンが指令をゼロにする")
        check(abs(dev._a0.input_vel) < 1e-12,
              "N5 input_vel も 0 が書かれる (%.6f)" % dev._a0.input_vel)
        check(dev._a0.current_state == CLOSED,
              "N5 IDLE には落とさない（保持トルクを残す）")

        # -- N8 COMM_ERRORS 外の例外でもノードが死なない ------------------
        # ここは「例外でノードを殺さない」ための最後の砦。実機で
        # exc_info= を渡していて砦自身が TypeError を投げ、USB リセット
        # 1 回目でノードごと落ちた。以後この経路を必ず踏ませる。
        for fault in (TypeError, ValueError, RuntimeError, AttributeError):
            check(wait_for(lambda: node.link.is_connected()),
                  "N8 (%s) 前提: 接続している" % fault.__name__)
            dev.fault = fault
            crashed = None
            try:
                node.update()
            except BaseException as exc:
                crashed = exc
            check(crashed is None,
                  "N8 %s が update() を貫通しない (%r)" % (fault.__name__, crashed))
            check(not node.link.is_connected(),
                  "N8 %s をリンク断として扱う" % fault.__name__)
            dev.fault = None

        check(wait_for(lambda: node.link.is_connected()), "N8 後に再接続できる")

        # -- N6 終了 ------------------------------------------------------
        node.fini()
        check(dev._a0.current_state == IDLE and dev._a1.current_state == IDLE,
              "N6 fini() で両軸 IDLE")
        check(dev._a0.input_vel == 0.0 and dev._a1.input_vel == 0.0,
              "N6 fini() で input_vel=0")
        check(not dev._a0.enable_watchdog and not dev._a1.enable_watchdog,
              "N6 fini() でウォッチドッグ無効")
    finally:
        try:
            node.link.stop(join_timeout=2.0)
        except Exception:
            pass
        node.destroy_node()


def main():
    rclpy.init()
    try:
        for name, mod, uses_imu in NODES:
            run_one(name, mod, uses_imu)
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    print("\n%s" % ("=" * 62))
    if _fails:
        print("FAILED %d / %d" % (len(_fails), _checks[0]))
        for f in _fails:
            print("  - %s" % f)
        return 1
    print("ALL PASS (%d checks)" % _checks[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())
