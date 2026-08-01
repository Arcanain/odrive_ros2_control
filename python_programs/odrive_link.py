#!/usr/bin/env python3
"""ODrive USB 接続の状態機械（バックグラウンド再接続つき）。

rclpy には依存しない。logger と arm コールバックを注入して使う。

不変条件:
    ハンドルは完全に arm し終えてから公開する。CONNECTING / ARMING 中の
    ハンドルは worker スレッド private なので、制御スレッドからは
    「使える接続」か「接続なし」の二値にしか見えない。
"""
import asyncio
import ctypes
import inspect
import threading
import time

import odrive
import fibre
import fibre.libfibre

try:
    # find_any() の search_cancellation_token は fibre.utils.Event を期待する
    # （内部で .subscribe() される）。threading.Event では代用できない。
    from fibre.utils import Event as _FibreEvent
except ImportError:
    _FibreEvent = None


def _comm_error_tuple():
    """通信断で飛びうる例外を集める。

    libfibre 0.5.6 の _get_exception() は状態コードを次のように写像する:
        kFibreCancelled       -> asyncio.CancelledError   (BaseException 派生!)
        kFibreClosed          -> EOFError
        kFibreInvalidArgument -> ctypes.ArgumentError
        kFibreHostUnreachable -> ObjectLostError
        kFibreInternalError   -> Exception("internal libfibre error")
        kFibreProtocolError   -> Exception("peer misbehaving")
        その他                -> Exception("unknown libfibre error N")

    実機で micro-USB を抜くと ctypes.ArgumentError が飛び、ObjectLostError
    ではなかった。しかも素の Exception を投げる経路が 3 つある以上、
    「正確な例外タプル」を作ることは原理的に不可能。したがってここは
    「確実に通信断だと分かるもの」だけを列挙し、取りこぼしは呼び出し側の
    フォールバック（update() の except Exception）で必ず受け止める。

    ポイントリリースでの改名で import 時にクラッシュしないよう getattr で拾う。
    OSError は TimeoutError / IOError と libusb 由来の OS レベルエラーを含む。
    """
    errs = [OSError, EOFError, ctypes.ArgumentError, asyncio.CancelledError]
    for name in ("ObjectLostError", "DeviceInitError", "LibFibreError",
                 "ChannelBrokenException", "ChannelDamagedException"):
        e = getattr(fibre.libfibre, name, None) or getattr(fibre, name, None)
        if isinstance(e, type) and issubclass(e, BaseException):
            errs.append(e)
    return tuple(errs)


# AttributeError は意図的に含めない。切断後に libfibre がオブジェクトを
# EmptyInterface に差し替えるため実際に飛びうるが、typo や API 差異でも
# 出るので、ここに含めると決定的なバグが「USB がガタついている」ように
# 見える無限再接続ループに化ける。update() のフォールバックが
# トレースバック付きで拾うので、ノードは死なずログには残る。
COMM_ERRORS = _comm_error_tuple()

def harden_odrive_discovery(log=None):
    """odrive 0.5.6 の _start_discovery() を安全な実装に差し替える。

    upstream の実装はこうなっている:

        async def discovered_object(obj):
            def lost_object(_):
                idx = [i for i, (o, _) in enumerate(_objects) if o == obj][0]
                _objects.pop(idx)
            _objects.append((obj, await get_serial_number_str(obj)))
            obj._on_lost.add_done_callback(lost_object)      # (A)
            with _discovery_signal:
                _discovery_signal.notify_all()               # (B)

    問題:
      * await 中にデバイスが消えると RemoteObject._destroy() が
        _on_lost = None にするため (A) が AttributeError を投げる。
      * libfibre の discovery ループは `await callback(obj)` を素で呼ぶので、
        callback が例外を投げるとループごと終了し、以後そのプロセスでは
        二度とデバイスが発見されなくなる。
      * (B) に到達しないので find_any() のブロックも永久に解けない。
      * lost_object は IndexError を投げうるうえ、notify もしない。

    実機で micro-USB を挿し直したときコネクタが 0.35 秒バウンドし、
    まさにこのレースを踏んで再接続不能になった。

    ここでは同じ構造のまま、callback が絶対に例外を外に出さず、必ず
    notify し、破棄済みオブジェクトは登録しないように置き換える。
    find_any() を一度でも呼ぶ前に適用する必要がある。
    """
    required = ('_start_discovery', '_objects', '_discovery_signal',
                '_discovery_lock', '_discovery_started', 'get_serial_number_str')
    for name in required:
        if not hasattr(odrive, name):
            if log:
                log.warn("odrive discovery hardening skipped: "
                         "odrive.%s not found (version mismatch?)" % name)
            return False
    with odrive._discovery_lock:
        if odrive._discovery_started[0]:
            if log:
                log.warn("odrive discovery hardening skipped: "
                         "discovery already started")
            return False
        if getattr(odrive._start_discovery, '_hardened', False):
            return True

        def _start_discovery(path):
            term = fibre.Event()

            async def discovered_object(obj):
                try:
                    try:
                        serial = await odrive.get_serial_number_str(obj)
                    except BaseException:
                        serial = None

                    lost = getattr(obj, '_on_lost', None)
                    if lost is None:
                        # すでに _destroy() 済み。登録すると二度と取り除け
                        # ない死んだハンドルが _objects に残り、find_any が
                        # それを返し続ける。
                        return

                    def lost_object(_):
                        try:
                            odrive._objects[:] = [
                                t for t in odrive._objects if t[0] is not obj]
                        except BaseException:
                            pass
                        try:
                            with odrive._discovery_signal:
                                odrive._discovery_signal.notify_all()
                        except BaseException:
                            pass

                    odrive._objects.append((obj, serial))
                    try:
                        lost.add_done_callback(lost_object)
                    except BaseException:
                        # 登録に失敗したら残しておかない（同上の理由）
                        odrive._objects[:] = [
                            t for t in odrive._objects if t[0] is not obj]
                except BaseException as e:
                    if log:
                        log.warn("discovery callback error (ignored): %r" % (e,))
                finally:
                    # ★何があっても必ず起こす。ここを飛ばすと find_any() が
                    #   ブロックしたまま戻らない。
                    try:
                        with odrive._discovery_signal:
                            odrive._discovery_signal.notify_all()
                    except BaseException:
                        pass

            def domain_thread():
                try:
                    with fibre.Domain(path) as domain:
                        discovery = domain.run_discovery(discovered_object)
                        term.wait()
                        discovery.stop()
                except BaseException as e:
                    if log:
                        log.error("odrive discovery thread died: %r" % (e,))

            threading.Thread(target=domain_thread, daemon=True,
                             name='odrive_discovery').start()

        _start_discovery._hardened = True
        odrive._start_discovery = _start_discovery
    if log:
        log.info("odrive discovery hardening applied")
    return True


def forget_odrive_object(obj):
    """死んだハンドルを odrive のグローバル登録簿から取り除く。

    _on_lost の登録に失敗した等で残ってしまうと、find_any() が同じ死んだ
    オブジェクトを返し続けて再接続できなくなる。
    """
    try:
        odrive._objects[:] = [t for t in odrive._objects if t[0] is not obj]
    except BaseException:
        pass


ST_DISCONNECTED = 0
ST_CONNECTING = 1
ST_ARMING = 2
ST_CONNECTED = 3
ST_SHUTDOWN = 4


class OdriveLink(object):
    """find_any() と arm をバックグラウンドスレッドに逃がす接続マネージャ。

    on_arm(odrv, first) はワーカースレッドから呼ばれる。例外を投げれば
    その接続は破棄され、リトライされる。
    """

    def __init__(self, logger, on_arm, serial_number='', find_timeout=5.0,
                 retry_pause=0.25):
        self._log = logger
        self._on_arm = on_arm
        self._serial = serial_number or ''
        self._find_timeout = find_timeout
        self._retry_pause = retry_pause

        self._lock = threading.Lock()
        self._odrv = None
        self._gen = 0
        self._state = ST_DISCONNECTED
        self._first = True
        self._last_search_log = 0.0
        self._last_ignore_log = 0.0

        self._stop = threading.Event()
        self._wake = threading.Event()
        self._cancel = _FibreEvent() if _FibreEvent is not None else None
        self._active_token = None       # 実行中の find_any のキャンセルトークン
        self._worker = None

        # find_any() を初めて呼ぶ前に、odrive の discovery を堅牢化する
        harden_odrive_discovery(logger)

        # kwarg 対応の有無は呼び出し時の TypeError ではなくシグネチャで判定する。
        # find_any 内部由来の TypeError を「kwarg 非対応」と誤読しないため。
        # キャンセルトークンの kwarg 名はバージョンで異なる:
        #   odrive 0.5.6 -> cancellation_token
        #   odrive 0.5.4 -> search_cancellation_token
        self._cancel_kw = None
        self._supports_serial = False
        try:
            params = inspect.signature(odrive.find_any).parameters
            for name in ('cancellation_token', 'search_cancellation_token'):
                if name in params:
                    self._cancel_kw = name
                    break
            self._supports_serial = 'serial_number' in params
        except (TypeError, ValueError):
            pass
        if self._cancel is None:
            self._cancel_kw = None

        # ★ timeout は渡さない。
        # odrive 0.5.6 の find_any には次のバグがある:
        #     current_timeout = None if timeout is None \
        #         else min(0, timeout - (time.monotonic() - wait_start))
        # min() は max() の誤りで、数値の timeout を渡すと Condition.wait(0) の
        # タイトループになり CPU を 1 コア占有する（しかもタイムアウトで返らない）。
        # 切断中にこれが走ると GIL 競合で 20Hz タイマーが潰れ、odom/TF が
        # 途切れる ── このクラスが防ごうとしている失敗そのものになる。
        #
        # 幸い timeout は不要でもある。0.5.6 の探索は常駐バックグラウンドスレッド
        # が行っており、find_any は Condition 待ちで CPU を使わずにブロックし、
        # デバイスが現れた瞬間に notify で起きる。停止はキャンセルトークンで行う。
        self._use_timeout = (self._cancel_kw is None)
        if self._use_timeout:
            self._log.warn("find_any() has no cancellation token kwarg; "
                           "falling back to timeout=%.1fs. Shutdown during an "
                           "outage may be slow." % find_timeout)

    # ------------------------------------------------------------------
    # 呼び出し元スレッド
    # ------------------------------------------------------------------
    def start(self):
        self._wake.set()
        self._worker = threading.Thread(target=self._run, name='odrive_link',
                                        daemon=True)
        self._worker.start()

    def stop(self, join_timeout=4.0):
        """worker を止めて join し、残っているハンドルを返す。

        呼び出し元はこの戻り値に対してだけ disarm してよい。join を先に
        済ませることで、モータをゼロにした直後に worker が新しいハンドルを
        arm して公開する競合を防ぐ。
        """
        self._stop.set()
        # find_any() でブロック中の worker を中断する。実行中の使い捨て
        # トークンを直接叩く（_cancel は kwarg 非対応版へのフォールバック）。
        with self._lock:
            tok = self._active_token
        for t in (tok, self._cancel):
            if t is not None:
                try:
                    t.set()
                except Exception:
                    pass
        self._wake.set()            # _wake.wait() で寝ている worker を起こす
        if self._worker is not None:
            self._worker.join(timeout=join_timeout)
            if self._worker.is_alive():
                self._log.warn("odrive_link worker still alive after %.1fs"
                               % join_timeout)
        with self._lock:
            odrv = self._odrv
            self._odrv = None
            self._state = ST_SHUTDOWN
        return odrv

    # ------------------------------------------------------------------
    # executor スレッド
    # ------------------------------------------------------------------
    def acquire(self):
        """1 tick に 1 回だけ呼ぶ。以降はここで得たローカル変数だけを使うこと。

        毎回 self._odrv を読み直すと、tick の途中でハンドルが差し替わって
        「前半は古いハンドル、後半は新しいハンドル」という混在が起きる。
        """
        with self._lock:
            if self._state != ST_CONNECTED:
                return None, self._gen
            return self._odrv, self._gen

    def report_failure(self, gen, reason):
        """通信断を報告する。実際に切断遷移したときだけ True を返す。

        世代カウンタが要。これがないと「タイマーが古いハンドルのエラーを
        catch している間に worker が再接続を完了していた」場合に、動いて
        いる接続を捨ててしまう。
        """
        with self._lock:
            if self._state != ST_CONNECTED or gen != self._gen:
                return False        # 世代遅れの報告 → 無視
            self._state = ST_DISCONNECTED
            self._odrv = None
        self._log.error("ODrive comms lost (%r) -> reconnecting" % (reason,))
        self._wake.set()
        return True

    def is_connected(self):
        with self._lock:
            return self._state == ST_CONNECTED

    # ------------------------------------------------------------------
    # worker スレッド
    # ------------------------------------------------------------------
    def _run(self):
        while not self._stop.is_set():
            self._wake.wait(timeout=1.0)    # timeout はセーフティネット。
                                            # リトライを駆動するものではない
            if self._stop.is_set():
                break
            with self._lock:
                if self._state == ST_CONNECTED:
                    self._wake.clear()
                    continue
                self._state = ST_CONNECTING

            odrv = self._find_once()        # ロック非保持、数秒かかる
            if odrv is None or self._stop.is_set():
                continue

            with self._lock:
                self._state = ST_ARMING
            try:
                self._on_arm(odrv, self._first)   # ロック非保持、USB 往復
            except COMM_ERRORS as e:
                self._log.warn("arm aborted (%s), retrying" % type(e).__name__)
                time.sleep(self._retry_pause)
                continue
            except (SystemExit, KeyboardInterrupt):
                raise
            except BaseException as e:
                # worker は絶対に死なせない。死ぬとログ 1 行も出ないまま
                # 永久に動かないロボットになる。BaseException まで受けるのは
                # libfibre が asyncio.CancelledError を投げうるため。
                self._log.error("arm failed: %r" % (e,))
                time.sleep(1.0)
                continue

            if self._stop.is_set():
                break                       # シャットダウン中にハンドルを公開しない
            with self._lock:
                self._odrv = odrv
                self._gen += 1
                self._state = ST_CONNECTED
                self._first = False
                self._wake.clear()
            self._log.info("ODrive connected and armed (gen=%d)" % self._gen)

    def _find_once(self):
        """find_any() を 1 回。見つからなければ None。

        キャンセルトークンが使える場合はタイムアウトを渡さず、デバイスが
        現れるまで Condition 待ちでブロックする（CPU を使わず、列挙された
        瞬間に notify で起きるので再接続が最速になる）。停止は stop() が
        トークンを set することで行う。
        """
        # find_any はブロックして戻らないので、呼ぶ「前」に探索中である
        # ことを知らせる。retry_pause ごとに出すと溢れるので 5s に絞る。
        now = time.monotonic()
        if now - self._last_search_log >= 5.0:
            self._last_search_log = now
            self._log.info("searching for ODrive...")

        # 0.5.6 の find_any は、キャンセルトークンが「呼び出し前」に set 済み
        # だと cancelled 判定が wait() の後ろにあるため永久にブロックする
        # （subscribe が即発火した notify_all を誰も受け取れない）。ここで
        # 直前に見ることで窓を最小化する。残る窓は daemon スレッド + 有限
        # join でカバーしている。
        if self._stop.is_set():
            return None

        # ★毎回使い捨てのキャンセルトークンを作り、find_timeout 秒後に
        #   タイマーで set して find_any を必ず戻す。
        #   壊れた timeout= を使わずに「有界な待ち」を実現するため。
        #   notify を取りこぼしても最悪 find_timeout 秒で抜けられる。
        timer = None
        tok = None
        kw = {}
        if self._cancel_kw is not None and _FibreEvent is not None:
            tok = _FibreEvent()
            kw[self._cancel_kw] = tok
            with self._lock:
                self._active_token = tok
            timer = threading.Timer(self._find_timeout, tok.set)
            timer.daemon = True
            timer.start()
        elif self._use_timeout:
            kw['timeout'] = self._find_timeout
        if self._serial and self._supports_serial:
            kw['serial_number'] = self._serial

        odrv = None
        try:
            # キャンセル/タイムアウト時は None が返る。
            odrv = odrive.find_any(**kw)
        except COMM_ERRORS:
            pass                    # タイムアウト等。次のループで再試行
        except Exception as e:
            self._log.warn("find_any failed: %r" % (e,))
        finally:
            if timer is not None:
                timer.cancel()
            with self._lock:
                self._active_token = None

        # 生存確認。_on_lost の登録漏れ等で死んだハンドルが登録簿に残ると、
        # find_any が同じものを返し続けて永久に再接続できなくなる。
        if odrv is not None:
            try:
                odrv.vbus_voltage       # 安価な読み取り 1 回
            except BaseException as e:
                self._log.warn("discarding dead ODrive handle (%s)"
                               % type(e).__name__)
                forget_odrive_object(odrv)
                odrv = None

        if odrv is not None and self._serial:
            # serial 指定時は念のため実物を検証する（find_any 側の
            # serial_number フィルタが使えない版へのフォールバック）
            try:
                got = format(odrv.serial_number, 'X')
            except Exception:
                got = None
            if got is not None and got.upper() != self._serial.upper():
                now = time.monotonic()
                if now - self._last_ignore_log >= 5.0:
                    self._last_ignore_log = now
                    self._log.warn("ignoring ODrive %s (want %s)"
                                   % (got, self._serial))
                odrv = None

        if odrv is None and not self._stop.is_set():
            time.sleep(self._retry_pause)
        return odrv
