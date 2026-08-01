#!/usr/bin/env python3
"""OdriveLink の実機なし回帰テスト。

odrive / fibre をスタブに差し替えて状態機械だけを検証する。ROS も実機も不要:

    python3 tools/bench_odrive_link.py

colcon test には拾わせない（test/ ではなく tools/ に置いてあるのはそのため）。
実機テストの前と、odrive_link.py を触ったあとに毎回流すこと。
"""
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


def _find_any(path="usb", serial_number=None, cancellation_token=None,
              timeout=None):
    """odrive 0.5.6 と同じシグネチャ。

    0.5.6 の timeout は min(0, ...) のバグで CPU を焼くため、OdriveLink は
    キャンセルトークンが使えるときは timeout を渡してはならない。ここで
    渡されたことを記録し、T9 で回帰チェックする。
    """
    _find_any.seen_kwargs.append(
        {'serial_number': serial_number, 'timeout': timeout,
         'cancellation_token': cancellation_token})
    return _find_any.impl(serial_number=serial_number,
                          cancellation_token=cancellation_token)


_find_any.impl = lambda **kw: None
_find_any.seen_kwargs = []
_odrive.find_any = _find_any

sys.modules['fibre'] = _fibre
sys.modules['fibre.libfibre'] = _libfibre
sys.modules['fibre.utils'] = _utils
sys.modules['odrive'] = _odrive

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from python_programs.odrive_link import OdriveLink, COMM_ERRORS  # noqa: E402


class Log(object):
    def __init__(self, verbose):
        self.verbose = verbose
        self.lines = []

    def _emit(self, level, m):
        self.lines.append("%s %s" % (level, m))
        if self.verbose:
            print("    %-5s %s" % (level, m))

    def info(self, m):
        self._emit('INFO', m)

    def warn(self, m):
        self._emit('WARN', m)

    def error(self, m):
        self._emit('ERROR', m)


class Dev(object):
    """find_any() が返す偽 ODrive。

    OdriveLink は返ってきたハンドルに対し vbus_voltage を 1 回読んで
    生存確認する。dead=True なら死んだハンドルを模擬する。
    """

    def __init__(self, serial=0xABC123, dead=False):
        self.serial_number = serial
        self._dead = dead

    @property
    def vbus_voltage(self):
        if self._dead:
            raise ObjectLostError('dead handle')
        return 24.0


def wait_until(pred, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return False


# ---------------------------------------------------------------- テスト本体
FAILURES = []


def check(name, cond, detail=''):
    print("  [%s] %s%s" % ('OK  ' if cond else 'FAIL', name,
                           '' if cond else '  <- ' + str(detail)))
    if not cond:
        FAILURES.append(name)


def t_comm_errors():
    print("T1 COMM_ERRORS の構成")
    import asyncio
    import ctypes
    check("OSError を含む", OSError in COMM_ERRORS)
    check("ObjectLostError を含む", ObjectLostError in COMM_ERRORS)
    # ★実機で micro-USB を抜いたとき実際に飛んだのは ObjectLostError では
    #   なく ctypes.ArgumentError だった（libfibre kFibreInvalidArgument）。
    #   これを取りこぼしてノードがクラッシュした回帰。
    check("ctypes.ArgumentError を含む", ctypes.ArgumentError in COMM_ERRORS,
          "実機の抜線でこれが飛ぶ")
    check("EOFError を含む", EOFError in COMM_ERRORS,
          "libfibre kFibreClosed")
    check("asyncio.CancelledError を含む", asyncio.CancelledError in COMM_ERRORS,
          "libfibre kFibreCancelled。BaseException 派生なので要注意")
    check("AttributeError を含まない", AttributeError not in COMM_ERRORS,
          "含めると typo が無限再接続ループに化ける。"
          "update() のフォールバックがトレースバック付きで拾う")


def t_connect_and_arm():
    print("T2 初回接続と arm")
    _find_any.impl = lambda **kw: Dev()
    armed = []
    log = Log(False)
    link = OdriveLink(log, lambda o, first: armed.append(first),
                      find_timeout=0.2, retry_pause=0.05)
    link.start()
    check("5s 以内に接続", wait_until(link.is_connected))
    h, g = link.acquire()
    check("acquire がハンドルを返す", h is not None)
    check("gen が 1", g == 1, g)
    check("arm に first=True が渡る", armed == [True], armed)
    link.stop(join_timeout=2.0)


def t_stale_report():
    print("T3 世代遅れの失敗報告が生きている接続を捨てない")
    _find_any.impl = lambda **kw: Dev()
    link = OdriveLink(Log(False), lambda o, f: None,
                      find_timeout=0.2, retry_pause=0.05)
    link.start()
    wait_until(link.is_connected)
    h, g = link.acquire()
    check("stale 報告が False を返す", link.report_failure(g - 1, 'stale') is False)
    check("ハンドルが維持される", link.acquire()[0] is h)
    check("接続状態が維持される", link.is_connected())
    link.stop(join_timeout=2.0)


def t_reconnect():
    print("T4 切断検知 -> 自動再接続")
    _find_any.impl = lambda **kw: Dev()
    armed = []
    link = OdriveLink(Log(False), lambda o, first: armed.append(first),
                      find_timeout=0.2, retry_pause=0.05)
    link.start()
    wait_until(link.is_connected)
    h1, g1 = link.acquire()

    check("実報告が True を返す",
          link.report_failure(g1, ObjectLostError('boom')) is True)
    check("直後は未接続扱い", link.acquire()[0] is None)
    check("5s 以内に再接続", wait_until(link.is_connected))

    h2, g2 = link.acquire()
    check("別のハンドルに差し替わる", h2 is not h1)
    check("gen が 2", g2 == 2, g2)
    check("再接続時は first=False", armed == [True, False], armed)
    link.stop(join_timeout=2.0)


def t_arm_failure_retry():
    print("T5 arm 失敗時のリトライ（ハンドルを公開しない）")
    _find_any.impl = lambda **kw: Dev()
    calls = []
    leaked = []

    def bad_arm(o, first):
        calls.append(first)
        if len(calls) < 3:
            raise RuntimeError('closed-loop refused')

    link = OdriveLink(Log(False), bad_arm, find_timeout=0.1, retry_pause=0.05)
    link.start()
    for _ in range(60):
        if link.is_connected():
            break
        if link.acquire()[0] is not None:
            leaked.append(1)
        time.sleep(0.05)
    check("arm 失敗中はハンドルを公開しない", not leaked)
    check("3 回目で接続成立", link.is_connected())
    check("first フラグが成功まで True のまま", calls == [True, True, True], calls)
    link.stop(join_timeout=2.0)


def t_never_found():
    print("T6 ODrive が現れない場合")
    _find_any.impl = lambda **kw: None
    log = Log(False)
    link = OdriveLink(log, lambda o, f: None, find_timeout=0.1, retry_pause=0.05)
    link.start()
    time.sleep(1.0)
    check("未接続のまま", not link.is_connected())
    check("acquire が None を返す", link.acquire()[0] is None)
    # find_any が例外ではなく None を返すバージョンでも無言にならないこと
    searching = [x for x in log.lines if 'searching for ODrive' in x]
    check("探索中であることをログに出す", len(searching) >= 1, log.lines)
    check("ログを 5s に 1 回までに絞る", len(searching) <= 2, searching)
    t0 = time.monotonic()
    link.stop(join_timeout=3.0)
    check("stop が速やかに戻る (%.2fs)" % (time.monotonic() - t0,),
          time.monotonic() - t0 < 3.0)


def t_serial_pinning():
    print("T7 serial_number 指定時の誤掴み防止")
    _find_any.impl = lambda **kw: Dev(serial=0x111111)
    log = Log(False)
    link = OdriveLink(log, lambda o, f: None, serial_number='ABC123',
                      find_timeout=0.1, retry_pause=0.05)
    link.start()
    time.sleep(0.8)
    check("別 serial のボードを掴まない", not link.is_connected())
    check("警告が出る", any('ignoring ODrive' in x for x in log.lines))

    _find_any.impl = lambda **kw: Dev(serial=0xABC123)
    check("一致する serial なら接続", wait_until(link.is_connected, 3.0))
    link.stop(join_timeout=2.0)


def t_stop_returns_handle():
    print("T8 stop() のハンドル返却と冪等性")
    _find_any.impl = lambda **kw: Dev()
    link = OdriveLink(Log(False), lambda o, f: None,
                      find_timeout=0.2, retry_pause=0.05)
    link.start()
    wait_until(link.is_connected)
    h, _ = link.acquire()
    check("stop がハンドルを返す（fini がこれを disarm する）",
          link.stop(join_timeout=2.0) is h)
    check("stop 後は未接続", not link.is_connected())
    check("2 回目の stop は None", link.stop(join_timeout=1.0) is None)


def t_no_timeout_kwarg():
    print("T9 timeout を find_any に渡さない（odrive 0.5.6 の CPU 焼きバグ回避）")
    _find_any.impl = lambda **kw: Dev()
    _find_any.seen_kwargs = []
    link = OdriveLink(Log(False), lambda o, f: None,
                      find_timeout=5.0, retry_pause=0.05)
    check("cancellation_token kwarg を検出", link._cancel_kw == 'cancellation_token',
          link._cancel_kw)
    check("timeout を使わないと判定", link._use_timeout is False, link._use_timeout)
    link.start()
    wait_until(link.is_connected)
    link.stop(join_timeout=2.0)

    calls = _find_any.seen_kwargs
    check("find_any が呼ばれた", len(calls) >= 1, calls)
    check("timeout=None で呼んでいる",
          all(c['timeout'] is None for c in calls),
          [c['timeout'] for c in calls])
    check("キャンセルトークンを渡している",
          all(c['cancellation_token'] is not None for c in calls))


def t_cancel_on_stop():
    print("T10 探索中の stop() でキャンセルトークンが set される")
    holder = {}

    def blocking_find(serial_number=None, cancellation_token=None):
        # 実機同様、トークンが set されるまでブロックする
        holder['token'] = cancellation_token
        if cancellation_token is not None:
            cancellation_token.wait(timeout=10.0)
        return None

    _find_any.impl = blocking_find
    link = OdriveLink(Log(False), lambda o, f: None,
                      find_timeout=5.0, retry_pause=0.05)
    link.start()
    check("find_any でブロックしている", wait_until(lambda: 'token' in holder))
    t0 = time.monotonic()
    link.stop(join_timeout=3.0)
    dt = time.monotonic() - t0
    check("トークンが set された", holder['token'].is_set())
    check("stop が 3s 未満で戻る (%.2fs)" % dt, dt < 3.0, dt)


def t_dead_handle_discarded():
    print("T11 死んだハンドルを掴まされても捨てて再試行する")
    # 実機の回帰: _on_lost の登録漏れ等で odrive._objects に死んだ
    # オブジェクトが残ると、find_any がそれを返し続けて永久に再接続
    # できなくなる。生存確認 (vbus_voltage) で弾けること。
    state = {'n': 0}

    def flaky(serial_number=None, cancellation_token=None):
        state['n'] += 1
        return Dev(dead=True) if state['n'] <= 2 else Dev()

    _find_any.impl = flaky
    log = Log(False)
    link = OdriveLink(log, lambda o, f: None, find_timeout=1.0, retry_pause=0.05)
    link.start()
    check("死んだハンドルを 2 回捨てたあと接続できる",
          wait_until(link.is_connected, 6.0))
    check("捨てたことを警告している",
          any('discarding dead ODrive handle' in x for x in log.lines),
          log.lines[:4])
    check("arm には生きたハンドルだけが渡る", state['n'] >= 3, state['n'])
    link.stop(join_timeout=2.0)


def main():
    print("=" * 62)
    print("OdriveLink offline bench  (実機・ROS 不要)")
    print("=" * 62)
    for t in (t_comm_errors, t_connect_and_arm, t_stale_report, t_reconnect,
              t_arm_failure_retry, t_never_found, t_serial_pinning,
              t_stop_returns_handle, t_no_timeout_kwarg, t_cancel_on_stop,
              t_dead_handle_discarded):
        t()
    print("=" * 62)
    if FAILURES:
        print("FAILED: %d 件 -> %s" % (len(FAILURES), ', '.join(FAILURES)))
        return 1
    print("ALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
