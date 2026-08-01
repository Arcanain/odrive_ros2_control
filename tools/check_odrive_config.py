#!/usr/bin/env python3
"""実機テスト前の ODrive 設定チェック（読み取り専用）。

ODrive には一切書き込まない。実行:

    python3 tools/check_odrive_config.py

再接続システムが正しく動くための前提を確認する。特に pre_calibrated が
False だと、ODrive が一度でも電源断すると CLOSED_LOOP_CONTROL に入れず、
_arm_odrive が永久にリトライし続ける。
"""
import sys

import odrive
from odrive.enums import *

NG = []
WARN = []


def ok(label, value):
    print("  [OK  ] %-42s %s" % (label, value))


def ng(label, value, why):
    print("  [NG  ] %-42s %s" % (label, value))
    print("         -> %s" % why)
    NG.append(label)


def warn(label, value, why):
    print("  [WARN] %-42s %s" % (label, value))
    print("         -> %s" % why)
    WARN.append(label)


def main():
    print("ODrive を探しています...")
    odrv = odrive.find_any(timeout=10)
    if odrv is None:
        print("ODrive が見つかりません。USB と udev ルールを確認してください。")
        return 2

    print("")
    print("=" * 70)
    print("接続情報")
    print("=" * 70)
    print("  serial_number = %s   <- launch の serial_number に貼れます"
          % format(odrv.serial_number, 'X'))
    fw = (odrv.fw_version_major, odrv.fw_version_minor, odrv.fw_version_revision)
    print("  firmware      = %d.%d.%d" % fw)
    print("  vbus          = %.1f V" % odrv.vbus_voltage)

    if fw[0] == 0 and fw[1] == 5:
        ok("firmware 0.5.x 系", "%d.%d.%d" % fw)
    else:
        ng("firmware 0.5.x 系", "%d.%d.%d" % fw,
           "このコードは 0.5.x API 専用です (axis.encoder.* を使用)")

    if odrv.vbus_voltage < 20.0:
        warn("vbus", "%.1f V" % odrv.vbus_voltage,
             "モータ電源が入っていない可能性があります")

    print("")
    print("=" * 70)
    print("1. 再接続に必須の設定（永続化されている必要がある）")
    print("=" * 70)
    for i, ax in enumerate((odrv.axis0, odrv.axis1)):
        p = "axis%d" % i
        # ★最重要。False だと ODrive の電源断後に closed loop に入れず、
        #   _arm_odrive が RuntimeError を投げ続けて永久に復帰しない。
        if ax.motor.config.pre_calibrated:
            ok("%s.motor.config.pre_calibrated" % p, True)
        else:
            ng("%s.motor.config.pre_calibrated" % p, False,
               "ODrive 電源断後に closed loop に入れず、再接続が永久に失敗します")

        if ax.encoder.config.pre_calibrated:
            ok("%s.encoder.config.pre_calibrated" % p, True)
        else:
            ng("%s.encoder.config.pre_calibrated" % p, False,
               "同上。encoder_calibration をやり直して save してください")

        mode = ax.controller.config.control_mode
        if mode == CONTROL_MODE_VELOCITY_CONTROL:
            ok("%s.controller.config.control_mode" % p, "VELOCITY_CONTROL")
        else:
            ng("%s.controller.config.control_mode" % p, mode,
               "input_vel が効きません。VELOCITY_CONTROL(2) が必要です")

        if ax.encoder.config.mode == ENCODER_MODE_HALL:
            ok("%s.encoder.config.mode" % p, "HALL")
        else:
            warn("%s.encoder.config.mode" % p, ax.encoder.config.mode,
                 "ノード側は cpr=90 の Hall 前提です")

        cpr = ax.encoder.config.cpr
        if abs(cpr - 90) < 1e-6:
            ok("%s.encoder.config.cpr" % p, cpr)
        else:
            warn("%s.encoder.config.cpr" % p, cpr,
                 "ノード側は encoder_cpr=90.0 ハードコードです。オドメトリがずれます")

    print("")
    print("=" * 70)
    print("2. ウォッチドッグ（ノードが実行時に設定するので書き込み不要）")
    print("=" * 70)
    for i, ax in enumerate((odrv.axis0, odrv.axis1)):
        p = "axis%d" % i
        try:
            en = ax.config.enable_watchdog
            to = ax.config.watchdog_timeout
        except AttributeError:
            ng("%s.config.enable_watchdog" % p, "存在しない",
               "このファームウェアはウォッチドッグ非対応です")
            continue

        print("  [info] %-42s %s (現在値)" % ("%s.config.watchdog_timeout" % p, to))
        if en:
            warn("%s.config.enable_watchdog" % p, True,
                 "保存値が True だと ODrive 起動直後にカウンタ 0 で即トリップし、"
                 "毎回 0x800 がラッチします。ノードが自動でクリアするので致命的では"
                 "ありませんが、False で保存しておくのが綺麗です")
        else:
            ok("%s.config.enable_watchdog (保存値)" % p, False)

        if ax.config.startup_closed_loop_control:
            warn("%s.config.startup_closed_loop_control" % p, True,
                 "起動時に勝手に closed loop に入ります。ノードが arm するので "
                 "False 推奨です")
        else:
            ok("%s.config.startup_closed_loop_control" % p, False)

    print("")
    print("=" * 70)
    print("3. 現在のエラー状態（テスト開始前はすべて 0 であること）")
    print("=" * 70)
    print("  odrv.error = 0x%x" % odrv.error)
    for i, ax in enumerate((odrv.axis0, odrv.axis1)):
        print("  axis%d: axis=0x%-6x motor=0x%-6x encoder=0x%-6x controller=0x%x"
              % (i, ax.error, ax.motor.error, ax.encoder.error, ax.controller.error))
        if ax.error & 0x800:
            print("         ^ 0x800 = WATCHDOG_TIMER_EXPIRED "
                  "(前回のテストの残り。ノードが起動時にクリアします)")
    print("  current_state: axis0=%d axis1=%d  (1=IDLE, 8=CLOSED_LOOP)"
          % (odrv.axis0.current_state, odrv.axis1.current_state))

    print("")
    print("=" * 70)
    print("4. 参考値")
    print("=" * 70)
    for i, ax in enumerate((odrv.axis0, odrv.axis1)):
        print("  axis%d: vel_limit=%.1f turn/s  current_lim=%.1f A  "
              "torque_constant=%.4f"
              % (i, ax.controller.config.vel_limit, ax.motor.config.current_lim,
                 ax.motor.config.torque_constant))
    print("  enable_brake_resistor = %s" % odrv.config.enable_brake_resistor)
    print("  テスト速度 0.15 m/s = %.3f turn/s (タイヤ円周 0.628 m)"
          % (0.15 / (3.14159265 * 0.2)))

    print("")
    print("=" * 70)
    if NG:
        print("NG %d 件: %s" % (len(NG), ', '.join(NG)))
        print("-> 修正するまで実機テストに進まないでください")
        return 1
    if WARN:
        print("NG なし / WARN %d 件 -> 内容を確認のうえテストに進んでください"
              % len(WARN))
        return 0
    print("ALL OK -> 実機テストに進めます")
    return 0


if __name__ == '__main__':
    sys.exit(main())
