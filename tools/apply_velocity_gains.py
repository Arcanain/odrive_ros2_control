#!/usr/bin/env python3
"""速度ループのゲインだけを ODrive に書き込んで保存する。

odrive_config.py はモータ/エンコーダの再校正まで走らせる（約 80 秒、
モータが回る）ので、ゲインだけ直したいときには重すぎる。このスクリプト
はゲイン 2 つだけを書き換えて save_configuration() する。

背景（実機実測）:
  旧値 dGain=0.09 / iGain=0.7 では、走行後に車輪がホール状態の境界に
  停止するとリミットサイクル振動を起こし、静止しているだけで Iq rms
  1.46 A（5 回中 4 回発生）を消費していた。cpr=90 のホールセンサは
  分解能が粗く、ループゲインが高いと量子化された帰還と干渉して自励
  振動する。

    設定                       振動   静止時 Iq   立上り   行過ぎ
    dGain=0.09,  iGain=0.7     4/5    1.456 A    0.12 s   +52.5%
    dGain=0.045, iGain=0.175   0/5    0.270 A    0.18 s   +28.2%   <- 採用
    dGain=0.023, iGain=0.175   0/5    0.222 A    0.36 s   +54.3%

使い方:
    python3 tools/apply_velocity_gains.py            # 現在値の表示のみ
    python3 tools/apply_velocity_gains.py --write    # 書き込んで保存

保存後 ODrive は再起動するので USB が一瞬切れる。
"""
import sys
import time

import odrive
from odrive.enums import *
import fibre.libfibre

# odrive_config.py の set_odrive_parameters() と同じ式・同じ値にすること
D_GAIN = 0.045
I_GAIN = 0.175


def show(o, title):
    print("%s:" % title)
    for i, a in enumerate((o.axis0, o.axis1)):
        print("  axis%d  vel_gain=%.4f  vel_integrator_gain=%.4f  "
              "torque_constant=%.4f  cpr=%d"
              % (i, a.controller.config.vel_gain,
                 a.controller.config.vel_integrator_gain,
                 a.motor.config.torque_constant, a.encoder.config.cpr))


def main():
    write = '--write' in sys.argv
    print("ODrive を探しています...")
    o = odrive.find_any(timeout=None)
    print("serial=%s  fw=%d.%d.%d"
          % (format(o.serial_number, 'X'), o.fw_version_major,
             o.fw_version_minor, o.fw_version_revision))
    show(o, "現在の設定")

    target = []
    for a in (o.axis0, o.axis1):
        kt = a.motor.config.torque_constant
        cpr = a.encoder.config.cpr
        target.append((D_GAIN * kt * cpr, I_GAIN * kt * cpr))
    print("")
    print("書き込む値 (dGain=%.4f, iGain=%.4f):" % (D_GAIN, I_GAIN))
    for i, (vg, vi) in enumerate(target):
        print("  axis%d  vel_gain=%.4f  vel_integrator_gain=%.4f" % (i, vg, vi))

    if not write:
        print("")
        print("表示のみです。書き込むには --write を付けてください。")
        return 0

    for a in (o.axis0, o.axis1):
        if a.current_state != AXIS_STATE_IDLE:
            print("")
            print("中止: 軸が IDLE ではありません (state=%d)。"
                  "ROS ノードを停止してから実行してください。" % a.current_state)
            return 1

    for i, a in enumerate((o.axis0, o.axis1)):
        a.controller.config.vel_gain = target[i][0]
        a.controller.config.vel_integrator_gain = target[i][1]

    print("")
    print("save_configuration() 実行（ODrive が再起動し USB が切れます）...")
    try:
        o.save_configuration()
    except fibre.libfibre.ObjectLostError:
        pass        # 保存すると再起動するので切れるのが正常
    except Exception as e:
        print("save_configuration で例外: %r （再起動によるものなら正常）" % (e,))

    print("再起動待ち...")
    time.sleep(2.0)
    o2 = odrive.find_any(timeout=None)
    print("再接続しました。")
    show(o2, "保存後の設定（再起動後に読み直した値）")

    ok = True
    for i, a in enumerate((o2.axis0, o2.axis1)):
        if abs(a.controller.config.vel_gain - target[i][0]) > 1e-4:
            ok = False
        if abs(a.controller.config.vel_integrator_gain - target[i][1]) > 1e-4:
            ok = False
    print("")
    print("結果: %s" % ("[OK] 保存されました" if ok else "[FAIL] 値が一致しません"))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
