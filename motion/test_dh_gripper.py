"""大寰夹爪开合测试（PGEA-15 / PGE 系列）。

用法
----
1. 关闭 DHGripperUI（否则会抢 COM 口）
2. 确认夹爪已上电，USB 转接盒在设备管理器中为 COM3（可改 CONFIG）
3. IDE 选 TJRobot311，直接运行本文件

位置约定（Modbus 相对开度）：0=闭合，1000=全开；多线场景默认开到约 22%（220）。
"""

from __future__ import annotations

import sys
import time

CONFIG = {
    "port": "COM3",
    "force": 40,  # 20~100，先偏小
    "vel": 50,  # 1~100
    "open_pos": 220,  # ~22%，与 motion_runtime 一致（邻线间距约 5 mm）
    "close_pos": 0,
    "cycles": 2,
    "settle_s": 1.5,
}


def list_ports() -> None:
    try:
        from serial.tools import list_ports
    except ImportError:
        print("[gripper] 无法列出串口（缺 pyserial）")
        return
    ports = list(list_ports.comports())
    if not ports:
        print("[gripper] 未发现串口设备")
        return
    print("[gripper] 可用串口:")
    for p in ports:
        print(f"  - {p.device}: {p.description}")


def main() -> None:
    port = CONFIG["port"]
    print(f"[gripper] model hint=PGEA-15, using pyDHgripper.PGE")
    print(f"[gripper] port={port}")
    print("[gripper] 请确认已关闭 DHGripperUI")
    list_ports()

    from pyDHgripper import PGE

    print(f"[gripper] 正在打开 {port} ...")
    try:
        gripper = PGE(port=port)
    except Exception as exc:
        print(f"[gripper] 打开失败: {exc}")
        print("[gripper] 检查：COM 口是否正确、上位机是否已关、夹爪是否上电")
        sys.exit(1)

    try:
        time.sleep(0.5)
        print("[gripper] 初始化反馈 ...")
        gripper.init_feedback()
        print(f"[gripper] state={gripper.read_state()}, pos={gripper.read_pos()}")

        print(f"[gripper] set force={CONFIG['force']}, vel={CONFIG['vel']}")
        gripper.set_force(CONFIG["force"])
        gripper.set_vel(CONFIG["vel"])

        for i in range(CONFIG["cycles"]):
            print(f"[gripper] cycle {i + 1}/{CONFIG['cycles']}: OPEN -> {CONFIG['open_pos']}")
            gripper.set_pos(CONFIG["open_pos"], blocking=False)
            time.sleep(CONFIG["settle_s"])
            print(f"[gripper]   state={gripper.read_state()}, pos={gripper.read_pos()}")

            print(f"[gripper] cycle {i + 1}/{CONFIG['cycles']}: CLOSE -> {CONFIG['close_pos']}")
            gripper.set_pos(CONFIG["close_pos"], blocking=False)
            time.sleep(CONFIG["settle_s"])
            print(f"[gripper]   state={gripper.read_state()}, pos={gripper.read_pos()}")

        print("[gripper] 结束：回到 open_pos")
        gripper.set_pos(CONFIG["open_pos"], blocking=False)
        time.sleep(CONFIG["settle_s"])
        print(f"[gripper] final state={gripper.read_state()}, pos={gripper.read_pos()}")
        print("[gripper] OK")
    except Exception as exc:
        print(f"[gripper] 运行出错: {exc}")
        sys.exit(1)
    finally:
        try:
            gripper.ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
