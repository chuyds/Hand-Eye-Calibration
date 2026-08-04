"""大寰 PGEA 夹爪封装（Modbus RTU / pyDHgripper.PGE）。

约定
----
- 开度 0~1000：0=全闭，1000=全开
- 多线并排间距约 5 mm，接近/松开用约 22%（open_pos≈220），禁止默认全开
- 使用前请关闭 DHGripperUI，避免抢串口
"""

from __future__ import annotations

import time
from typing import Any


class DhPgeGripper:
    def __init__(
        self,
        *,
        port: str = "COM3",
        force: int = 40,
        vel: int = 50,
        open_pos: int = 220,
        close_pos: int = 0,
        settle_s: float = 1.0,
    ) -> None:
        self.port = port
        self.force = int(force)
        self.vel = int(vel)
        self.open_pos = int(open_pos)
        self.close_pos = int(close_pos)
        self.settle_s = float(settle_s)
        self._gripper: Any | None = None

    @property
    def connected(self) -> bool:
        return self._gripper is not None

    def connect(self) -> None:
        if self._gripper is not None:
            return
        from pyDHgripper import PGE

        print(f"[gripper] open {self.port} (PGE / PGEA) ...")
        self._gripper = PGE(port=self.port)
        time.sleep(0.3)
        self._gripper.init_feedback()
        self._gripper.set_force(self.force)
        self._gripper.set_vel(self.vel)
        print(
            f"[gripper] connected state={self._gripper.read_state()} "
            f"pos={self._gripper.read_pos()} force={self.force} vel={self.vel}"
        )

    def close_port(self) -> None:
        if self._gripper is None:
            return
        try:
            self._gripper.ser.close()
        except Exception as exc:  # noqa: BLE001
            print(f"[gripper] close port warning: {exc}")
        self._gripper = None
        print("[gripper] port closed")

    def _require(self) -> Any:
        if self._gripper is None:
            raise RuntimeError("夹爪未连接，请先 connect()")
        return self._gripper

    def read_pos(self) -> int:
        return int(self._require().read_pos())

    def read_state(self) -> int:
        return int(self._require().read_state())

    def set_pos(self, pos: int, *, settle: bool = True) -> None:
        g = self._require()
        pos = int(pos)
        print(f"[gripper] set_pos -> {pos}")
        g.set_pos(pos, blocking=False)
        if settle:
            time.sleep(self.settle_s)
        print(f"[gripper] state={g.read_state()} pos={g.read_pos()}")

    def open_jaws(self) -> None:
        """松开到 open_pos（约 22%，避免碰邻线）。"""
        self.set_pos(self.open_pos)

    def close_jaws(self) -> None:
        """夹紧到 close_pos。"""
        self.set_pos(self.close_pos)
