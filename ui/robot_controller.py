"""机械臂控制：封装 MotionSession。"""

from __future__ import annotations

import numpy as np

from motion.motion_session import MotionSession


class RobotController:
    def __init__(self) -> None:
        self._session = MotionSession()

    @property
    def connected(self) -> bool:
        return self._session.connected

    def connect(self, *, go_home: bool = True) -> None:
        self._session.connect(go_home=go_home)

    def go_home(self) -> None:
        self._session.go_home()

    def run_full_cycle(self, point_camera_mm: np.ndarray) -> str:
        return self._session.run_full_cycle(point_camera_mm)

    def disconnect(self) -> None:
        self._session.disconnect()
