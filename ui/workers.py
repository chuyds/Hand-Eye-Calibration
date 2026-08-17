"""后台线程，避免阻塞 UI。"""

from __future__ import annotations

import numpy as np
from PySide6.QtCore import QThread, Signal


class Worker(QThread):
    finished_ok = Signal(object)
    failed = Signal(str)

    def __init__(self, fn, *args, **kwargs) -> None:
        super().__init__()
        self._fn = fn
        self._args = args
        self._kwargs = kwargs

    def run(self) -> None:
        try:
            self.finished_ok.emit(self._fn(*self._args, **self._kwargs))
        except Exception as exc:  # noqa: BLE001
            self.failed.emit(str(exc))


def make_connect_robot(robot_ctrl, go_home: bool = True) -> Worker:
    return Worker(robot_ctrl.connect, go_home=go_home)


def make_go_home(robot_ctrl) -> Worker:
    return Worker(robot_ctrl.go_home)


def make_full_cycle(robot_ctrl, point_camera_mm: np.ndarray) -> Worker:
    return Worker(
        robot_ctrl.run_full_cycle, np.asarray(point_camera_mm, dtype=np.float64)
    )
