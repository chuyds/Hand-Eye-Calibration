"""机械臂会话：供上位机调用；抓取段复用 motion_runtime.execute_full_cycle_from_camera_point。"""

from __future__ import annotations

import time
from typing import Any

import numpy as np

from motion import motion_runtime as mr
from motion.dh_gripper import DhPgeGripper


class MotionSession:
    def __init__(self) -> None:
        self.robot: Any | None = None
        self.dcss: Any | None = None
        self.kk: Any | None = None
        self.gripper: DhPgeGripper | None = None
        self._connected = False

    @property
    def connected(self) -> bool:
        return self._connected

    def connect(self, *, go_home: bool = True) -> None:
        if self._connected:
            return
        mr._ensure_import_paths()
        mr._print_hand_eye_session()
        from SDK_PYTHON.fx_kine import Marvin_Kine
        from SDK_PYTHON.fx_robot import DCSS, Marvin_Robot

        arm = mr.CONFIG["arm"]
        self.robot = Marvin_Robot()
        self.dcss = DCSS()
        self.kk = Marvin_Kine()
        self.kk.log_switch(0)

        print(f"[motion] connecting {mr.CONFIG['robot_ip']} arm={arm} ...")
        mr.connect_robot(self.robot, self.dcss, mr.CONFIG["robot_ip"], mr.CONFIG["arm_index"])
        self.robot.log_switch("1")
        self.robot.local_log_switch("1")
        mr.enable_position_mode(
            self.robot, arm, mr.CONFIG["vel_ratio"], mr.CONFIG["acc_ratio"]
        )
        mr.init_kine(self.kk)

        if mr.CONFIG.get("use_gripper", False):
            self.gripper = DhPgeGripper(
                port=mr.CONFIG["gripper_port"],
                force=mr.CONFIG["gripper_force"],
                vel=mr.CONFIG["gripper_vel"],
                open_pos=mr.CONFIG["gripper_open_pos"],
                close_pos=mr.CONFIG["gripper_close_pos"],
                settle_s=mr.CONFIG["gripper_settle_s"],
            )
            self.gripper.connect()
            print("[gripper] open jaws to open_pos (~22%)")
            self.gripper.open_jaws()

        self._connected = True
        if go_home:
            self.go_home()

    def go_home(self) -> None:
        self._require_connected()
        arm = mr.CONFIG["arm"]
        arm_index = mr.CONFIG["arm_index"]
        print("[motion] moving to home joints ...")
        mr.ensure_arm_ready(self.robot, self.dcss, arm, arm_index)
        mr.move_joints(
            self.robot, self.dcss, arm, arm_index, list(mr.CONFIG["home_joints_deg"])
        )
        time.sleep(0.5)
        fb = mr.read_fb_joints(self.robot, self.dcss, arm_index)
        fk = mr.xyzabc_from_joints(self.kk, fb)
        print(f"[motion] fb_home_joints={[round(v, 3) for v in fb]}")
        mr.print_pose("fk_home ", fk)

    def run_full_cycle(self, point_camera_mm: np.ndarray) -> str:
        """注入 UI 选定的 P_camera，执行与 full_cycle 相同的抓取探测逻辑。"""
        self._require_connected()
        return mr.execute_full_cycle_from_camera_point(
            self.robot,
            self.kk,
            self.dcss,
            self.gripper,
            point_camera_mm,
            skip_confirm=True,
        )

    def disconnect(self) -> None:
        arm = mr.CONFIG["arm"]
        if self.gripper is not None:
            try:
                if self.gripper.connected:
                    print("[gripper] disconnect: open jaws")
                    self.gripper.open_jaws()
            except Exception as exc:  # noqa: BLE001
                print(f"[gripper] open warning: {exc}")
            try:
                self.gripper.close_port()
            except Exception as exc:  # noqa: BLE001
                print(f"[gripper] close warning: {exc}")
            self.gripper = None

        if self.robot is not None:
            try:
                mr.disable_arm(self.robot, arm)
            except Exception as exc:  # noqa: BLE001
                print(f"[motion] disable warning: {exc}")
            try:
                self.robot.release_robot()
            except Exception as exc:  # noqa: BLE001
                print(f"[motion] release warning: {exc}")
            print("[motion] robot released")

        self.robot = None
        self.dcss = None
        self.kk = None
        self._connected = False

    def _require_connected(self) -> None:
        if not self._connected or self.robot is None or self.dcss is None or self.kk is None:
            raise RuntimeError("机械臂未连接")
