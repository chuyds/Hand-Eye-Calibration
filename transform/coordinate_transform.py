"""坐标变换：相机点 P_camera -> 机器人基座点 P_base。

第一版约定
----------
- 机械臂每次工作前停在固定「初始观测位」，拍照时法兰位姿不变。
- 该初始位姿硬编码在下方 CONFIG["initial_flange_xyzabc"] 中。
- 本模块不做机器人通信，不需要 SDK，也不需要连接机械臂。

公式
----
P_base = T_base_flange @ T_flange_camera @ P_camera

使用方式
--------
1. 把示教器上的初始观测位 xyzabc 填进 CONFIG（单位 mm、外旋 xyz、度）。
2. IDE 直接运行本文件：用下方示例 P_camera 验算并打印 P_base。
3. 后续集成：其它模块 import camera_point_to_base / load_hand_eye_matrix 即可。
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------------------
# 硬编码配置（改这里，不需要命令行）
# ---------------------------------------------------------------------------

_PROJECT_ROOT = Path(__file__).resolve().parents[1]

CONFIG = {
    # 手眼标定结果：T_flange_camera（2026-07-30 正式启用 session_20260729_151709）
    # 验证残差：平移 RMS 4.07 mm，旋转 RMS 0.83 deg（5 组 held-out）
    "hand_eye_result": _PROJECT_ROOT / "data" / "session_20260729_151709" / "hand_eye_result.json",
    # 固定初始观测位：法兰相对基座。单位 mm + 外旋 xyz 度。
    # 2026-07-23 实机初始测试位（与下方 joints 同一姿态）。
    "initial_flange_xyzabc": (-252.230, 229.734, 439.884, 2.546, 0.434, 5.456),
    # 同一初始位的 7 关节角（度），供后续 motion 回零 / movLA 的 ref_joints。
    "initial_joints_deg": (-84.114, 104.117, -44.952, -107.597, 72.525, -42.685, -7.935),
    "euler_order": "xyz",  # 与手眼标定一致：外旋 xyz
    "angle_unit": "degrees",
    # 单独调试用：2026-07-23 在该初始位跑 vision 得到的一次 P_camera（mm）。
    "demo_point_camera_mm": (42.820, 47.163, 246.000),
}


# ---------------------------------------------------------------------------
# 位姿 / 矩阵工具（约定与手眼标定脚本一致）
# ---------------------------------------------------------------------------


def axis_rotation(axis: str, angle: float) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    if axis == "x":
        return np.array(((1.0, 0.0, 0.0), (0.0, cosine, -sine), (0.0, sine, cosine)), dtype=np.float64)
    if axis == "y":
        return np.array(((cosine, 0.0, sine), (0.0, 1.0, 0.0), (-sine, 0.0, cosine)), dtype=np.float64)
    return np.array(((cosine, -sine, 0.0), (sine, cosine, 0.0), (0.0, 0.0, 1.0)), dtype=np.float64)


def euler_rotation(abc: np.ndarray, order: str = "xyz", angle_unit: str = "degrees") -> np.ndarray:
    angles = np.deg2rad(abc) if angle_unit == "degrees" else abc
    matrices = [axis_rotation(axis, angle) for axis, angle in zip(order.lower(), angles)]

    if order.islower():  # 外旋 / 固定轴 xyz: Rz(c) @ Ry(b) @ Rx(a)
        rotation = np.eye(3, dtype=np.float64)
        for matrix in matrices:
            rotation = matrix @ rotation
        return rotation

    rotation = np.eye(3, dtype=np.float64)  # 内旋 / 本体轴 XYZ
    for matrix in matrices:
        rotation = rotation @ matrix
    return rotation


def transformation(rotation: np.ndarray, translation_mm: np.ndarray) -> np.ndarray:
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation_mm, dtype=np.float64).reshape(3)
    return matrix


def flange_xyzabc_to_matrix(
    x: float,
    y: float,
    z: float,
    a: float,
    b: float,
    c: float,
    *,
    euler_order: str = "xyz",
    angle_unit: str = "degrees",
) -> np.ndarray:
    """法兰相对基座的位姿 -> T_base_flange。"""
    rotation = euler_rotation(
        np.array([a, b, c], dtype=np.float64),
        order=euler_order,
        angle_unit=angle_unit,
    )
    return transformation(rotation, np.array([x, y, z], dtype=np.float64))


def load_hand_eye_matrix(result_path: Path | str | None = None) -> np.ndarray:
    """从 hand_eye_result.json 加载 T_flange_camera。"""
    path = Path(result_path) if result_path is not None else Path(CONFIG["hand_eye_result"])
    data = json.loads(path.read_text(encoding="utf-8"))
    matrix = np.asarray(data["T_flange_camera"], dtype=np.float64)
    if matrix.shape != (4, 4):
        raise ValueError(f"T_flange_camera 必须是 4x4，实际 {matrix.shape}，文件 {path}")
    return matrix


def transform_point(matrix: np.ndarray, point_mm: np.ndarray) -> np.ndarray:
    point = np.asarray(point_mm, dtype=np.float64).reshape(3)
    homogeneous = np.array([point[0], point[1], point[2], 1.0], dtype=np.float64)
    return (matrix @ homogeneous)[:3]


def camera_point_to_base(
    point_camera_mm: np.ndarray,
    t_base_flange: np.ndarray,
    t_flange_camera: np.ndarray,
) -> np.ndarray:
    """P_base = T_base_flange @ T_flange_camera @ P_camera。单位 mm。"""
    t_base_camera = t_base_flange @ t_flange_camera
    return transform_point(t_base_camera, point_camera_mm)


def camera_point_to_base_with_fixed_home(
    point_camera_mm: np.ndarray,
    *,
    flange_xyzabc: tuple[float, float, float, float, float, float] | None = None,
    hand_eye_path: Path | str | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    使用固定初始观测位，把 P_camera 变到 P_base。

    返回: (P_base_mm, T_base_flange, T_flange_camera)
    """
    xyzabc = flange_xyzabc if flange_xyzabc is not None else CONFIG["initial_flange_xyzabc"]
    t_base_flange = flange_xyzabc_to_matrix(
        *xyzabc,
        euler_order=CONFIG["euler_order"],
        angle_unit=CONFIG["angle_unit"],
    )
    t_flange_camera = load_hand_eye_matrix(hand_eye_path)
    point_base_mm = camera_point_to_base(point_camera_mm, t_base_flange, t_flange_camera)
    return point_base_mm, t_base_flange, t_flange_camera


def print_transform_result(
    point_camera_mm: np.ndarray,
    point_base_mm: np.ndarray,
    flange_xyzabc: tuple[float, float, float, float, float, float],
) -> None:
    print("=" * 60)
    print(
        "flange home xyzabc (mm,deg): "
        f"{flange_xyzabc[0]:.3f},{flange_xyzabc[1]:.3f},{flange_xyzabc[2]:.3f},"
        f"{flange_xyzabc[3]:.3f},{flange_xyzabc[4]:.3f},{flange_xyzabc[5]:.3f}"
    )
    cam = np.asarray(point_camera_mm, dtype=np.float64).reshape(3)
    base = np.asarray(point_base_mm, dtype=np.float64).reshape(3)
    print(f"P_camera (mm): {cam[0]:.3f}, {cam[1]:.3f}, {cam[2]:.3f}")
    print(f"P_base   (mm): {base[0]:.3f}, {base[1]:.3f}, {base[2]:.3f}")
    print("=" * 60)


def main() -> None:
    """单独调试入口：不连相机、不连机械臂，只用硬编码示例点验算。"""
    flange = CONFIG["initial_flange_xyzabc"]
    point_camera = np.asarray(CONFIG["demo_point_camera_mm"], dtype=np.float64)
    point_base, _, t_flange_camera = camera_point_to_base_with_fixed_home(point_camera)

    print("[transform] 固定初始观测位模式；本模块不连接机械臂。")
    print(f"[transform] hand-eye: {CONFIG['hand_eye_result']}")
    print(f"[transform] T_flange_camera translation (mm): {t_flange_camera[:3, 3]}")
    print_transform_result(point_camera, point_base, flange)


if __name__ == "__main__":
    main()
