# `transform/coordinate_transform.py` 说明

本模块把视觉得到的相机点变到机器人基座坐标。  
**不连接机械臂，不需要机器人 SDK，也不驱动运动。**

---

## 1. 你需要提供什么？

| 问题 | 答案 |
|------|------|
| 要不要给我初始位姿？ | **要。** 固定观测位法兰 `x,y,z,a,b,c` 填进 `CONFIG["initial_flange_xyzabc"]`（已与 motion 同步）。 |
| 要不要机械臂 SDK？ | **这一阶段不要。** SDK 留给以后的 `motion/`。 |
| 要不要连接机械臂？ | **这一阶段不要。** 只做矩阵计算；真机核对时人眼/示教器对比打印出的 `P_base` 即可。 |

约定：每次工作前臂停在同一初始观测位拍照，任务结束后再回该位。因此拍摄时刻的 `T_base_flange` 就是这份硬编码初始位姿。

---

## 2. 公式

```text
P_base = T_base_flange × T_flange_camera × P_camera
```

- `P_camera`：视觉模块输出，单位 mm  
- `T_flange_camera`：来自 `hand_eye_result.json`  
- `T_base_flange`：由固定初始位 `xyzabc` 构成（mm + 外旋 `xyz` 度）  
- `P_base`：目标点在**机器人基座坐标系**下的 `(x,y,z)`，单位 mm  

---

## 3. 怎么运行 / 怎么改参

IDE 直接运行 `coordinate_transform.py`。改文件顶部 `CONFIG`：

```python
CONFIG = {
    "hand_eye_result": ... / "data/session_20260729_151709/hand_eye_result.json",
    "initial_flange_xyzabc": (-252.230, 229.734, 439.884, 2.546, 0.434, 5.456),
    "euler_order": "xyz",
    "angle_unit": "degrees",
    "demo_point_camera_mm": (42.820, 47.163, 246.000),
}
```

当前正式使用 **session_20260729_151709**（12×8 方格 / 20 mm，25 训练 + 5 验证；held-out 平移 RMS ≈ 4.1 mm）。

单独运行时用的是 `demo_point_camera_mm`，用来确认矩阵链路能算通。  
接视觉后，主程序应传入真实的 `P_camera`，不要用这个 demo 点做抓取。

---

## 4. 后续集成示例

```python
from transform.coordinate_transform import camera_point_to_base_with_fixed_home, CONFIG

# point_camera_mm 来自 vision.run_vision_once(...).camera_point.point_camera_mm
point_base_mm, t_base_flange, t_flange_camera = camera_point_to_base_with_fixed_home(point_camera_mm)
```

核心可复用函数：

| 函数 | 作用 |
|------|------|
| `load_hand_eye_matrix` | 加载 `T_flange_camera` |
| `flange_xyzabc_to_matrix` | 初始位 xyzabc → `T_base_flange` |
| `camera_point_to_base` | 通用三点变换 |
| `camera_point_to_base_with_fixed_home` | 按固定初始位一键算 `P_base` |

---

## 5. 本模块不做的事

- 不读机器人实时位姿、不发运动指令 → `motion/`  
- 不算 `T_flange_tcp`、不做水平抓取 6D 姿态（可后续再加）  
- 不替代视觉；`P_camera` 仍由 `vision/` 提供  
