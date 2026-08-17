# `motion/` 说明

抓取运动与线缆松紧探测。控制器下发**法兰**位姿；代码用 `gripper_offset_flange_mm` 换算，使**夹具 TCP** 对准目标。

| 文件 | 作用 |
|------|------|
| `motion_runtime.py` | CLI 主流程；`execute_full_cycle_from_camera_point` 供 UI 注入 `P_camera` |
| `motion_session.py` | 上位机会话：connect / home / run_full_cycle / disconnect |
| `dh_gripper.py` | 大寰 PGEA 夹爪封装（`pyDHgripper.PGE`） |
| `test_dh_gripper.py` | 夹爪单独开合测试 |
| `CABLE_LOOSE_PROBE.md` | **松紧探测需求与判定说明（推荐先读）** |

日常推荐 [`ui/`](../ui/README.md)：`python -m ui`。CLI 仍可用本目录脚本。

---

## 1. 怎么运行（CLI）

IDE 打开 `motion/motion_runtime.py`，改顶部 `CONFIG`，用 `TJRobot311` 直接运行。

默认：

```python
"run_mode": "full_cycle"
```

笛卡尔运动前若 `require_enter_before_move=True`，终端按回车确认。  
夹爪使用前请**关闭 DHGripperUI**。

---

## 2. 运行模式

| `run_mode` | 行为 |
|------------|------|
| `dry_run` | 只计算并打印位姿，不连臂 |
| `to_pregrasp_only` | 到预抓取后回初始位；夹爪保持 `open_pos` |
| `full_cycle` | 停靠 → 夹紧 → 基座 Y 先上后下探测 → 松开 → 停靠 → 预抓取 → 初始位 |

---

## 3. 运动流程（full_cycle）

```text
连接臂 + 夹爪 COM3
  → 夹爪开到 ~22%（避免碰邻线）
  → 关节到初始观测位
  → D435 + YOLO → P_camera → P_base
  → 预抓取 → 停靠
  → 闭合 → 基座 Y 先上后下各 3mm → 判定松紧
  → 松开 → 停靠 → 预抓取 → 初始位（回程按去程逆序笛卡尔，避免关节捷径撞柜）
  → 下使能，关串口
```

姿态：第一版用初始观测位 ABC。细节见 `CABLE_LOOSE_PROBE.md`。

---

## 4. 已写入的实机参数（摘要）

| 项 | 值 |
|----|-----|
| 臂 | 右臂 `B`，`192.168.1.190` |
| 夹具相对法兰 | `gripper_offset_flange_mm`（见 CONFIG） |
| 停靠 / 预抓取 | `flange_standoff_mm` / `approach_offset_mm` |
| 夹爪 | PGEA-15，`COM3`，`open_pos=220`，`close_pos=0` |
| 探测 | `probe_mm=3`，基座 **Y** 先上后下（Z 为前后，勿用） |
| 速度 | `vel_ratio=5`；笛卡尔 40 mm/s；探测 15 mm/s |

SDK 根目录：`D:\TJRobot\TJ_FX_ROBOT_CONTRL_SDK-master\TJ_FX_ROBOT_CONTRL_SDK-master`

---

## 5. 建议实机步骤

1. `test_dh_gripper.py` 确认 COM 与开合（开度建议改成 220）。  
2. `to_pregrasp_only` 确认对准且张开不碰邻线。  
3. `full_cycle` 低速做松紧探测；看终端 `verdict=`。  
4. 按现场调 `probe_*` 与夹爪力/开度。

---

## 6. 与 vision / transform / ui

- 视觉：`vision.vision_runtime`（CLI 内采；UI 侧检测后注入 `P_camera`）  
- 变换：`transform.coordinate_transform`（session_20260729）  
- 上位机：`ui` → `MotionSession.run_full_cycle(P_camera)`（`skip_confirm=True`）  
- 初始位必须与拍照时一致 
