# 项目任务状态（动态维护）

> 用途：跟踪已完成 / 未完成任务及验证情况。  
> 维护规则：每完成或验证一项，立即更新本文件的状态、日期与备注；不要只改代码不改文档。

**最后更新：** 2026-08-17

## 状态图例

| 标记 | 含义 |
|------|------|
| `未开始` | 尚未实现 |
| `进行中` | 正在开发 |
| `已完成` | 代码/数据已有，但未经验证或验证不充分 |
| `已验证` | 已在实机/实测中确认可用 |
| `阻塞` | 依赖外部信息或前置任务未完成 |

---

## 0. 工程目录

```text
ui/          PySide6 上位机 — 日常入口（预览/检测/选线/夹取）
hand_eye/    手眼采集与求解 — 见 hand_eye/README.md
vision/      视觉感知 — 初始测试位已实机跑通；左→右编号供 UI
transform/   坐标变换 — session_20260729 手眼已启用；待 motion 复测 P_base
motion/      抓取 + 夹爪 + 基座竖直松紧探测；MotionSession 供 UI
```

---

## 1. 手眼标定

| ID | 任务 | 状态 | 验证情况 | 备注 |
|----|------|------|----------|------|
| H1–H5 | 采集与求解 | `已验证` | 2026-07-30 重标定 session_20260729 | 脚本与文档在 `hand_eye/` |
| H6 | 目标点粗核 | `已完成` | 线缆约在相机前 20 cm | 与 depth≈246 mm 一致；重标定后待复测 |

---

## 2. 视觉感知 — `vision/`

| ID | 任务 | 状态 | 验证情况 | 备注 |
|----|------|------|----------|------|
| V1–V8 | 分割+深度+`P_camera` | `已完成` | 2026-07-23 初始位已跑通 | |
| V9 | 选中线缆可视化确认 | `已完成` | 待实机看窗 | CLI：OpenCV 窗；UI：叠加层 + 列表选号 |
| V10 | 左→右编号 `#1…N` | `已完成` | 代码已加 | `sort_instances_left_to_right`；UI 检测用 |

---

## 3. 坐标变换 — `transform/`

| ID | 任务 | 状态 | 验证情况 | 备注 |
|----|------|------|----------|------|
| C1–C3 | 固定初始位 → `P_base` | `已完成` | 新标定已接入 CONFIG | session_20260729；线缆粗核待 motion 复测 |
| C4 | TCP 补偿 | `进行中` | 代码层已加 | 法兰下发；`gripper_offset_flange_mm` 见 motion CONFIG |

---

## 4. 抓取策略与运动 — `motion/`

| ID | 任务 | 状态 | 验证情况 | 备注 |
|----|------|------|----------|------|
| M0 | SDK 调研文档 | `已完成` | — | |
| M1 | 水平姿态（用初始位 ABC） | `已完成` | 代码已写 | |
| M2 | 初始位→预抓取→停靠→回初始位 | `已完成` | 对准已大致确认 | |
| M3 | `movLA` + `setPln_Cart` 适配 | `已完成` | 右臂 B | |
| M4 | 低速 / 回车确认 / dry_run | `已完成` | 含视觉预览窗 | |
| M5 | 夹爪自动开合 | `已完成` | COM3 单独开合已通 | PGEA-15，`dh_gripper.py`；`open_pos=220` |
| M6 | 基座 Y 自适应松紧探测 | `已完成` | 已完成多根线缆实机验证 | 分段最多 ±5 mm；任一方向 FREE 判 loose，双向 TENSION 判 tight；见 `CABLE_LOOSE_PROBE.md` |
| M7 | 松紧判定阈值标定 | `已完成` | classify 模式已实机验证 | 已使用 `losse_3/4`、`tight_3/4` 生成 `data/probe_calibration.json` |

入口：`motion/motion_runtime.py`。说明：`motion/README.md`、`motion/CABLE_LOOSE_PROBE.md`。

---

## 5. 工程模块落地

| ID | 模块 | 状态 | 备注 |
|----|------|------|------|
| E1 | `vision/vision_runtime.py` | `已完成` | |
| E2 | `transform/coordinate_transform.py` | `已完成` | |
| E3 | `motion/motion_runtime.py` | `已完成` | 含夹爪与位置模式自适应探测；`execute_full_cycle_from_camera_point` |
| E3b | `motion/dh_gripper.py` | `已完成` | PGEA，开合已测 |
| E3c | `motion/motion_session.py` | `已完成` | UI 会话：connect / home / full_cycle / disconnect |
| E4 | `ui/` 上位机 | `已完成` | `python -m ui`；待实机联调 |
| E5 | 根目录 `main.py` | `未开始` | 日常用 `ui`，CLI 用 motion |

---

## 6. 阻塞 / 待确认

| ID | 事项 | 状态 |
|----|------|------|
| B2 | 右臂 / IP / MvKDCfg | `已确认` |
| B3 | 末端目标 | `已确认` | 夹具 TCP；偏移见 CONFIG |
| B6 | 初始位 xyzabc + 关节 | `已提供` |
| B7 | 夹爪开合通讯 | `已确认` | PGEA-15 / COM3 / `pydhgripper` |

---

## 7. 当前建议

1. 日常用 `python -m ui`；关闭 DHGripperUI 后再连臂  
2. UI：连相机 → 连臂（自动回零）→ 检测 → 选 `#N` → 确认夹取  
3. 当前使用 `probe_mode="classify"` 和 `data/probe_calibration.json`；新增标定样本时临时切回 `record`

**回滚提示：** 本表记功能节点；精确回滚用 `git log --oneline` 找到提交哈希后 `git checkout <hash> -- <路径>` 或新建分支查看。

---

## 8. 变更记录

| 日期 | 变更 | 对应提交（推送后填） |
|------|------|----------------------|
| 2026-07-22 | vision / transform / SDK 文档。 | |
| 2026-07-23 | 实机视觉与初始位；`P_base` 粗核；确认右臂与法兰末端；新增 `motion/motion_runtime.py`。 | |
| 2026-07-23 | motion 增加选中线缆可视化确认窗（`show_vision_preview`）。 | |
| 2026-07-30 | 重采标定 session_20260729；transform 指向新 hand_eye_result。 | |
| 2026-07-30 | motion 目标改为夹具 TCP；`gripper_offset_flange_mm` 按实机微调。 | |
| 2026-07-30 | 接入 PGEA-15 夹爪；`full_cycle` 基座竖直松紧探测；新增 `CABLE_LOOSE_PROBE.md`。 | |
| 2026-07-30 | 手眼采集/求解脚本与文档迁入 `hand_eye/`。 | |
| 2026-07-30 | 减少 full_cycle 终端确认（home/hold/grip/probe 自动）。 | `b37da57` |
| 2026-08-17 | 新增 `ui/` 上位机（检测左→右编号、选线夹取、美化工控台）；`MotionSession` + `execute_full_cycle_from_camera_point`；开始夹取后清检测冻结画面。 | `94270cd` |
| 2026-08-17 | 回程改为去程逆序：停靠→预抓取→home 笛卡尔，再锁 `home_joints`（避免从停靠关节回零撞电气柜）。 | `94270cd` |
| 2026-08-17 | 补充 `docs/` 项目说明与专利写作参考。 | `94270cd` |
| 2026-09-01 | 位置模式下增加双向分段探测、反馈监测、运行记录和阈值标定脚本。 | `c4cae88` |
