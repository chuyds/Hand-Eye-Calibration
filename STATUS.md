# 项目任务状态（动态维护）

> 用途：跟踪已完成 / 未完成任务及验证情况。  
> 维护规则：每完成或验证一项，立即更新本文件的状态、日期与备注；不要只改代码不改文档。

**最后更新：** 2026-07-30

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
hand_eye/    手眼采集与求解 — 见 hand_eye/README.md
vision/      视觉感知 — 初始测试位已实机跑通
transform/   坐标变换 — session_20260729 手眼已启用；待 motion 复测 P_base
motion/      抓取 + 夹爪 + 基座竖直松紧探测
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
| V9 | 选中线缆可视化确认 | `已完成` | 待实机看窗 | motion 弹窗：绿=选中，红点=取点；Enter确认 Esc取消 |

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
| M6 | 基座 Z 松紧探测 | `已完成` | **待 full_cycle 实机验** | ±3 mm，先上后下；见 `CABLE_LOOSE_PROBE.md` |
| M7 | 松紧判定阈值标定 | `未开始` | — | 调 `probe_loose_ratio` / `probe_tight_ratio` |

入口：`motion/motion_runtime.py`。说明：`motion/README.md`、`motion/CABLE_LOOSE_PROBE.md`。

---

## 5. 工程模块落地

| ID | 模块 | 状态 | 备注 |
|----|------|------|------|
| E1 | `vision/vision_runtime.py` | `已完成` | |
| E2 | `transform/coordinate_transform.py` | `已完成` | |
| E3 | `motion/motion_runtime.py` | `已完成` | 含夹爪与 Z 探测 |
| E3b | `motion/dh_gripper.py` | `已完成` | PGEA，开合已测 |
| E4 | 根目录 `main.py` | `未开始` | 目前可直接跑 motion |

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

1. 关闭 DHGripperUI 后跑 `full_cycle`  
2. 看终端 `[probe] verdict=` 与上下 `ratio`  
3. 按松/紧误判微调探测阈值与夹持力  

---

## 8. 变更记录

| 日期 | 变更 |
|------|------|
| 2026-07-22 | vision / transform / SDK 文档。 |
| 2026-07-23 | 实机视觉与初始位；`P_base` 粗核；确认右臂与法兰末端；新增 `motion/motion_runtime.py`。 |
| 2026-07-23 | motion 增加选中线缆可视化确认窗（`show_vision_preview`）。 |
| 2026-07-30 | 重采标定 session_20260729；transform 指向新 hand_eye_result。 |
| 2026-07-30 | motion 目标改为夹具 TCP；`gripper_offset_flange_mm` 按实机微调。 |
| 2026-07-30 | 接入 PGEA-15 夹爪；`full_cycle` 基座竖直松紧探测；新增 `CABLE_LOOSE_PROBE.md`。 |
| 2026-07-30 | 手眼采集/求解脚本与文档迁入 `hand_eye/`。 |
