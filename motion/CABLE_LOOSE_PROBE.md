# 线缆松紧探测说明

`full_cycle` 在停靠位夹住目标线缆后，保持**位置模式**，沿基座竖直方向分段测试上下两个方向。探测期间读取机器人位置、速度、电流、实际扭矩和扰动估计；一旦反馈显示持续受力，就停止当前短轨迹并回到停靠位。

相关代码：

- `motion/motion_runtime.py`：探测动作、反馈监测、判定和运行记录
- `motion/calibrate_probe.py`：从已知松/紧记录生成阈值
- `motion/dh_gripper.py`：大寰 PGEA 夹爪封装

本版本**不切换力矩模式**，不会调用 `set_state(..., 3)`。

---

## 1. 坐标和动作约定

当前坐标约定为：

| 轴 | 含义 |
|----|------|
| X | 右 |
| Y | **下**（竖直） |
| Z | **前**（前后） |

开关可能在线缆上方或下方，因此探测两个方向：

```text
-Y（先上） -> 回夹取停靠位 -> +Y（再下）
```

每个方向最多探测 5 mm，分段步长为：

```text
1.5 + 1.5 + 1.0 + 0.5 + 0.5 mm
```

0.5 mm 只用于临界点确认，不作为全程固定步长。探测速度默认 `5 mm/s`，加速度默认 `10 mm/s^2`。

---

## 2. 流程

```text
夹爪开到约 22%
  -> 初始观测位 -> 视觉 -> P_base
  -> 预抓取 -> 停靠位 -> 夹爪闭合
  -> 静止 0.5 s，采集反馈基线
  -> -Y 分段探测（每段采样，受力后结束当前方向）
  -> 回停靠位
  -> +Y 分段探测（即使 -Y 受力也必须继续）
  -> 回停靠位
  -> 输出 verdict，保存 JSON 记录
  -> 松开夹爪 -> 停靠 -> 预抓取 -> 初始位
```

每段目标都根据当前实到法兰位姿计算，避免上一段理论位置的累积误差。

---

## 3. 反馈和受力事件

夹紧后的基线采用约 50 Hz 采样，计算每个信号的中位数和 MAD。探测过程中使用“当前值 - 基线”的相对变化：

- `fb_joint_sToq`：反馈关节实际扭矩
- `fb_joint_cToq`：反馈关节电流
- `est_joint_force`：关节扰动估计
- `est_cart_fn`：末端笛卡尔扰动估计（使用平移分量）
- `fb_joint_pos` / `fb_joint_vel`：实际运动和速度
- PGEA 当前位置：判断夹爪是否滑线

单个尖峰不会触发停止。`classify` 模式要求负载信号连续多个采样点、并持续达到设定时间；到达阈值后停止短轨迹，再在停留期间确认负载是否保持。`record` 模式不产生自动 verdict，但默认保留较保守的回退阈值作为明显受力保护；可用 `probe_record_load_stop=False` 临时关闭该保护（仅在确认 5 mm 行程安全时使用）。

如果机器人状态异常、反馈结构无效或夹爪位置变化超过 `probe_gripper_slip_pos`，当前方向标记为 `INVALID`，探测停止并输出 `unknown`。

---

## 4. 判定规则

项目语义为：

- `loose`：线缆未接入开关，另一端自由
- `tight`：线缆已接入开关，存在固定端
- `unknown`：反馈或运动响应不足以作出可靠判断

方向状态：

| 状态 | 含义 |
|------|------|
| `FREE` | 当前段完成，反馈保持在自由线缆范围 |
| `TENSION` | 持续负载、运动跟踪异常或明显受阻 |
| `AMBIGUOUS` | 反馈处于边界，无法确认 |
| `INVALID` | 机器人/夹爪反馈无效 |

综合判定：

```text
任一方向出现过 FREE 分段 -> loose
两方向都 TENSION        -> tight，记录原因 both_blocked
没有 FREE 且出现 AMBIGUOUS/INVALID -> unknown
只有一个方向完成探测    -> unknown
```

某个方向明确受力或处于边界时，只停止该方向并回到夹取停靠位，然后继续测试另一方向。一个方向只要曾完成过 `FREE` 分段，即使之后因松弛耗尽变成 `TENSION`，仍按 `loose` 处理。这样可以区分“一个方向紧、另一个方向松”的 `loose` 线缆和“两方向都紧”的 `tight` 线缆。反馈无效时停止整个探测并输出 `unknown`。两方向都在起始阶段受阻时，输出 `tight`，日志记录 `both_blocked` 供排查碰撞、卡线或夹具问题。

---

## 5. 运行模式和配置

顶部 `CONFIG` 关键项：

| 键 | 默认 | 含义 |
|----|------|------|
| `probe_step_schedule_mm` | `(1.5, 1.5, 1.0, 0.5, 0.5)` | 每个方向的分段步长 |
| `probe_mm` | `5.0` | 最大总行程（兼容旧键） |
| `probe_axis` | `"y"` | 探测轴 |
| `probe_up_sign` | `-1` | 先上方向 |
| `probe_movl_vel` / `acc` | `5` / `10` | 探测速度和加速度 |
| `probe_baseline_s` | `0.5` | 夹紧后基线采样时间 |
| `probe_dwell_s` / `persist_s` | `0.6` / `0.2` | 到段末后的负载保持确认 |
| `probe_mode` | `"classify"` | `record` 只记录；`classify` 启用 verdict |
| `probe_record_load_stop` | `True` | 未标定阶段是否启用回退受力停机保护 |
| `probe_calibration_path` | `data/probe_calibration.json` | 标定阈值文件 |
| `probe_log_dir` | `data/probe_runs` | 运行记录目录 |
| `probe_gripper_slip_pos` | `50` | PGEA 位置变化保护阈值 |
| `probe_gripper_poll_hz` | `10` | 限制夹爪串口轮询频率 |

首次实机运行保持：

```python
"probe_mode": "record"
```

这样会执行分段动作并保存反馈，但最终返回 `unknown`，适合建立已知松/紧样本。完成阈值标定后改为：

```python
"probe_mode": "classify"
```

---

## 6. 生成标定阈值

先把已知状态的运行记录分别放入（可以使用多个目录）：

```text
data/probe_runs/loose/
data/probe_runs/tight/
```

然后运行：

```powershell
python -m motion.calibrate_probe `
  --loose-dir data/probe_runs/losse_3 data/probe_runs/losse_4 `
  --tight-dir data/probe_runs/tight_3 data/probe_runs/tight_4 `
  --output data/probe_calibration.json `
  --max-expected-slack-mm 5
```

标定脚本只使用标记为 `FREE` 的分段建立自由线缆响应分布，不会把松弛耗尽后的 `TENSION` 分段算入自由噪声。它还会比较紧线缆的最小峰值；没有足够分离度的信号会写入 `disabled_signals`，在 `classify` 模式下不会再使用未标定回退阈值。

SDK 的绝对扭矩值会受末端负载和重心影响。当前第一版使用相对基线，不要求先进入力矩模式；如果基线漂移很大，再考虑通过 SDK 配置正确的工具动力学参数。

---

## 7. 日志和验证

每次探测保存一个 JSON 文件，包含：

- 基线中位数和 MAD；
- 每个方向、每个分段的指令/实际位移；
- 每个采样点的电流、扭矩、扰动、位置、速度和夹爪位置；
- 受力开始位置、停止原因和 provisional verdict；
- 最终 verdict。

建议按以下顺序验证：

1. 不夹线，确认位置模式反馈基线稳定。
2. 已知松线缆执行多次 `record`。
3. 已知紧线缆执行多次 `record`。
4. 观察两类记录中受力起点和反馈峰值是否分离。
5. 生成 `probe_calibration.json`，切换 `classify`。
6. 最后接入完整 `full_cycle`。

实机运行前确认急停可用、上下方向各有至少 5 mm 安全空间，并关闭 DHGripperUI，避免抢占 COM3。
