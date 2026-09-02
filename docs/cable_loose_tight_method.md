# 线缆松紧状态检测方法说明

## 1. 目的和适用范围

本文档说明本项目在机械臂夹取线缆后，如何判断线缆是松还是紧。

这里的状态定义为：

- `loose`：线缆未接入开关，开关端处于自由状态；
- `tight`：线缆已接入开关，线缆两端都受到约束；
- `unknown`：反馈异常、信号不明确或探测未完成，不能可靠判断。

线缆的一端通常已经固定，另一端可能位于机械臂上方或下方。由于运行前不知道开关位于哪一侧，机械臂必须沿上下两个方向分别探测。

本方法使用机械臂位置模式和 SDK 反馈，不切换力矩模式，不调用 `set_state(..., 3)`。

## 2. 核心判断思想

机械臂夹住线缆后，分别向 `-Y` 和 `+Y` 方向做小距离移动：

```text
夹紧线缆
  -> 向 -Y 探测
  -> 回到夹取停靠位
  -> 向 +Y 探测
  -> 回到夹取停靠位
  -> 综合两个方向的结果
```

基座坐标约定如下：

| 轴 | 方向 |
|---|---|
| X | 右 |
| Y | 下 |
| Z | 前 |

因此当前配置中：

```text
-Y = 向上探测
+Y = 向下探测
```

每个方向的最大探测距离为 5 mm，分段移动：

```text
1.5 mm + 1.5 mm + 1.0 mm + 0.5 mm + 0.5 mm
```

每段目标都从当前实际法兰位姿重新计算，不使用上一段的理论目标累加，避免实际位姿误差逐段累积。

## 3. 为什么受力后还要探测另一方向

如果第一次移动就出现 `TENSION`，不能直接判为 `tight`。

例如：

```text
-Y = TENSION，+Y = FREE
```

这可能表示线缆的固定端在 `-Y` 方向，而开关端没有接入、在 `+Y` 方向自由，因此应该判为 `loose`。

只有两个方向都确认受阻时，才可以判定线缆两端都受到约束：

```text
-Y = TENSION，+Y = TENSION -> tight
```

所以当前流程中：

- `TENSION`：只停止当前方向，回停靠位后继续另一个方向；
- `AMBIGUOUS`：只停止当前方向，回停靠位后继续另一个方向；
- `INVALID`：反馈或机器人状态异常，停止整个探测并输出 `unknown`。

## 4. 单方向状态定义

每个方向由多个探测分段组成。

| 状态 | 判断条件 | 含义 |
|---|---|---|
| `FREE` | 当前分段完成，实际位移正常，反馈未持续超过阈值 | 当前方向可以自由移动 |
| `TENSION` | 负载反馈持续超过阈值，或运动出现明显受阻 | 当前方向受到线缆约束 |
| `AMBIGUOUS` | 信号接近阈值、持续性不足或运动结果处于边界 | 当前方向无法确认 |
| `INVALID` | 机器人状态、反馈数据或夹爪反馈无效 | 当前探测无效 |

需要记录“曾经出现过的自由分段”。例如一个方向的状态序列为：

```text
FREE -> FREE -> TENSION
```

这表示机械臂先释放了线缆松弛，之后才把松弛量耗尽。根据当前项目约定，只要该方向曾出现 `FREE`，就已经证明存在自由端，因此该线缆判为 `loose`。

## 5. 综合判定规则

综合两个方向时使用以下优先级：

```text
存在 INVALID                         -> unknown
任一方向曾出现过 FREE 分段             -> loose
两个方向都是 TENSION，且没有 FREE 分段  -> tight
没有 FREE，且出现 AMBIGUOUS             -> unknown
探测方向数量不足                       -> unknown
```

对应关系如下：

| `-Y` | `+Y` | 结果 |
|---|---|---|
| `FREE` | `TENSION` | `loose` |
| `TENSION` | `FREE` | `loose` |
| `FREE` | `FREE` | `loose` |
| `TENSION` | `TENSION` | `tight` |
| `AMBIGUOUS` | `TENSION` | `unknown` |
| `TENSION` | `AMBIGUOUS` | `unknown` |
| `INVALID` | 任意 | `unknown` |

## 6. 反馈采集、基线和受力判断原理

这一节解释程序如何从 SDK 数值判断“当前方向能不能自由移动”。程序没有直接读取“线缆已连接”信号，而是观察线缆的拉力通过夹具传到机械臂关节后，引起的反馈变化。

### 6.1 为什么不能直接比较绝对扭矩

机器人即使没有拉紧线缆，关节反馈也不会是零。末端夹具重量、夹爪姿态、重力补偿误差、线缆被夹住时的预载荷，都会让反馈存在一个固定偏置。

因此下面两种绝对值都不能直接作为判断依据：

```text
fb_joint_sToq > 某个固定值
est_joint_force > 某个固定值
```

同一根线缆换一个姿态，绝对值可能就变了。程序采用“夹紧后当前姿态的反馈作为零点”，只看探测过程中相对于这个零点增加了多少。

### 6.2 第一步：夹紧后建立基线

夹爪闭合后，机械臂先在停靠位保持不动约 `0.5 s`，以约 `50 Hz` 采集多次反馈。对每个信号分别计算：

```text
baseline[k] = 夹紧后采样值的中位数
noise[k]    = 夹紧后采样值的 MAD（稳健噪声尺度）
```

使用中位数而不是第一帧，是为了不让偶发通信抖动或单个尖峰决定基线。这个基线包含了当前姿态下的夹具重量、重力和夹紧预载荷，后面会从探测反馈中扣除。

### 6.3 第二步：把每个采样转换成“相对负载变化”

探测时机器人约每 `20 ms` 读取一次反馈。对于任意时刻 `t` 和信号 `k`，先计算：

```text
delta[k,t] = abs(feedback[k,t] - baseline[k])
```

SDK 返回的关节信号是 7 个关节组成的向量。程序将向量压缩为一个最敏感关节的变化量：

```text
delta_sToq[t]   = max(abs(fb_joint_sToq[t]   - baseline_sToq))
delta_force[t]  = max(abs(est_joint_force[t] - baseline_force))
```

这样不要求预先知道“线缆受力会主要影响哪一个关节”。只要任意一个关节明显增加负载，就会反映到该方向的分数中。

### 6.4 第三步：用标定阈值计算受力分数

阈值来自已知松线样本中 `FREE` 分段的响应范围，并加入噪声裕量。当前标定得到：

```text
fb_joint_sToq    threshold = 1.3869
est_joint_force  threshold = 1.4204
```

每个采样点会计算无量纲分数：

```text
score_sToq  = delta_sToq  / 1.3869
score_force = delta_force / 1.4204
score(t)    = max(score_sToq, score_force)
```

分数的含义是：

| 分数 | 含义 |
|---:|---|
| `< 1` | 变化仍在已知自由线缆的范围内 |
| `>= 1` | 变化超过自由线缆范围，可能已经受力 |

例如：

```text
delta_sToq = 0.60  -> score = 0.60 / 1.3869 = 0.43
delta_sToq = 2.00  -> score = 2.00 / 1.3869 = 1.44
```

第二种情况虽然超过阈值，但还不能凭一个采样点判定受力，因为机械臂启停时也可能产生短暂尖峰。

`fb_joint_cToq` 当前没有启用，因为它在松线和紧线样本中的响应范围重叠；`est_cart_fn` 当前实机反馈基本为零，也没有启用。它们仍会记录在 JSON 中，方便以后重新标定。

### 6.5 第四步：用持续性过滤尖峰

程序要求受力分数同时满足：

1. `score(t) >= 1`；
2. 连续多个采样点超过阈值，默认至少 3 个点；
3. 超阈值持续约 `0.2 s`。

只有满足这些条件，才产生 `load_threshold` 事件。这样可以过滤：

- 轨迹开始或结束时的瞬时冲击；
- SDK 单帧异常值；
- 关节反馈短暂抖动。

### 6.6 第五步：停止当前分段并在停留期间确认

受力事件发生时，程序立即停止当前短轨迹，并读取停止后的位姿。随后在当前位置保持约 `0.6 s`，继续采样确认负载是否保持：

```text
移动过程中超过阈值 + 停留时仍超过阈值 -> TENSION
移动过程中超过阈值 + 停留时恢复正常   -> AMBIGUOUS
移动完成且始终没有持续超阈值           -> FREE
```

另外，实际位移也会参与判断：

```text
motion_ratio = 实际沿探测方向的位移 / 本段指令位移
```

如果机器人没有完成指令位移，且反馈或机器人状态异常，会标记为 `TENSION`、`AMBIGUOUS` 或 `INVALID`，而不会把“没走到位”当成 `FREE`。

### 6.7 用一个完整例子理解

假设当前沿 `+Y` 方向执行一个 `1.5 mm` 分段：

```text
1. 夹紧后建立 baseline
2. 机械臂开始向 +Y 移动
3. 前几帧 score = 0.3、0.5、0.7，仍属于 FREE 范围
4. 后续 score = 1.2、1.4、1.5，连续超过阈值
5. 程序停止当前分段并回停靠位
6. 停留确认时 score 仍为 1.3 左右
7. 当前方向记为 TENSION
```

如果另一方向此前已经完成了一个或多个 `FREE` 分段，那么综合判定仍然是 `loose`，因为这说明线缆至少有一个自由端。只有两个方向都没有出现过 `FREE`，并且都确认 `TENSION`，才判为 `tight`。

## 7. 阈值标定

已知松线和紧线的记录使用 `record` 模式采集。标定程序只使用松线记录中明确标记为 `FREE` 的分段，不会把松弛耗尽后的 `TENSION` 分段当成自由线缆噪声。

当前标定数据目录：

```text
data/probe_runs/losse_3/
data/probe_runs/losse_4/
data/probe_runs/tight_3/
data/probe_runs/tight_4/
```

标定命令：

```powershell
python -m motion.calibrate_probe `
  --loose-dir data/probe_runs/losse_3 data/probe_runs/losse_4 `
  --tight-dir data/probe_runs/tight_3 data/probe_runs/tight_4 `
  --output data/probe_calibration.json `
  --max-expected-slack-mm 5
```

当前生成的标定文件为 [data/probe_calibration.json](../data/probe_calibration.json)，启用的信号为：

| 信号 | 阈值 | 状态 |
|---|---:|---|
| `fb_joint_sToq` | `1.3869` | 启用 |
| `est_joint_force` | `1.4204` | 启用 |
| `fb_joint_cToq` | - | 禁用，松/紧响应重叠 |
| `est_cart_fn` | - | 禁用，当前实机反馈为零 |

被标记为 `disabled_signals` 的字段在 `classify` 模式下不会再使用未标定回退阈值。

## 8. 运行模式

### `record` 模式

```python
"probe_mode": "record"
```

用于采集新样本。探测会执行并保存完整 JSON，但最终 `verdict` 固定为 `unknown`；应查看：

```text
provisional_verdict
provisional_reason
```

### `classify` 模式

```python
"probe_mode": "classify"
```

加载 `data/probe_calibration.json`，并将 `loose/tight/unknown` 返回给上位机。

切换到 `classify` 前，必须确认标定文件存在，并先用已知松线和已知紧线各运行一次。

## 9. 完整系统流程

松紧探测位于完整取线流程的夹取之后：

```text
视觉分割
  -> 深度对齐，得到 P_camera
  -> 坐标变换，得到 P_base
  -> 预抓取
  -> 夹取停靠位
  -> 夹爪闭合
  -> 建立反馈基线
  -> -Y 分段探测并回停靠位
  -> +Y 分段探测并回停靠位
  -> 输出 loose/tight/unknown
  -> 松开夹爪
  -> 停靠位
  -> 预抓取位
  -> 初始观测位
```

无论最终判定是什么，探测结束后都应执行松开和安全回程。

## 10. 实机操作和安全要求

1. 运行前关闭 DHGripperUI，避免占用夹爪串口 `COM3`。
2. 确认 `-Y`、`+Y` 两个方向各有至少 5 mm 安全空间。
3. 首次切换 `classify` 时只使用已知松线和已知紧线。
4. 急停必须处于可用状态，探测期间观察线缆、夹爪和机械臂运动。
5. 检查 JSON 中两个方向是否都被记录；只记录一个方向通常表示机器人状态异常或反馈无效。
6. 如果出现 `INVALID`、夹爪滑线、异常碰撞或回程失败，停止继续测试，保留对应 JSON 日志。

## 11. 已验证结果和限制

当前方法已经在多根更换后的松线和紧线上进行实机测试，未发现明显误判。典型记录表现为：

- 松线：至少一个方向有 `FREE` 分段，可能另一个方向为 `TENSION`；
- 紧线：两个方向在早期探测段都出现 `TENSION`。

当前方法依赖以下假设：

- 线缆未接入开关时，至少有一个探测方向能够出现可识别的 `FREE` 分段；
- 已接入线缆的两端约束能在两个方向产生持续反馈；
- 新线缆、夹取姿态和周边路径与标定样本差异不能过大。

如果线缆路径、夹爪姿态或末端负载发生明显变化，应重新使用 `record` 模式采集样本并重新标定。若新样本长期出现两个方向都无 `FREE`、或者紧线反馈不再越过阈值，应先输出 `unknown`，不要通过扩大阈值强行分类。

## 12. 相关代码

- [motion/motion_runtime.py](../motion/motion_runtime.py)：探测动作、反馈监测和综合判定；
- [motion/calibrate_probe.py](../motion/calibrate_probe.py)：从已知样本生成阈值；
- [motion/test_probe_logic.py](../motion/test_probe_logic.py)：无硬件逻辑测试；
- [motion/CABLE_LOOSE_PROBE.md](../motion/CABLE_LOOSE_PROBE.md)：详细配置和反馈字段说明；
- [data/probe_calibration.json](../data/probe_calibration.json)：当前标定结果。
