# 线缆松紧探测说明

`full_cycle` 在停靠位夹住目标线缆后，沿**基座竖直方向**先上后下各拔一小段，用机械臂是否跟得动来判断线缆是否松动；判断结束后松开夹爪，再按去程逆序回程：停靠 → 预抓取 → 初始位。

相关代码：

- `motion/motion_runtime.py` — 主流程与判定
- `motion/dh_gripper.py` — 大寰 PGEA 夹爪封装
- `motion/test_dh_gripper.py` — 夹爪单独开合测试

---

## 1. 坐标约定（重要）

与夹具偏移同一套约定（初始 ABC≈0 时基座 ≈ 法兰）：

| 轴 | 含义 |
|----|------|
| X | 右 |
| Y | **下**（竖直） |
| Z | **前**（前后） |

因此：

- 改 **Z** = 前后拔（之前误用，已改正）
- 改 **Y** = 上下拔：先上 = **Y 减小**（`probe_up_sign=-1`），再下 = **Y 增大**

---

## 2. 流程

```text
夹爪开到 ~22%（open_pos=220）
  → 初始观测位 → 视觉 → P_base
  → 预抓取 → 停靠位
  → 夹爪闭合
  → 基座 Y：先上（-Y）probe_mm（默认 3 mm）
  → 回停靠附近
  → 基座 Y：再下（+Y）probe_mm
  → 回停靠附近
  → 打印判定 loose / tight / unknown
  → 夹爪松开到 ~22%
  → 停靠位 → 预抓取 → 初始位（笛卡尔逆序回程；到位后再锁 home 关节）
```

无论判定结果如何，收尾都执行：**松开 → 停靠 → 预抓取 → 初始位**。

---

## 3. 为什么开度不是 1000

多根线缆竖直排在同一平面，间距约 **0.5 cm**。全开会碰到邻线。

| 参数 | 默认 | 含义 |
|------|------|------|
| `gripper_open_pos` | `220`（约 22%） | 接近与松开时的开度 |
| `gripper_close_pos` | `0` | 夹紧开度 |
| `gripper_force` | `40` | 夹持力 20~100 |
| `gripper_vel` | `50` | 开合速度 1~100 |
| `gripper_port` | `COM3` | USB 串口；运行前关闭 DHGripperUI |

单独测夹爪：运行 `motion/test_dh_gripper.py`。

---

## 4. 松紧判定策略

每次沿探测轴发指令位移 `probe_mm`，目标相对**当前实到法兰**：

```text
target[axis] = current[axis] + signed_d
progress = 沿指令方向的实际行程
ratio    = progress / probe_mm
```

若笛卡尔位移 < `min_cart_move_mm`（默认 0.5 mm）则跳过下发，避免 SDK
`fewer than 5 planned points` 报错。

毫米级探测的关节角变化往往 < 1°。旧逻辑用“关节已到终点”会立刻假成功，
表现为**只有偶发第一次能看到拔动**。现已改为短位移用法兰 FK 等待到位。

| 单次结果 | 条件 |
|----------|------|
| 该向“能拔动” | 运动完成且 `ratio ≥ probe_loose_ratio`（默认 0.70） |
| 该向“卡住” | 超时/报错，或 `ratio ≤ probe_tight_ratio`（默认 0.30） |

综合（先上后下）：

| 判定 | 条件 |
|------|------|
| `loose` | 上下两次都能拔动 |
| `tight` | 任一次卡住 |
| `unknown` | 介于中间或不一致 |

---

## 5. 相关 CONFIG

| 键 | 默认 | 说明 |
|----|------|------|
| `probe_axis` | `"y"` | 竖直轴；勿用 `"z"`（那是前后） |
| `probe_up_sign` | `-1` | 上方向符号（Y 向下故为 -1） |
| `probe_mm` | `3.0` | 上下各拔的距离（mm） |
| `probe_movl_vel` / `acc` | `15` | 探测段更慢 |
| `probe_loose_ratio` / `tight` | `0.70` / `0.30` | 判定阈值 |
| `use_gripper` | `True` | 是否启用夹爪 |
| `run_mode` | `full_cycle` | 完整探测流程 |

若实机发现“上/下”反了，把 `probe_up_sign` 改成 `1` 即可。

---

## 6. 实机注意

1. 急停备好；紧线缆时臂可能跟不动——代码会尽量清错并继续收尾。  
2. 日志应看到 `along base Y`，且 `probe_before` / `probe_target` 的 **Y** 相差约 3 mm（X/Z 基本不变）。  
3. Python 控夹爪时不要同时开 DHGripperUI。
