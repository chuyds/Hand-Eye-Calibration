# `ui/` 线缆松紧探测上位机

日常操作入口（推荐）。相机预览 + 检测编号 + 选线 + 触发抓取探测；抓取段复用 `motion` 逻辑。

## 启动

工作目录为**项目根目录**，环境用 `TJRobot311`：

```text
python -m ui
```

或在 IDE 中运行 `ui/__main__.py`（Working directory = 项目根）。

依赖：`PySide6`（未装则 `pip install PySide6`）。

## 操作顺序

1. **连接相机** → 左侧实时预览  
2. **连接机械臂** → 成功后自动回初始位（后台线程，勿重复点）  
3. **检测** → 对当前帧分割；结果按 bbox 中心 **左→右** 编号 `#1…#N`，预览冻结显示编号叠加
4. 在列表或编号框改选目标（叠加高亮更新，仍保持冻结画面）  
5. **开始夹取** → 弹窗确认 → **清除冻结画面并恢复实时预览** → `full_cycle`  
6. 需要时可 **回初始位** / **断开**

## 按钮一览

| 按钮 | 作用 |
|------|------|
| 连接 / 断开相机 | D435 预览与检测 |
| 连接 / 断开机械臂 | 连臂+夹爪；连接后自动回初始位 |
| 回初始位 | 关节回 `home_joints_deg` |
| 检测 | 当前帧 YOLO；左→右编号 |
| 开始夹取 | UI 确认后执行探测闭环 |

## 代码结构

| 文件 | 作用 |
|------|------|
| `main_window.py` | 主窗口（浅色工控台布局） |
| `styles.py` | 全局样式（钢青主色 + 琥珀夹取） |
| `camera_controller.py` | 相机 + 检测编号 |
| `robot_controller.py` | 封装 `MotionSession` |
| `workers.py` | 后台线程，避免卡 UI |
| `__main__.py` | 入口 |

运动参数仍在 `motion/motion_runtime.py` 的 `CONFIG`；夹爪使用前请关闭 DHGripperUI。

CLI 仍可直接跑 `motion/motion_runtime.py`；日常优先用本上位机。
