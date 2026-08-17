# `vision/vision_runtime.py` 说明

本文说明视觉感知脚本做了什么、怎么选线缆、以及各个函数的职责。  
**本模块只输出相机坐标系下的三维点 `P_camera`，不做手眼变换，也不控制机械臂。**

---

## 1. 怎么运行 / 怎么调参

**直接运行源码即可**（Cursor / PyCharm 打开文件后点 Run），不需要敲命令行。

参数在文件顶部的 `CONFIG` 里硬编码，改完保存再运行：

```python
CONFIG = {
    "model_path": _PROJECT_ROOT / "model" / "best.pt",
    "conf": 0.25,
    "select_strategy": "highest_conf",  # 或 "nearest_center"
    "device": None,
    "color_width": 1280,
    "color_height": 720,
    "depth_width": 848,
    "depth_height": 480,
    "fps": 30,
    "min_depth_m": 0.15,
    "max_depth_m": 1.50,
}
```

窗口操作：

| 按键 | 作用 |
|------|------|
| `Space` / `S` | 对**当前这一帧**做一次分割+取点并打印 |
| `Q` / `Esc` | 退出并关闭相机 |

---

## 2. 后续集成方便吗？

方便。命令行只是以前演示用的；现在集成方式是 **import 函数**，例如将来主程序：

```python
from vision.vision_runtime import RealSenseCamera, WireSegmenter, run_vision_once, CONFIG

camera = RealSenseCamera(...)
segmenter = WireSegmenter(CONFIG["model_path"], conf=CONFIG["conf"])
frames = camera.wait_for_frames()
result = run_vision_once(frames, segmenter, select_strategy=CONFIG["select_strategy"])
# result.camera_point.point_camera_mm  -> 交给 transform 模块
```

`main()` 只负责“单独调试本模块时的预览循环”；真正业务逻辑在 `run_vision_once` 等可复用函数里。

---

## 3. 整体在干什么

1. **自己连接** Intel RealSense D435（`pyrealsense2`）
2. 同时开彩色流和深度流，并把深度**对齐到彩色图**
3. 用 YOLO11seg 对当前彩色图做线缆实例分割
4. 从多根线缆里**按策略选一根**
5. 在掩膜内取稳健深度，反投影成 `P_camera`（mm）
6. 窗口叠加显示，终端打印

```text
D435 彩色图 + 对齐深度
  -> YOLO11seg 得到若干 wire 实例
  -> select_instance 选出一根
  -> 掩膜内稳健深度 + 反投影
  -> 输出 P_camera (mm)
```

---

## 4. 能不能自己连 D435？

**能。** `RealSenseCamera` 内部直接打开相机。  
前提：已装 `pyrealsense2`，D435 已连接且未被其它程序占用。

---

## 5. 实例分割怎么做？

`WireSegmenter`：

1. 加载 `CONFIG["model_path"]`（默认 `model/best.pt`）
2. 对当前彩色图推理
3. 每个检出目标变成一个 `SegmentInstance`（类别、置信度、掩膜、框）
4. 掩膜会还原到原图分辨率

置信度阈值看 `CONFIG["conf"]`。

---

## 6. 多根线时怎么选一根？

`select_instance()`，由 `CONFIG["select_strategy"]` 控制：

| 策略 | 含义 |
|------|------|
| `highest_conf`（默认） | 选置信度最高的实例 |
| `nearest_center` | 选外接框中心离画面中心最近的实例 |

上位机 `ui` 用 `sort_instances_left_to_right` 按 bbox 中心 **左→右** 编号 `#1…#N`，由操作员选号；CLI 仍可用上表策略自动选一根。

---

## 7. `P_camera` 怎么算？

`estimate_camera_point_from_mask()`：

1. 掩膜轻微腐蚀，减弱边缘坏深度  
2. 过滤无效/过近/过远深度（`min_depth_m` ~ `max_depth_m`）  
3. 有效深度取中位数  
4. 在质心附近选深度接近中位数的像素  
5. `rs.rs2_deproject_pixel_to_point` 反投影，米 → mm  

得到的是 **D435 彩色相机坐标系**下的点，不是机器人基座坐标。

---

## 8. 数据结构

| 类型 | 含义 |
|------|------|
| `AlignedFrames` | 对齐后的彩色、深度（米）、彩色内参、时间戳 |
| `SegmentInstance` | 一个线缆实例 |
| `CameraPointEstimate` | 像素、深度、`P_camera` 等 |
| `VisionResult` | 选中的实例 + 相机点 |

---

## 9. 类与函数一览

### `RealSenseCamera`

| 方法 | 做什么 |
|------|--------|
| `start()` | 打开 D435 |
| `stop()` | 关闭相机 |
| `wait_for_frames()` | 取一帧对齐的彩色+深度 |

### `WireSegmenter`

| 方法 | 做什么 |
|------|--------|
| `predict(color_bgr)` | 返回实例列表 |

### 其它

| 函数 | 做什么 |
|------|--------|
| `select_instance` | 按策略选一根线 |
| `sort_instances_left_to_right` | 按 bbox 中心 X 左→右排序（UI 编号） |
| `estimate_camera_point_from_mask` | 掩膜 → `P_camera` |
| `run_vision_once` | **集成用核心接口**：分割→选择→取点 |
| `draw_selection_preview` | 编号叠加预览（默认 `#1…N`） |
| `print_vision_result` / `draw_overlay` | 打印 / 画预览 |
| `main` | 单独调试入口（读 `CONFIG`） |

---

## 10. 本模块不做的事

- 不算 `P_base` → `transform/`
- 不读法兰位姿、不发运动 → `motion/`
- 不生成完整 6D 抓取姿态
