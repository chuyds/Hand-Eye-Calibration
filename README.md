# Hand-Eye-Calibration

眼在手上线缆抓取相关工程：手眼标定 → 视觉 → 坐标变换 → 运动与松紧探测。

| 目录 / 入口 | 说明 |
|-------------|------|
| [`hand_eye/`](hand_eye/README.md) | D435 采集与手眼求解（`capture_realsense_images.py`、`run_hand_eye_calibration.py`） |
| [`vision/`](vision/README.md) | YOLO 分割与 `P_camera` |
| [`transform/`](transform/README.md) | `P_camera` → `P_base`（加载 `hand_eye_result.json`） |
| [`motion/`](motion/README.md) | 接近、夹爪、基座竖直松紧探测 |
| [`data/`](data/) | 标定会话数据（`session_*`） |
| [`STATUS.md`](STATUS.md) | 任务状态 |

手眼标定的采集与计算步骤见 **[`hand_eye/README.md`](hand_eye/README.md)**。
