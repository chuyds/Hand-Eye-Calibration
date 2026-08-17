# Hand-Eye-Calibration

眼在手上线缆抓取相关工程：手眼标定 → 视觉 → 坐标变换 → 运动与松紧探测。

| 目录 / 入口 | 说明 |
|-------------|------|
| [`ui/`](ui/README.md) | **日常入口**：PySide6 上位机（预览 / 检测编号 / 选线 / 夹取探测） |
| [`hand_eye/`](hand_eye/README.md) | D435 采集与手眼求解（`capture_realsense_images.py`、`run_hand_eye_calibration.py`） |
| [`vision/`](vision/README.md) | YOLO 分割与 `P_camera` |
| [`transform/`](transform/README.md) | `P_camera` → `P_base`（加载 `hand_eye_result.json`） |
| [`motion/`](motion/README.md) | 接近、夹爪、基座竖直松紧探测（CLI + `MotionSession`） |
| [`data/`](data/) | 标定会话数据（`session_*`） |
| [`STATUS.md`](STATUS.md) | 任务状态 |

日常操作：`python -m ui`（工作目录为项目根，环境 `TJRobot311`）。  
手眼标定步骤见 **[`hand_eye/README.md`](hand_eye/README.md)**。
