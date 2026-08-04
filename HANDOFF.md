# 机械臂 D435 线缆抓取项目交接说明

## 1. 项目目标

本项目使用眼在手上（Eye-in-Hand）配置：Intel RealSense D435 刚性安装在机械臂末端法兰上。后续目标是完成以下闭环：

```text
D435 彩色图像
  -> YOLO11 实例分割得到每条线缆的掩膜
  -> 彩色坐标与对齐深度图匹配
  -> 选定实例的三维目标点/抓取姿态
  -> 相机坐标转换到机器人基座坐标
  -> 机械臂运动至预抓取位和抓取位
```

## 2. 当前完成状态

### 已采集数据

- 会话目录：`data/session_20260729_151709/`（2026-07-29 重采）
- 图片数量：30 张，彩色图分辨率均为 `1280 x 720`
- CSV：`samples.csv`，每行包含图片路径和机械臂法兰 `x,y,z,a,b,c`
- 棋盘格：`11 x 7` 个内角点（纸面为 `12 x 8` 个方格，calib.io `8x12`），单格实际边长 `20 mm`
- D435 彩色相机内参：`camera_intrinsics.json`

### 手眼标定结果

计算脚本为 `hand_eye/run_hand_eye_calibration.py`，结果为：

- `data/session_20260729_151709/hand_eye_result.json`
- 位姿假设：法兰相对机器人基座；`x,y,z` 单位 mm；`A,B,C` 为外旋 `xyz`；角度单位为度
- 求解使用 25 组训练样本；保留 `1,6,13,18,24` 五组作为独立验证

当前标定通过 OpenCV 官方 `cv2.calibrateHandEye()` 的 Park 方法计算，输出的变换为 `T_flange_camera`，其含义是：**将 D435 彩色相机坐标中的点/位姿转换到机器人末端法兰坐标系。**

```text
T_flange_camera =
[[-0.999927,  0.012046,  0.000878, 24.482]
 [-0.012077, -0.998028, -0.061601, 19.415]
 [ 0.000135, -0.061608,  0.998100, 81.126]
 [ 0.000000,  0.000000,  0.000000,  1.000]]
```

相机原点在法兰坐标系中的位置约为 `[24.482, 19.415, 81.126] mm`。

独立验证残差为：平移 RMS `4.066 mm`、最大 `4.978 mm`；旋转 RMS `0.827 deg`、最大 `1.028 deg`。训练组平移 RMS `5.385 mm`。

## 3. 坐标系和核心公式

建议始终采用齐次变换 `T_A_B`，表示“将 B 坐标系中的坐标转换到 A 坐标系”。

```text
B: 机器人基座（base）
F: 机器人末端法兰（flange）
C: D435 彩色相机（color camera）
O: 线缆目标/抓取点（object）
```

运行时从机器人读取当前 `T_base_flange`，视觉模块计算 `T_camera_object`。目标在机器人基座坐标中的位姿为：

```text
T_base_object = T_base_flange × T_flange_camera × T_camera_object
```

若只计算三维目标点，则使用：

```text
P_base = T_base_flange × T_flange_camera × P_camera
```

机器人最终执行的是 TCP 位姿，而不是法兰位姿。需要额外明确并配置 `T_flange_tcp`；根据抓取姿态 `T_object_tcp` 计算期望法兰位姿后，再发送给机器人控制接口。

## 4. 后续视觉流程

### 4.1 采集彩色图和对齐深度图

运行时不要只采集彩色流。应同时启用 D435 的彩色流与深度流，并将深度对齐到彩色图：

```python
align = rs.align(rs.stream.color)
frames = align.process(pipeline.wait_for_frames())
color_frame = frames.get_color_frame()
aligned_depth_frame = frames.get_depth_frame()
```

YOLO11 的掩膜像素坐标必须对应 `color_frame`；后续深度必须从同一帧的 `aligned_depth_frame` 读取。不能将未对齐的原始深度图像素直接套用到彩色掩膜上。

深度流和颜色流的分辨率应在运行时打印、检查。若 YOLO 推理前对彩色图缩放或填充，必须把掩膜还原到原始彩色分辨率后才能查询对齐深度。

### 4.2 YOLO11 实例分割

输入 D435 原始彩色图像，获取每个线缆实例的：

- `class_id`、置信度；
- 实例掩膜（恢复到原始 `1280 x 720` 分辨率）；
- 可选的边界框和实例编号。

目标选择策略不能依赖 YOLO 输出的实例顺序。建议由上层明确指定规则，例如：置信度最高、距画面中心最近、用户点击选择、或距离某个工作区域最近。

### 4.3 从实例掩膜获得稳定三维点

不要使用单个像素深度。应执行：

1. 从实例掩膜内剔除边缘区域和深度为 0 的像素；
2. 仅保留合理工作距离内的深度值；
3. 使用深度中位数或去除异常值后的中位数；
4. 选择掩膜中心附近、深度有效且远离掩膜边缘的像素作为抓取候选点；
5. 使用当前彩色相机内参将像素 `(u, v, depth)` 反投影为 `P_camera`。

推荐直接使用 RealSense SDK 的反投影函数，并使用与当前彩色流匹配的内参：

```python
point_camera_m = rs.rs2_deproject_pixel_to_point(color_intrinsics, [u, v], depth_m)
```

注意 SDK 通常以米输出三维点，而当前机器人和手眼标定使用 mm。进入矩阵计算前必须统一单位：`point_camera_mm = 1000 * point_camera_m`。

### 4.4 目标姿态的定义

实例分割加深度可以可靠地给出线缆上的**三维位置**，但不会自动给出完整、唯一的 6D 抓取姿态。

对于放置在平面上的线缆，建议先实现“固定朝下抓取”的策略：

- 抓取点：线缆掩膜中部的有效三维点；
- 接近方向：工作平面法向的反方向（夹爪从上方接近）；
- 夹爪横向朝向：通过掩膜或局部点云 PCA 估计线缆局部切线；
- 剩余绕接近轴的自由度：根据夹爪结构设为固定偏角，或使夹爪闭合方向垂直于线缆切线。

应把该策略输出为 `T_camera_object` 或直接输出 `T_base_tcp_goal`。必须在仿真、低速和无载荷条件下验证姿态方向，避免发生反向接近或碰撞。

## 5. 机器人运动规划与安全

建议将运动拆为：

1. **感知位**：机械臂到达预先验证的、棋盘格/工作区可见的观察姿态；
2. **预抓取位**：目标点上方的安全高度，例如沿工作平面法向上方 `50-100 mm`；
3. **抓取位**：从预抓取位沿接近方向低速直线下降；
4. **闭合夹爪**：确认夹爪状态或力/位置反馈；
5. **撤离位**：沿原路径或安全方向抬升。

控制模块应在下发运动前检查：

- 目标是否在定义的安全工作空间内；
- 目标深度是否有效，且视觉置信度满足阈值；
- 目标姿态是否可达，是否存在逆解、碰撞或奇异位姿风险；
- 当前法兰位姿是否与拍摄帧时刻一致；机器人移动后不得继续使用旧图像的目标坐标；
- 机器人急停、速度倍率、碰撞检测和人工接管是否有效。

第一阶段仅输出并显示目标基座坐标，不允许自动运动。完成多次人工核对后，再开放低速预抓取位运动，最后才允许自动执行抓取路径。

## 6. 建议的后续模块

```text
vision_runtime.py
  - D435 color + aligned depth streaming
  - YOLO11 instance segmentation inference
  - instance selection
  - mask depth filtering and deprojection

coordinate_transform.py
  - load hand_eye_result.json
  - load/convert current robot flange xyzabc
  - T_base_object and T_base_tcp_goal calculation

target_pose.py
  - cable centerline/tangent estimation
  - fixed-downward grasp pose construction

robot_adapter.py
  - read current flange pose
  - send only validated Cartesian target poses
  - safety/workspace checks

main.py
  - orchestrate observation, visual target selection, validation, and motion states
```

## 7. 当前环境与运行命令

- Python 环境：`F:\anaconda3\envs\TJRobot311`
- 已安装：`pyrealsense2`、`numpy`、OpenCV 4.10、YOLO11 所需的 `ultralytics`
- 手眼计算使用 OpenCV 官方 `cv2.calibrateHandEye()`，当前方法为 `CALIB_HAND_EYE_PARK`。

重算当前手眼结果：

```powershell
& 'F:\anaconda3\envs\TJRobot311\python.exe' .\hand_eye\run_hand_eye_calibration.py .\data\session_20260729_151709 --square-size-mm 20 --euler-order xyz --angle-unit degrees --validation-ids 1,6,13,18,24 --method park
```

## 8. 后续开发前需要确认的信息

1. YOLO11 实例分割模型路径、类别名称及推理框架版本；
2. 夹爪类型、TCP 定义和 `T_flange_tcp`；
3. 机器人上位机/API 的通信方式、位姿格式、坐标系定义和安全控制能力；
4. 工作平面相对基座的高度/法向，或用于实时估计该平面的视觉方案；
5. 允许的抓取误差、速度和安全边界；
6. 是否只需要线缆上的三维目标点，还是必须生成完整的 6D 抓取姿态。
