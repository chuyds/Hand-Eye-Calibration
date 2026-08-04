# 手眼标定（Eye-in-Hand）

本目录包含 D435 采集与手眼求解程序。采集数据仍写在项目根目录的 `data/session_*`。

| 文件 | 作用 |
|------|------|
| `capture_realsense_images.py` | 采集棋盘彩色图 + 导出内参 + 生成 `samples.csv` |
| `run_hand_eye_calibration.py` | 求解 `T_flange_camera`，写出 `hand_eye_result.json` |
| `README.md` | 本说明（采集步骤与计算命令） |

运行时结果由 `transform/coordinate_transform.py` 加载使用（当前指向 `data/session_20260729_151709/hand_eye_result.json`）。

---

## 1. 采集 D435 图像

连接好 D435 后，在**项目根目录**运行：

```powershell
& 'F:\anaconda3\envs\TJRobot311\python.exe' .\hand_eye\capture_realsense_images.py
```

也可在 `hand_eye/` 下运行；默认输出仍是项目根的 `data/`。

程序会打开彩色实时预览。机械臂停止并记下当前末端法兰位姿后，按 `Space` 或 `S` 保存图像；按 `Q` 或 `Esc` 结束采集。

每次运行都会创建 `data\session_YYYYMMDD_HHMMSS\`，包含：

- `images\image_001.png` 等：棋盘格彩色图
- `samples.csv`：每张图一行；将法兰位姿填入 `x,y,z,a,b,c`
- `camera_intrinsics.json`：D435 彩色流出厂内参

位姿约定须全程一致：长度（`mm`/`m`）、角度（`deg`/`rad`）、`a,b,c` 含义与旋转顺序。分辨率不得改变；裁剪/缩放或换相机后内参不可直接复用。

眼在手上：棋盘格固定在工作空间，全程不可移动。建议 ≥25 张清晰图，不同位置与旋转；保存时臂须静止。

---

## 2. 眼在手上数据采集操作步骤

开始前确认棋盘格**实际单格边长**（如 20.00 mm）。打印用 100% 比例，卡尺测量。D435 一般用出厂内参即可。

1. 将 D435 刚性安装在法兰上；采集中支架/相机/法兰不可相对移动。  
2. 棋盘格贴平固定；采集开始后不可移动。  
3. 启动采集，确认角点清晰、无严重反光/模糊/过曝。  
4. 移动到姿态，棋盘约占画面 30%–80%；臂完全停稳。  
5. 记录法兰相对基座的 `x,y,z,a,b,c` 及单位、旋转约定。  
6. 不移动臂，按 `Space`/`S` 存图，把位姿填入对应 CSV 行。  
7. 重复“移动→停稳→记位姿→存图→填 CSV”。建议 30–40 组。  
8. 姿态要分散：多距离、多视野、多轴旋转。  
9. 结束后删不合格图及对应 CSV 行，保留 ≥25 组有效数据。

建议先采 5 组核对流程。计算时留 3–5 组做独立验证（用 `--validation-ids`，不要从 CSV 删掉）。

---

## 3. 计算手眼标定结果

当前棋盘：`11 x 7` 内角点（纸面 `12 x 8` 方格），单格 `20 mm`。

在**项目根目录**运行：

```powershell
& 'F:\anaconda3\envs\TJRobot311\python.exe' .\hand_eye\run_hand_eye_calibration.py .\data\session_20260729_151709 --square-size-mm 20 --euler-order xyz --angle-unit degrees --method park
```

假定位姿为“法兰相对基座”，`xyz` 为 mm，`ABC` 为固定轴外旋 `xyz`、单位度。可用 `--method tsai|park|horaud|andreff|daniilidis`。结果写入会话目录 `hand_eye_result.json`（`T_flange_camera`）。

程序会打印固定棋盘残差。残差很大时先核对 `ABC` 定义；若为本体轴内旋，改用 `--euler-order XYZ`。

独立验证示例（`1,6,13,18,24` 不参与求解）：

```powershell
& 'F:\anaconda3\envs\TJRobot311\python.exe' .\hand_eye\run_hand_eye_calibration.py .\data\session_20260729_151709 --square-size-mm 20 --euler-order xyz --angle-unit degrees --validation-ids 1,6,13,18,24 --method park
```

排除异常样本：

```powershell
& 'F:\anaconda3\envs\TJRobot311\python.exe' .\hand_eye\run_hand_eye_calibration.py .\data\session_20260729_151709 --square-size-mm 20 --euler-order xyz --angle-unit degrees --validation-ids 1,6,13,18,24 --exclude-ids 11,12,27 --method park
```

只有验证误差确实下降时才保留该筛选；不要只按训练误差删数据。
