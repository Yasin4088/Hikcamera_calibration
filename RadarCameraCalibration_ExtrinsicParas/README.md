# 雷达相机外参标定（纯 C++）

该目录提供一个独立的 C++ 外参标定工具，不依赖 ROS2，流程为：

1. 通过海康 MVS SDK 连接相机并读取配置参数（曝光、增益、帧率等）
2. 手动选取 5 个点的图像坐标
3. 调用 `solvePnP(EPNP + ITERATIVE)` 计算外参
4. 写入 `config/out_matrix.yaml`

## 配置文件

- `config/camera_params.yaml`
  - 相机内参 `camera_matrix`、畸变 `dist_coeffs`
  - 海康运行参数 `hik_camera`（曝光、增益、触发、设备索引等）
- `config/world_points.yaml`
  - 按采点顺序填写恰好 5 个世界坐标点；少于或多于 5 个点时，两个程序都会报错。
- `config/out_matrix.yaml`
  - 输出外参（`world_rvec` / `world_tvec`）及重投影误差（`mean_error` / `rms_error` / `max_error`，单位 px）

## 编译

```bash
cd /home/robot/Hikcamera_calibration/RadarCameraCalibration_ExtrinsicParas
mkdir -p build
cd build
cmake ..
make -j
```

如果 MVS SDK 不在默认路径（如 `/opt/MVS`），可先设置：

```bash
export HIK_MVS_ROOT=/path/to/MVS
```

## 运行

先做配置检查：

```bash
cd /home/robot/Hikcamera_calibration/RadarCameraCalibration_ExtrinsicParas
./build/extrinsic_calibrator --check-only
```

启动标定：

```bash
cd /home/robot/Hikcamera_calibration/RadarCameraCalibration_ExtrinsicParas
./build/extrinsic_calibrator
```
按 `Enter` 开始，依照 `world_points.yaml` 的顺序采满 5 个点后自动求解外参。

重投影误差可视化验收：

```bash
cd /home/robot/Hikcamera_calibration/RadarCameraCalibration_ExtrinsicParas
./build/reprojection_error_viewer
```

按 `Enter` 开始，依照标定时使用的同一份配置，按顺序采集 5 个点进行对比。

## 交互说明

1. 按 `Enter` 进入标定模式
2. 按顺序点击当前目标点
3. 使用 `W/A/S/D` 对当前点像素级微调
4. 按 `n` 确认该点
5. 所有点确认后自动求解并写入 `config/out_matrix.yaml`

快捷键：

- `q` / `Esc`：退出
- `r`：重置当前选点

## 重投影误差可视化说明

`reprojection_error_viewer` 会实时显示：

- 绿色点：由 `world_points + out_matrix` 计算得到的重投影点
- 红色点：你在画面上手动点击的实际点
- 青色连线：每个点的偏差方向与大小
- 文本统计：`mean / rms / max` 像素误差

操作键位：

- `Enter`：开始按顺序选点
- 鼠标左键 + `W/A/S/D` + `n`：精调并确认当前点
- `r` 或 `c`：清空当前验收结果，重新测
- `q` / `Esc`：退出

## 采点顺序

必须严格按照 `config/world_points.yaml` 中 5 个点的顺序点击。
