# AGV 启动入口

组装 ROS 节点、设备参数和可选 IMU。当前仅保留完整主流程与独立 IMU 两个入口。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [vision_manual.launch.py](vision_manual.launch.py) | 启动串口桥、主相机和主任务状态机，可选副相机扫码与 IMU；支持节点 Python 和模型路径配置。 |
| [imu_serial.launch.py](imu_serial.launch.py) | 默认启动 IMU 驱动及解算，只有显式开启 imu_forward_enabled 才加上 STM32 串口桥。 |

## 示例

在已加载工作空间环境的终端运行：

```bash
ros2 launch agv_vision vision_manual.launch.py serial_port:=/dev/ttyACM0 main_camera_index:=2
ros2 launch agv_vision imu_serial.launch.py imu_port:=/dev/ttyUSB1
```

在 NX 的源码 `launch` 目录可直接运行 `ros2 launch ./vision_manual.launch.py`，主入口会自动找到 `py38`。

两条命令是不同使用场景。完整主流程也可通过 `enable_imu:=true` 包含 IMU，不要同时重复启动相同设备节点。
主流程默认主相机直接扫码，`use_qr_camera:=true` 才启动独立扫码节点。
主流程和单工位默认读取 `camera.main_camera_res`（1920×1080）和对应宽度的 `camera.intrinsics`。修改配置后重新启动即可生效。转盘和码垛 ROI 按 `camera.roi_reference_res` 定义像素坐标。临时可用 `main_camera_res` 启动参数或单工位 `--res` 指定宽度。 [agv_runtime.yaml](../config/agv_runtime.yaml)
浏览器预览随主流程启动，地址为 `http://设备IP:8080`。作业页显示当前 `0x35` 的滤波坐标，未通过检测确认时不绘制目标十字。
`source_dir` 用于源码调试路径；普通安装通过包内已安装入口运行。

## 扫码相机障碍地图

```bash
ros2 launch rcs_location rcs_location.launch.py
# 另一个终端，按设备调整扫码相机索引和启停区
ros2 launch agv_vision vision_manual.launch.py enable_obstacle_mapping:=true \
  qr_camera_index:=2 obstacle_start_area:=1
ros2 topic echo /obstacle/grid --once --qos-durability transient_local
```

障碍地图启用后，扫码结束时副相机继续采集。圆柱检测默认 8 Hz，使用最新一帧图像和时间最接近的全场定位。距离利用去畸变后的检测框左右边界和圆柱直径 50 mm 估算。

| 话题 | 数据 |
| --- | --- |
| `/obstacle/relative` | `PointCloud`，车体中心为原点，X 向前，Y 向左。附带 `distance_m` 与 `confidence`。 |
| `/obstacle/field` | `PointCloud`，场地图左下为原点，X 向右，Y 向上，单位为米。 |
| `/obstacle/grid` | `OccupancyGrid`，5×5，从底行往上按行展开。米黄色格和连续确认的圆柱占用格为 100，其余为 -1（未知）。已确认格保留到节点重启。 |

文件内的场地尺寸、定位原点、定位 XY 轴角度和相机安装位置均可设置。默认使用 HF868-2 标定及 2.4 m 场地估算值。启停区 1 航向零度朝下，启停区 2 朝上。使用实车时填入两组定位零点和相机相对车体中心的安装偏移及角度。可用 `obstacle_config:=/路径/obstacle_mapping.yaml` 指定现场配置，NX 的圆柱 TensorRT 引擎可用 `obstacle_model_path:=/路径/black_cylinder_yolo26n.engine` 指定。 [障碍地图配置](../config/obstacle_mapping.yaml)

[返回上级目录](../README.md)
