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

两条命令是不同使用场景。完整主流程也可通过 `enable_imu:=true` 包含 IMU，不要同时重复启动相同设备节点。
主流程默认主相机直接扫码，`use_qr_camera:=true` 才启动独立扫码节点。
`source_dir` 用于源码调试路径；普通安装通过包内已安装入口运行。

[返回上级目录](../README.md)
