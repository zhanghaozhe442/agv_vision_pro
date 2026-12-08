# IMU 驱动参数

保存 rcs_imu 节点的 ROS 参数，默认配置采用原 AGV 运行值。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_imu.yaml](rcs_imu.yaml) | 串口、波特率、读取频率、重连、姿态方向、安装旋转及调试单位。 |
| [rcs_imu_algorithm.yaml](rcs_imu_algorithm.yaml) | 解算的输入、坐标系、初始标定、重力补偿、动态死区、零速和噪声参数。 |

## 参数约定

驱动配置的节点键为 `rcs_imu`。解算配置沿用 `rcs_location_algorithm`，现有自定义参数文件可直接传给启动入口。
`port` 默认 `/dev/ttyS1`，`baudrate` 默认 115200；AGV 上层入口会按 `imu_port` 覆盖端口。
`rate` 控制定时读取队列的频率，不直接设置传感器输出频率。
`mount_rpy` 使用弧度；`debug_degrees` 仅影响调试输出，标准 Imu 始终使用 SI 单位。

[返回上级目录](../README.md)
