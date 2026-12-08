# IMU ROS 节点实现

把 SDK 采样队列转换为 ROS 消息，管理设备连接、状态、定时读取和命令服务。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_imu_node.cpp](rcs_imu_node.cpp) | 实现 RcsImuNode：连接与重连、丢弃积压旧帧并发布最新采样、转换及调试输出。 |
| [rcs_imu_algorithm.cpp](rcs_imu_algorithm.cpp) | 静止标定、重力及安装位置补偿、速度位置积分、动态死区和零速约束。 |
| [rcs_imu_algorithm_node.cpp](rcs_imu_algorithm_node.cpp) | 订阅 `/rcs_imu/data`，发布解算里程计及状态，提供 `/rcs_location_algorithm/reset`。 |

## 默认接口

| 接口 | 功能 |
| --- | --- |
| `/rcs_imu/data` | 标准 `sensor_msgs/Imu`。 |
| `/rcs_imu/connected` | 设备连接状态。 |
| `/rcs_imu/rpy_deg` 或 `rpy_rad` | 按配置启用的姿态调试输出。 |
| `/rcs_imu/angular_velocity_deg` 或 `angular_velocity_rad` | 按配置启用的角速度调试输出。 |
| `/rcs_imu/calibrate_gyroscope` | 向设备排队提交陀螺仪校准请求。 |
| `/rcs_imu/reset_heading` | 向设备排队提交航向偏移重置请求。 |

服务成功表示命令已排队，不表示传感器已完成命令。节点命名空间改变时，上述私有接口随节点解析。

[返回上级目录](../README.md)
