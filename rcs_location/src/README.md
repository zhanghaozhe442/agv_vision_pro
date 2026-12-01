# 定位算法与 ROS 节点实现

将可离线调用的 IMU 算法和 ROS 参数、输入输出适配分开。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_location_algorithm_imu.cpp](rcs_location_algorithm_imu.cpp) | 静止标定、初始参考、重力及安装位置补偿、速度位置积分、动态死区、零速约束和时间间断处理。 |
| [rcs_location_algorithm_node.cpp](rcs_location_algorithm_node.cpp) | 读取配置和 Imu 消息，发布 Odometry、自定义单位状态、ready，提供 reset 服务与可选 TF。 |

## 节点接口

默认输入 `/rcs_imu/data`，输出 `/rcs_location/algorithm/imu/odom` 和 `/rcs_location/algorithm/imu/state`，话题可配置。
私有 `~/ready` 在默认命名下为 `/rcs_location_algorithm/ready`；`~/reset` 为 `/rcs_location_algorithm/reset`，用于重置并重新初始化。
初始化和复位后的静止采样要求由配置控制，输入超时、无效样本和时间间断分别处理。

[返回上级目录](../README.md)
