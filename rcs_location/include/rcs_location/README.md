# IMU 解算接口

定义不依赖 ROS 节点收发逻辑的算法接口，供节点与测试复用。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_location_algorithm_imu.hpp](rcs_location_algorithm_imu.hpp) | 定义 ImuOptions、ImuResult、ImuEstimate 与 ImuAlgorithm，提供 update、reset、ready、estimate 等接口。 |

`ImuOptions` 集中描述标定、重力、噪声、死区、零速和安装位置参数。
`ImuAlgorithm::update()` 接收时间、姿态、加速度和角速度，返回标定、初始化、更新、间断或无效输入状态。
算法仍使用 tf2 数学类型，ROS 消息订阅和发布在 [src](../../src/README.md) 的节点层实现。

[返回上级目录](../README.md)
