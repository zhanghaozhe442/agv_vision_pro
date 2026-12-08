# IMU 到 ROS 数据转换

保存驱动使用的无设备访问转换函数，便于离线验证坐标和单位。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_imu_conversion.hpp](rcs_imu_conversion.hpp) | convert() 将 IG1 数据转换为 sensor_msgs/Imu，校验四元数和向量，应用安装旋转、角速度与加速度换算。 |
| [rcs_imu_algorithm.hpp](rcs_imu_algorithm.hpp) | IMU 二维里程计解算、零速和标定接口。 |

未启用的传感器输出在对应协方差首项标记 `-1`；已提供但协方差未知时使用零值。
安装旋转、四元数取逆及加速度符号须与当前驱动和配置保持一致，测试位于 [test](../../test/README.md)。

[返回上级目录](../README.md)
