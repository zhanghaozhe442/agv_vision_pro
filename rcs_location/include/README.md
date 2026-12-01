# 定位算法头文件根目录

为解算库、ROS 节点和离线测试提供统一 include 路径。

## 子目录

- [rcs_location/](rcs_location/README.md)：IMU 解算接口。

调用方使用 `#include "rcs_location/rcs_location_algorithm_imu.hpp"`。
这里不包含 rosidl 自动生成的消息头文件；消息由 [msg](../msg/README.md) 中的定义在构建目录生成。

[返回上级目录](../README.md)
