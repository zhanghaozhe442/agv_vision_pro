# IMU 驱动头文件根目录

为驱动和转换回归提供 include 搜索根，具体实现放在 rcs_imu 命名子目录下。

## 子目录

- [rcs_imu/](rcs_imu/README.md)：IMU 到 ROS 数据转换。

编译目标通过 `target_include_directories(... include)` 引入这里，源码使用 `#include "rcs_imu/rcs_imu_conversion.hpp"`。
LPMS SDK 的头文件归 [third_party/lpms/include](../third_party/lpms/include/README.md)，与 ROS 转换层分开维护。

[返回上级目录](../README.md)
