# LPMS SDK 编译子目录

实现 LPMS/IG1 设备协议与 Linux 串口访问，供 rcs_imu_node 调用。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 编译 rcs_imu_lpms 静态库，导出 SDK 头文件路径，链接 Threads、rt 和 udev。 |
| [LICENSE.txt](LICENSE.txt) | 随 SDK 保留的许可证文本；安装时同步复制。 |

## 子目录

- [include/](include/README.md)：LPMS SDK 头文件。
- [src/](src/README.md)：LPMS SDK 实现。

## 边界

本目录没有 `package.xml`，不由 colcon 当作独立包发现；由 `rcs_imu/CMakeLists.txt` 的 `add_subdirectory` 构建。
标准 ROS 消息与安装坐标变换位于外层驱动，SDK 只提供设备访问和原始数据接口。

[返回上级目录](../README.md)
