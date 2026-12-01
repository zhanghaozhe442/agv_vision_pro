# LPMS SDK 实现

提供 SDK 的设备通信、平台串口、计时和数学工具实现，编译进 rcs_imu_lpms 静态库。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [LpmsIG1.cpp](LpmsIG1.cpp) | IG1 实际设备逻辑、串口数据包解析、命令与采样队列及连接管理。 |
| [SerialPortLinux.cpp](SerialPortLinux.cpp) | Linux 串口连接、配置、收发及设备访问。 |
| [MicroMeasure.cpp](MicroMeasure.cpp) | 微秒计时工具实现。 |
| [LpMatrix.c](LpMatrix.c) | 矩阵与向量计算实现。 |
| [LpUtil.cpp](LpUtil.cpp) | SDK 基础辅助函数实现。 |

本层不发布 ROS 话题。设备数据通过 SDK 接口交给外层 [rcs_imu_node.cpp](../../../src/rcs_imu_node.cpp) 再转换和发布。

[返回上级目录](../README.md)
