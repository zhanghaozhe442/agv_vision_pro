# LPMS SDK 头文件

定义 SDK 连接接口、数据结构、设备寄存器及基础工具，供 SDK 实现和 ROS 驱动编译使用。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [LpmsIG1I.h](LpmsIG1I.h) | IG1I 设备抽象接口、连接状态、命令方法和工厂函数。 |
| [LpmsIG1.h](LpmsIG1.h) | IG1 具体设备类、数据包、命令队列及协议处理声明。 |
| [LpmsIG1Registers.h](LpmsIG1Registers.h) | 设备命令、寄存器、数据输出标志和协议常量。 |
| [SensorDataI.h](SensorDataI.h) | 接口层采样、设备信息、设置和 GPS 数据结构。 |
| [SensorData.h](SensorData.h) | SDK 具体采样、设备信息、设置和 GPS 数据实现结构。 |
| [SerialPort.h](SerialPort.h) | 串口连接、读写和设备查询接口。 |
| [MicroMeasure.h](MicroMeasure.h) | SDK 微秒计时工具声明。 |
| [LpMatrix.h](LpMatrix.h) | 矩阵、向量类型及基础数学运算声明。 |
| [LpUtil.h](LpUtil.h) | SDK 通用辅助函数和异常类型。 |
| [LpLog.h](LpLog.h) | SDK 日志输出与详细程度设置。 |

外层转换器主要依赖 `SensorDataI.h` 和输出标志定义，设备节点通过 `LpmsIG1I.h` 创建与使用传感器。
这里的接口属于所保留 SDK 版本，修改时需同时检查其 [src](../src/README.md) 实现。

[返回上级目录](../README.md)
