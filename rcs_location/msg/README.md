# 定位查看消息

定义带显式单位字段的二维状态消息，便于终端查看当前积分结果。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [RcsLocationState.msg](RcsLocationState.msg) | 包含 length_unit、angle_unit，以及 x、y、yaw、vx、vy、wz。 |

`length_unit` 决定位置及线速度的长度单位，`angle_unit` 决定航向及角速度的角度单位；速度时间基准为秒。
消息本身不带 Header。需要时间戳、协方差及标准坐标约定时使用同时发布的 `nav_msgs/Odometry`。
字段单位转换由节点输出层负责，不改变内部解算或标准里程计的 SI 单位。

[返回上级目录](../README.md)
