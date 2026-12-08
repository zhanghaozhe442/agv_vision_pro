# 全场定位串口节点

| 文件 | 功能 |
| --- | --- |
| [field_pose_decoder.cpp](field_pose_decoder.cpp) | 识别功能码 `0x99`、校验、拼接分片帧、从无效数据后重新同步。 |
| [rcs_location_node.cpp](rcs_location_node.cpp) | 以只读方式打开独立 UART、断线重试，发布场地位姿。 |

[返回上级目录](../README.md)
