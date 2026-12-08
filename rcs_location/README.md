# 串口全场定位

`rcs_location_node` 通过独立串口接收定位模块提供的场地 X、Y 和航向。X、Y 直接表示车体在场地坐标系中的位置。航向以场地 +X 为零，绕 +Z 逆时针为正。

```bash
ros2 launch rcs_location rcs_location.launch.py
ros2 topic echo /rcs_location/pose2d
```

默认设备为 `/dev/ttyTHS0`，串口参数为 115200、8N1、无流控。通过 `config:=/路径/rcs_location.yaml` 可指定自定义参数文件。

## 0x99 帧

```text
39 99 Xlo Xhi Ylo Yhi yawLo yawHi XOR FF
```

X、Y、yaw 均为有符号小端 `int16`。X、Y 的单位为毫米，yaw 以 0.01° 为单位，范围为 −180.00° 至 +180.00°。校验为功能码 `0x99` 至最后一个载荷字节的按位异或。

示例 `39 99 E2 04 0C FE 28 23 86 FF` 表示 X 为 1.25 m、Y 为 −0.5 m、yaw 为逆时针 90°。

## ROS 输出

| 话题 | 类型与单位 |
| --- | --- |
| `/rcs_location/pose` | `geometry_msgs/PoseStamped`，默认场地坐标系 `map`，位置为米，航向为四元数 |
| `/rcs_location/pose2d` | `geometry_msgs/Pose2D`，X、Y 为米，`theta` 为弧度 |

- [配置](config/README.md)
- [启动](launch/README.md)
- [串口及解码实现](src/README.md)
- [离线验证](test/README.md)

[返回上级目录](../README.md)
