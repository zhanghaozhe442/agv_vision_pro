# LPMS IMU 驱动与解算

通过 LPMS SDK 读取 IMU，统一安装坐标与单位后发布标准 ROS 2 Imu 消息。解算节点完成静止初始化、重力补偿和二维运动积分，发布里程计和状态。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 构建 LPMS SDK、驱动和解算节点，并注册转换和解算测试。 |
| [package.xml](package.xml) | 声明 rclcpp、消息、tf2、libudev 等依赖和原有许可证。 |

## 子目录

- [config/](config/README.md)：IMU 驱动和解算参数。
- [include/](include/README.md)：IMU 驱动头文件根目录。
- [launch/](launch/README.md)：IMU 驱动和解算启动文件。
- [msg/](msg/README.md)：IMU 解算状态消息。
- [src/](src/README.md)：IMU ROS 节点实现。
- [test/](test/README.md)：IMU 转换和解算回归。
- [third_party/](third_party/README.md)：IMU 第三方依赖。

## 数据流与入口

```text
IMU 串口 → rcs_imu_node → /rcs_imu/data → rcs_imu_algorithm_node
                                         ├─ /rcs_location/algorithm/imu/odom
                                         └─ /rcs_location/algorithm/imu/state
```

`ros2 launch rcs_imu rcs_imu.launch.py` 一起启动驱动和解算，可用 `enable_algorithm:=false` 仅启动驱动。`ros2 launch rcs_imu rcs_imu_algorithm.launch.py` 单独启动解算。
既有解算节点名、话题和归零服务路径继续用于 AGV 的 `0x66` 转发。状态话题的消息类型迁至 `rcs_imu/msg/ImuState`。
除标准 IMU 数据外，节点发布连接状态，并可输出欧拉角、角速度调试话题。
驱动不占用 STM32 控制串口；0x66 转发由视觉包的 `imu_serial.py` 完成。

[返回上级目录](../README.md)
