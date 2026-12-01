# LPMS IMU 驱动包

通过 LPMS SDK 读取 IMU，统一安装坐标与单位后发布标准 ROS 2 Imu 消息。构建类型为 ament_cmake。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 编译 SDK 静态库与 rcs_imu_node；BUILD_TESTING 时编译转换测试。 |
| [package.xml](package.xml) | 声明 rclcpp、消息、tf2、libudev 等依赖和原有许可证。 |

## 子目录

- [config/](config/README.md)：IMU 驱动参数。
- [include/](include/README.md)：IMU 驱动头文件根目录。
- [launch/](launch/README.md)：IMU 驱动启动文件。
- [src/](src/README.md)：IMU ROS 节点实现。
- [test/](test/README.md)：IMU 转换回归。
- [third_party/](third_party/README.md)：IMU 第三方依赖。

## 数据流与入口

```text
IMU 串口 → third_party/lpms → rcs_imu_node → /rcs_imu/data
```

独立启动使用 `ros2 launch rcs_imu rcs_imu.launch.py`，默认配置在 [config](config/README.md)。
除标准 IMU 数据外，节点发布连接状态，并可输出欧拉角、角速度调试话题。
驱动不占用 STM32 控制串口；0x66 转发由视觉包的 `imu_serial.py` 完成。

[返回上级目录](../README.md)
