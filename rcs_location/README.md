# IMU 位置解算包

订阅标准 Imu，完成静止初始化、重力补偿和二维运动积分，发布标准 Odometry 与便于查看的自定义状态消息。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 生成 RcsLocationState，编译解算库及 ROS 节点，按 BUILD_TESTING 编译算法测试。 |
| [package.xml](package.xml) | 声明 IMU、里程计、消息生成、tf2 及启动依赖。 |

## 子目录

- [config/](config/README.md)：定位解算配置。
- [include/](include/README.md)：定位算法头文件根目录。
- [launch/](launch/README.md)：定位启动组合。
- [msg/](msg/README.md)：定位查看消息。
- [src/](src/README.md)：定位算法与 ROS 节点实现。
- [test/](test/README.md)：定位算法离线回归。

## 数据关系

```text
/rcs_imu/data → rcs_location_algorithm_node
                     ├── /rcs_location/algorithm/imu/odom
                     ├── /rcs_location/algorithm/imu/state
                     └── 可选 odom → base_link TF
```

`ros2 launch rcs_location rcs_location.launch.py` 可同时包含 IMU 驱动；`rcs_location_algorithm.launch.py` 只启动解算。
这是纯 IMU 推算模块，未在本包实现轮速、视觉或外部定位融合。
标准里程计和 TF 始终使用 SI 单位；查看消息的长度和角度单位由配置指定。

[返回上级目录](../README.md)
