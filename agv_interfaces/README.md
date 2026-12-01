# AGV 自定义消息包

使用 ament_cmake 和 rosidl 生成视觉节点使用的 ROS 2 消息。当前仅提供二维码识别结果，不包含视觉检测算法。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 声明 QRResult.msg、std_msgs 依赖和消息代码生成。 |
| [package.xml](package.xml) | 声明消息包依赖、构建类型及 rosidl 接口包分组。 |

## 子目录

- [msg/](msg/README.md)：二维码消息定义。

## 使用关系

`agv_vision.qr_scan_node` 发布 `agv_interfaces/msg/QRResult`，主任务节点在启用独立扫码节点时订阅该消息。
构建时先生成接口，再构建依赖它的视觉包；可在工作空间根目录执行 `colcon build --packages-up-to agv_vision`。

[返回上级目录](../README.md)
