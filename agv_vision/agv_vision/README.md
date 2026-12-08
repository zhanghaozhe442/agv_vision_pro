# 视觉 Python 模块

此目录是 import agv_vision 对应的代码包。ROS 节点负责设备与消息，检测模块负责图像处理，tasks/ 提供可复用的区域作业步骤。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [__init__.py](__init__.py) | Python 包标识。 |
| [camera_node.py](camera_node.py) | 采集并发布主相机及可选扫码相机图像。 |
| [camera_discovery.py](camera_discovery.py) | 发现可采集视频设备，按设备身份分配和恢复相机角色。 |
| [image_bridge.py](image_bridge.py) | 在 sensor_msgs/Image 与 NumPy 的 8 位图像之间转换，处理 encoding 和行步长。 |
| [qr_scan_node.py](qr_scan_node.py) | 订阅独立扫码相机，按触发消息发布 QRResult；默认主相机扫码不启动此节点。 |
| [qr_detector.py](qr_detector.py) | 二维码检测、抗反光处理、曝光控制和多帧结果确认；按环境使用 WeChat 或回退路径。 |
| [task_manager_node_manual.py](task_manager_node_manual.py) | 完整两轮任务、导航到位确认、扫码、区域作业调度及预览状态。 |
| [task_code.py](task_code.py) | 严格解析四组任务码，区分颜色顺序、地面环位和车槽。 |
| [serial_bridge_node.py](serial_bridge_node.py) | ROS 指令到 STM32 串口的桥接，发布连接状态、启动及完成反馈。 |
| [serial_protocol.py](serial_protocol.py) | 公共串口连接、收发解析和帧编码，包含 0x31/0x33 视觉帧。 |
| [mcu_heartbeat.py](mcu_heartbeat.py) | 解析 0x25 周期状态，监测 MCU 在线状态，提供可选任务心跳门槛。 |
| [screen_start.py](screen_start.py) | 处理 0x45 本轮启动开关及手动启动请求，不代替导航到位确认。 |
| [imu_launch.py](imu_launch.py) | 视觉入口与独立 IMU 入口共用的参数、端口检查和节点组装。 |
| [imu_serial.py](imu_serial.py) | 从 Odometry 提取毫米位置及 0.01 度航向，经公共串口转发 0x66。 |
| [yolo_detector.py](yolo_detector.py) | 物料颜色类别检测、检测框过滤及坐标接口，支持 ONNX 或 TensorRT 模型。 |
| [tensorrt_backend.py](tensorrt_backend.py) | 仅在使用 .engine 时加载的 TensorRT 8.x 固定形状执行后端。 |
| [material_detector.py](material_detector.py) | 包含颜色表及旧 HSV 检测实现；当前主流程只引用 COLOR_NAMES。 |
| [coord_converter.py](coord_converter.py) | 利用内参、畸变和已知物体尺寸，将像素偏移换算为毫米坐标。 |
| [detection_filter.py](detection_filter.py) | 坐标 EMA 滤波及处理角度环绕的角度滤波。 |
| [ring_detector.py](ring_detector.py) | 同心圆检测、圆心偏移、几何过滤、颜色和稳定性结果。 |
| [ring_slot_tracker.py](ring_slot_tracker.py) | 环位几何关联及运动补偿基类；预测位置仅用于关联，不作为实测坐标发送。 |
| [numbered_ring_tracker.py](numbered_ring_tracker.py) | 结合数字绝对身份与位置连续性维持 1/2/3 号环。 |
| [ring_digit_reader.py](ring_digit_reader.py) | 统一数字读取接口，按模型清单分派轻量 CNN 或通用 OCR；CNN 模式也需要此文件。 |
| [light_ring_digit_reader.py](light_ring_digit_reader.py) | 加载数字 ONNX 分类器，校验模型哈希，处理整环和笔画双视图输入。 |
| [async_ring_identifier.py](async_ring_identifier.py) | 后台执行环号识别，保留最新待处理任务，避免阻塞圆心定位。 |
| [ring_identity_cache.py](ring_identity_cache.py) | 管理数字确认、改号证据、身份有效期和可见环结果，不为缺失环生成坐标。 |
| [ring_process_task.py](ring_process_task.py) | 当前粗加工模块：数字身份缓存放置、2 号环物块对中、按任务颜色抓回。 |
| [ring_shift_controller.py](ring_shift_controller.py) | 根据现场位移配置及请求终态管理环间粗移，并控制何时允许视觉坐标。 |
| [ring_shift_protocol.py](ring_shift_protocol.py) | 0x23 粗移请求、0x24 状态编码解析、请求号关联及串口桥适配。 |
| [ring_view_search.py](ring_view_search.py) | 兼容导入层，将旧 RingViewSearch 名称映射到 RingShiftController。 |
| [runtime_config.py](runtime_config.py) | 定位并合并统一 YAML 配置，向 launch 和任务模块提供参数段。 |
| [paths.py](paths.py) | 定位源码或安装目录中的模型、配置根路径及截图输出目录。 |
| [web_preview.py](web_preview.py) | 订阅 ROS 图像并提供 HTTP/MJPEG 预览、状态和手动启动按钮。 |
| [web_preview.html](web_preview.html) | ROS 浏览器预览页面，由 web_preview.py 读取。 |

## 子目录

- [tasks/](tasks/README.md)：区域作业模块。

## 主流程调用关系

```text
camera_node → /camera/image_raw → task_manager_node_manual
                                      ├── qr_detector / task_code
                                      ├── tasks.turntable_grab
                                      ├── ring_process_task → tasks.ring_place_grab
                                      ├── tasks.ring_place
                                      └── tasks.stack_place
                                                ↓
                                    /serial_bridge/cmd
                                                ↓
                                    serial_bridge_node ↔ STM32
```

需要独立扫码相机时才启用 `qr_scan_node`；浏览器预览、IMU 和 TensorRT 按配置使用。
`web_preview.py` 使用 ROS 图像，[tasks/web_view.py](tasks/web_view.py) 服务独立任务脚本，两者的数据来源与控制用途不同。

## 绝对导航 `MOVE_ABS`

扫码区（1）、原料区（2）和粗加工区（3）使用 [启停区 1 实测路线](../stm32_debug/onsite_route1.json)。第二轮原料区和粗加工区分别取 `material_2` 和 `process_2`。任务节点向 `/serial_bridge/cmd` 发布 `MOVE_ABS x_mm y_mm yaw_cdeg`，串口桥使用下面的 10 字节帧布局。

```text
39 21 Xlo Xhi Ylo Yhi yawLo yawHi XOR FF
```

X、Y 是最接近的整数毫米，yaw 是 0.01° 单位的航向，绕 +Z 逆时针为正。三个字段均为有符号小端 `int16`，XOR 覆盖功能码及整个载荷。起点（0）和暂存区（4）继续使用区域号加五个零字节的载荷。部署前，STM32 接收端需识别这两种 `0x21` 载荷并按站序处理坐标目标。

[返回上级目录](../README.md)
