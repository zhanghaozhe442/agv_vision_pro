# AGV 视觉与任务 ROS 包

这是 ament_python 包根目录，负责安装节点入口、Python 模块、启动文件、统一参数和推理模型。内层同名 agv_vision/ 是 Python 导入包，两层目录职责不同。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [package.xml](package.xml) | 声明 ROS 2、Python 运行依赖及 IMU 驱动和定位包依赖。 |
| [setup.py](setup.py) | 安装 Python 包、模型和 launch，注册六个 ROS 可执行入口。 |
| [setup.cfg](setup.cfg) | 将 ROS 可执行脚本安装到 lib/agv_vision。 |

## 子目录

- [agv_vision/](agv_vision/README.md)：视觉 Python 模块。
- [config/](config/README.md)：统一视觉运行配置。
- [launch/](launch/README.md)：AGV 启动入口。
- [models/](models/README.md)：视觉推理模型。
- [resource/](resource/README.md)：ament 包索引标识。
- [test/](test/README.md)：视觉离线回归测试。

## 当前入口

| 入口 | 功能 |
| --- | --- |
| `camera_node` | 采集主相机及可选扫码相机图像。 |
| `qr_scan_node` | 独立扫码相机的触发式识别。 |
| `serial_bridge_node` | STM32 串口指令、状态与完成反馈桥接。 |
| `task_manager_node_manual` | 当前唯一完整任务状态机。 |
| `ring_process_cached_test` | 独立粗加工入口，名称沿用原接口。 |
| `web_preview` | ROS 图像浏览器预览和本轮手动启动。 |

加载构建环境后，主流程使用 `ros2 launch agv_vision vision_manual.launch.py`。
备用状态机已移除；固定任务码由当前主状态机的配置及扫码开关控制。
完整构建和设备参数示例见[项目说明](../README.md)。

[返回上级目录](../README.md)
