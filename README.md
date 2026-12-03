# AGV ROS 2 源码

本目录对应工作空间的 **`src/` 内容**，可整体作为 `src`，也可将以下四个包放入已有工作空间的 `src/`。不要再将它们嵌入 `agv_vision` 包内部。

```text
src/
├── agv_interfaces/             # ament_cmake：自定义消息
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── msg/
├── agv_vision/                 # ament_python：相机、扫码、串口及任务状态机
│   ├── package.xml
│   ├── setup.py
│   ├── setup.cfg
│   ├── resource/agv_vision
│   ├── agv_vision/
│   │   ├── *_node*.py
│   │   ├── tasks/             # 正式作业模块，不再从 test/ 加载
│   │   └── web_preview.html
│   ├── launch/
│   ├── config/agv_runtime.yaml
│   ├── models/                # YOLO、数字 CNN、OCR、WeChat 扫码模型
│   └── test/                  # 离线回归测试
├── rcs_imu/                    # ament_cmake：LPMS IMU 驱动
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── src/
│   ├── include/rcs_imu/
│   ├── config/
│   ├── launch/
│   ├── test/
│   └── third_party/lpms/      # 必需 SDK 源码及许可证
└── rcs_location/               # ament_cmake：IMU 位置解算
    ├── CMakeLists.txt
    ├── package.xml
    ├── src/
    ├── include/rcs_location/
    ├── msg/
    ├── config/
    ├── launch/
    └── test/
```

## 构建

以下命令在工作空间根目录执行，已在 ROS 2 Humble 环境验证：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to agv_vision
source install/setup.bash
```

ROS 依赖由各包的 `package.xml` 声明。数字 CNN 还需要所选节点 Python 环境中的 `onnxruntime`；通用 OCR 后端额外需要 `rapidocr`。ONNX YOLO 沿用原项目的 **OpenCV ≥ 5.0** 要求，系统 `python3-opencv` 可能不满足，需要检查实际节点解释器。NX 使用 `.engine` 时需安装匹配的 TensorRT，并使用 OpenCV ≥ 4.5。WeChatQRCode 优先使用 OpenCV contrib 模块，没有 contrib 时沿用 DNN 定位回退。

原有 conda `project` 环境仍会被手动入口优先选用，也可指定 `python_executable`。没有该环境时使用启动 launch 的 Python，并执行相同的依赖检查。

## 启动

主入口默认等待屏幕启动及导航到位，串口和相机参数按设备调整：

```bash
ros2 launch agv_vision vision_manual.launch.py \
  serial_port:=/dev/ttyACM0 main_camera_index:=2

# 可选：指定装有视觉依赖的 Python 或 NX TensorRT 模型
ros2 launch agv_vision vision_manual.launch.py \
  python_executable:=/实际环境/bin/python3 \
  tested_model_path:=/实际模型/best.engine
```

浏览器预览使用同一 ROS 图像源，可在另一个已加载工作空间的终端启动：

```bash
ros2 run agv_vision web_preview --port 8080
```

若视觉依赖在其他 Python 环境，可使用该解释器运行 `python3 -m agv_vision.web_preview --port 8080`。浏览器地址为 `http://设备IP:8080`，预览提供本轮手动启动按钮。备用导航到位确认：

```bash
ros2 topic pub --once /task/manual_arrive std_msgs/msg/Bool '{data: true}'
```

STM32 调参面板提供独立入口 `ros2 run agv_vision stm32_debug`，默认使用 BLE。安装面板依赖和通过 SSH 调试车载 NX 的步骤见 [STM32 调参面板与 NX 远程调试](agv_vision/stm32_debug/README.md)。

独立 IMU 入口默认只读取及解算，不向 STM32 转发：

```bash
ros2 launch agv_vision imu_serial.launch.py imu_port:=/dev/ttyUSB1
# 完整视觉入口也可追加 enable_imu:=true imu_port:=/dev/ttyUSB1
```

## 文件迁移与配置

| 原位置 | 当前唯一位置 |
| --- | --- |
| `test/merge_turntable_loop_seq.py` | `agv_vision/agv_vision/tasks/turntable_grab.py` |
| `test/test_ring_place_grab.py` | `agv_vision/agv_vision/tasks/ring_place_grab.py` |
| `test/test_ring_place.py` | `agv_vision/agv_vision/tasks/ring_place.py` |
| `test/test_stack_place.py` | `agv_vision/agv_vision/tasks/stack_place.py` |
| `test/material_serial.py` 的被调用相机函数 | `agv_vision/agv_vision/tasks/camera_utils.py` |
| `best.onnx` 与各处运行模型 | `agv_vision/models/` |
| `config/agv_runtime.yaml` | `agv_vision/config/agv_runtime.yaml` |
| 两处 `rcs_imu.yaml` | `rcs_imu/config/rcs_imu.yaml`，采用 AGV 原运行配置 |
| 两处 `rcs_location_algorithm.yaml` | `rcs_location/config/rcs_location_algorithm.yaml`，采用 AGV 原运行配置 |

模型及配置通过包路径定位，支持源码启动和普通安装。`AGV_YOLO_MODEL` 仍可覆盖默认 YOLO 路径；截图保存在当前运行目录，也可用 `AGV_SNAPSHOT_DIR` 指定已有目录。普通构建后修改源码配置需重新构建；需要开发期链接时使用 `colcon build --symlink-install`。

未迁移训练数据、采集图片、标注、训练权重 `.pt`、模型备份、导出压缩包、旧部署补丁、缓存、`.imu_runtime` 构建结果、未使用节点、旧参数文件和依赖已删除脚本的测试。消息包仅保留当前节点使用的 `QRResult.msg`，未迁移无人引用的 `RingDetection.msg`、`VisionStatus.msg`。原始 `/home/zhanghaozhe/agv_vision` 目录保留。

IMU 及解算代码来自 `Curry-hgl/RCS_Robot_Upper`，原记录版本为 `a439468b6607bcf5ec8655d4f6513449b5d58f80`；保留各包许可证声明和 `rcs_imu/third_party/lpms/LICENSE.txt`。

## 回归验证

在已安装依赖、加载工作空间的环境下，以装有视觉依赖的 Python 执行：

```bash
python3 -m unittest discover -s src/agv_vision/test -v
colcon test --packages-select rcs_imu rcs_location
colcon test-result --verbose
```

测试覆盖串口帧、启动门槛、任务路线、扫码、圆环身份与码垛流程；不连接相机或串口。HTTP 测试需允许监听本地端口，否则会跳过。

## 模块文档导航

各源码目录均有独立 `README.md`，说明该层职责、文件功能及调用关系；可从以下包级说明逐层进入：

- [agv_interfaces：自定义二维码消息](agv_interfaces/README.md)
- [agv_vision：视觉、串口与主任务](agv_vision/README.md)
- [rcs_imu：LPMS IMU 驱动](rcs_imu/README.md)
- [rcs_location：IMU 位置解算](rcs_location/README.md)

Python 具体模块的说明集中在 [agv_vision/agv_vision](agv_vision/agv_vision/README.md)，区域步骤见 [tasks](agv_vision/agv_vision/tasks/README.md)。
