# AGV ROS 2 源码

本目录对应工作空间的 **`src/` 内容**，可整体作为 `src`，也可将各包放入已有工作空间的 `src/`。不要再将它们嵌入 `agv_vision` 包内部。

```text
src/
├── start_stm32_debug.sh        # 一键启动 STM32 Qt 调参上位机（默认 BLE，支持 sim 离线仿真）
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
│   │   ├── hsv_tuner.py       # HSV 实时调参工具（按 s 写回 agv_runtime.yaml）
│   │   ├── tasks/             # 正式模块化作业脚本，可被主状态机调用也可单独调试
│   │   └── web_preview.html
│   ├── launch/
│   ├── config/agv_runtime.yaml
│   ├── models/                # YOLO、数字 CNN、OCR、WeChat 扫码模型
│   ├── stm32_debug/           # STM32 Qt 调参上位机（BLE/USB/离线仿真）
│   ├── deprecated_logic/      # 废弃逻辑归档（由动到静、环间粗移等）
│   └── test/                  # 离线回归测试
├── rcs_imu/                    # ament_cmake：LPMS IMU 驱动及里程计解算
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── src/
│   ├── include/rcs_imu/
│   ├── msg/
│   ├── config/
│   ├── launch/
│   ├── test/
│   └── third_party/lpms/      # 必需 SDK 源码及许可证
├── rcs_location/               # ament_cmake：0x99 串口全场定位
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── src/
│   ├── include/rcs_location/
│   ├── config/
│   ├── launch/
│   └── test/
└── ls01b_ros/                  # ament_cmake：镭神 LS01B 2D 雷达驱动（ls01b_v2）
```

## 近期核心变更（协作者同步）

1. **删除由动到静逻辑**：移除早期转盘帧差“由动到静”等待逻辑，现检测到目标色即逐帧发送坐标；旧实现归档至 [turntable_monitor.py](agv_vision/deprecated_logic/turntable_monitor.py)。
2. **删除环间微调（底盘粗移）逻辑**：粗加工区与暂存区 1/2/3 环切换已改为下位机直接解算云台移动，移除各任务中的 `ring_shift_controller` 调用；旧代码与测试归档至 [deprecated_logic](agv_vision/deprecated_logic/README.md)。
3. **修复内参距离计算误差**：修复了像素到物理坐标换算时随中心距离增大导致误差变大的问题（见 [coord_converter.py](agv_vision/agv_vision/coord_converter.py)）。
4. **站内观测统一使用 0x35**：主流程和各单工位脚本共用物料、圆环和码垛观测，下位机负责对准和动作。Kalman 滤波和消抖配置见 [agv_runtime.yaml](agv_vision/config/agv_runtime.yaml)。
5. **增加 Qt 调参上位机**：集成 STM32 调参/跑点/四状态机/离线仿真面板至 [stm32_debug](agv_vision/stm32_debug/README.md)，默认走 BLE（不占用 NX 视觉串口），并提供根目录一键脚本 [start_stm32_debug.sh](start_stm32_debug.sh)。
6. **独立 IMU 与全场定位**：`rcs_imu` 包含 IMU 读取和解算，支持 `imu_serial.launch.py` 和视觉入口 `enable_imu:=true`。`rcs_location` 从独立串口接收 `0x99` 全场定位帧。
7. **增加 HSV 备用模式与实时调参**：默认仍使用 YOLO；若赛场临时更换物体，可在 [agv_runtime.yaml](agv_vision/config/agv_runtime.yaml) 将 `material_vision.detector_mode` 改为 `"hsv"`，并用 [hsv_tuner.py](agv_vision/agv_vision/hsv_tuner.py) 实时调参保存。

## 原料站 `0x35` 坐标与 STM32 对接

视觉以相机内参主点为原点，把去畸变后的图像偏移换算成毫米。原料站每帧只发当前物块（`type=1`），确认后直发当帧实测值，漏检标记不可见，不滤波、不预测、不发送圆心。ROS 转发和串口打包按 X、Y 顺序写入载荷的第 4–5、6–7 字节（从 0 计）。[视觉坐标换算](agv_vision/agv_vision/coord_converter.py#L234) · [串口字段定义](指令集.md#L31)

| 环节 | 载荷 X | 载荷 Y |
| --- | --- | --- |
| 视觉计算与发送 | 图像 U 方向，向右为正 | 图像 V 方向，向下为正 |
| 当前核对的 STM32 源码 | 图像 V 方向，向下为正 | 图像 U 方向，向右为正 |

两端当前的轴定义不同。比如物块在主点右侧 30 mm、下方 80 mm，视觉发送 `X=30, Y=80`，上述 STM32 源码会按下方 30 mm、右侧 80 mm 使用。该结论来自对 STM32 工程 `USER/eye_link.c` 的解包和 `USER/eye_station.c` 的控制计算的核对，板上实际烧录版本尚未确认。

## 构建

以下命令在工作空间根目录执行，已在 ROS 2 Humble 环境验证：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to agv_vision
source install/setup.bash
```

ROS 依赖由各包的 `package.xml` 声明。数字 CNN 还需要节点 Python 环境中的 `onnxruntime`，通用 OCR 后端额外需要 `rapidocr`。主入口用节点的 OpenCV DNN 实际加载 ONNX，检查模型兼容性。NX 使用 `.engine` 时需安装匹配的 TensorRT，并使用 OpenCV ≥ 4.5。WeChatQRCode 优先使用 OpenCV contrib 模块，没有 contrib 时沿用 DNN 定位回退。

主入口优先使用已激活的 `project` 或 `py38`，也会自动查找已安装的这两个环境。可以用 `python_executable` 显式指定节点解释器。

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

手动任务启动文件默认同时启动浏览器预览，地址为 `http://设备IP:8080`。作业画面以十字标出当前 `0x35` 观测的目标，也可切换查看原始画面。可设置 `enable_web_preview:=false` 关闭网页预览。

串口已连接时，独立任务和主状态机都支持按 `c` 或空格[手动推进当前作业](agv_vision/agv_vision/tasks/README.md#手动推进)。主状态机也可用下面的命令推进一件。完成本站最后一步后，主状态机会按配置进入下一段导航。

```bash
ros2 topic pub --once /task/cmd std_msgs/msg/String "{data: step}"
```

导航阶段可用下面的命令确认到位。

```bash
ros2 topic pub --once /task/manual_arrive std_msgs/msg/Bool '{data: true}'
```

STM32 Qt 调参上位机提供根目录一键脚本（自动初始化 conda/venv 依赖及 `AGV_STM32_ROOT`），也支持 `ros2 run agv_vision stm32_debug`：

```bash
./start_stm32_debug.sh                # 通用调参面板 (BLE，不占用视觉串口)
./start_stm32_debug.sh mission        # 跑点与全流程面板 (BLE)
./start_stm32_debug.sh action         # 四状态机调参面板 (BLE)
./start_stm32_debug.sh sim            # 跑点离线仿真
```

详细接线与通过 SSH 远程调试车载 NX 的步骤见 [STM32 调参面板与 NX 远程调试](agv_vision/stm32_debug/README.md)。

### HSV 实时调参（备用模式）

默认在 [agv_runtime.yaml](agv_vision/config/agv_runtime.yaml) 中使用 `detector_mode: "yolo"`。若临时更换物料需要改用 HSV，先运行实时调参工具（按 `s` 可直接写回配置），再将 `detector_mode` 改为 `"hsv"`：

```bash
ros2 run agv_vision hsv_tuner --camera 2 --color blue
```

### 独立 IMU 接口

独立 IMU 入口默认只读取及解算，不向 STM32 转发：

```bash
ros2 launch agv_vision imu_serial.launch.py imu_port:=/dev/ttyUSB1
# 完整视觉入口也可追加 enable_imu:=true imu_port:=/dev/ttyUSB1
```

全场定位使用 `ros2 launch rcs_location rcs_location.launch.py`，默认接收 `/dev/ttyTHS0` 上的 `0x99` 帧。用 `ros2 topic echo /rcs_location/pose2d` 查看场地 X、Y 和绕 +Z 的航向。

### 独立 LS01B 激光雷达接口

加载 ROS 2 Humble 后，在工作空间根目录编译并启动雷达：

```bash
colcon build --packages-select ls01b_v2
source install/setup.bash
ros2 launch ls01b_v2 ls01b_v2.launch.py
```

启动入口默认使用本机 CP2102 的 `/dev/serial/by-id/` 路径，波特率为 `460800`。更换转接器时可用 `serial_port:=/dev/serial/by-id/实际设备名` 指定路径。驱动默认发布 `/scan`（`sensor_msgs/msg/LaserScan`），坐标系为 `laser_link`，并提供 `/start_control` 和 `/resolution_control` 服务。

在另一个加载了工作空间的终端检查扫描频率，随后打开 RViz2：

```bash
ros2 topic hz /scan
# 确认约 10 Hz 后按 Ctrl+C，再打开 RViz2
rviz2 -d "$(ros2 pkg prefix --share ls01b_v2)/rviz/ls01b.rviz"
```

需要前方 90° 点云时，在另一个加载了工作空间的终端运行：

```bash
ros2 run ls01b_v2 ls01b_front_cloud
# 另开终端查看前向点云
rviz2 -d "$(ros2 pkg prefix --share ls01b_v2)/rviz/ls01b_front.rviz"
```

前向节点从 `/scan` 提取有效回波，以 `laser_link` 的 +X 为中心保留 −45° 到 +45°，并发布 `/points_front`（`sensor_msgs/msg/PointCloud2`）。雷达仍以约 10 Hz 完成 360° 扫描。若安装方向与车头不一致，可在前向节点启动命令后追加 `--ros-args -p front_center_deg:=实际角度`（例如 `90.0`），以雷达坐标系绕 +Z 的正角表示偏转。

## 模块化任务脚本路径（主状态机 / 单独调试通用）

以下作业模块**既可由主状态机 [task_manager_node_manual.py](agv_vision/agv_vision/task_manager_node_manual.py) 自动调用，也可单独运行进行单工位/单阶段实车或离线调试**：

| 模块 | 路径 | 单独调试示例 |
| --- | --- | --- |
| 转盘抓取 | [agv_vision/agv_vision/tasks/turntable_grab.py](agv_vision/agv_vision/tasks/turntable_grab.py) | `python3 -m agv_vision.tasks.turntable_grab 2 --order 412+321+214+312 --batch 1 --manual-step` |
| 粗加工放置与抓回（数字缓存 + YOLO） | [agv_vision/agv_vision/tasks/ring_place_grab.py](agv_vision/agv_vision/tasks/ring_place_grab.py) | `python3 -m agv_vision.tasks.ring_place_grab 2 --order 412+321+214+312 --batch 2 --manual-step` |
| 码垛放置 | [agv_vision/agv_vision/tasks/stack_place.py](agv_vision/agv_vision/tasks/stack_place.py) | `python3 -m agv_vision.tasks.stack_place 2 --order 412+321+214+312 --manual-step` |
| 暂存区单环放置 | [agv_vision/agv_vision/tasks/ring_place.py](agv_vision/agv_vision/tasks/ring_place.py) | `python3 -m agv_vision.tasks.ring_place 2 --order 412+321+214+312 --manual-step` |
| 通用相机工具 | [agv_vision/agv_vision/tasks/camera_utils.py](agv_vision/agv_vision/tasks/camera_utils.py) | 供上述模块复用 |

以上示例使用相机 2，按 `c` 或空格手动推进，不连接串口。四组数字的含义和批次选择见[工位指令码](agv_vision/agv_vision/tasks/README.md#工位指令码)。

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
| 旧 `rcs_location_algorithm.yaml` | `rcs_imu/config/rcs_imu_algorithm.yaml`，保留 AGV 原运行参数 |

NX 上，原料抓取、粗加工抓回和码垛共用 `agv_vision/agv_vision/tasks/data/close_range_finetune/best_close_range_v2.engine`。缺少该文件时会报错。独立脚本可用 `--model`，主流程可用 `tested_model_path` 显式指定其他模型。非 Jetson 环境的原料、码垛和主流程仍可用 `AGV_YOLO_MODEL` 覆盖默认 ONNX 路径。

黑圆柱障碍检测需要独立的单类模型。NX 启动时优先查找 `agv_vision/models/black_cylinder_yolo26n.engine`，缺失时仍使用同名 ONNX。也可用 `obstacle_model_path` 指定路径。环号数字 CNN 和二维码识别各自使用原有后端。

截图保存在当前运行目录，也可用 `AGV_SNAPSHOT_DIR` 指定已有目录。普通构建后修改源码配置需重新构建，开发期可使用 `colcon build --symlink-install`。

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
- [rcs_imu：LPMS IMU 驱动及解算](rcs_imu/README.md)
- [rcs_location：串口全场定位](rcs_location/README.md)

Python 具体模块的说明集中在 [agv_vision/agv_vision](agv_vision/agv_vision/README.md)，区域步骤见 [tasks](agv_vision/agv_vision/tasks/README.md)。
