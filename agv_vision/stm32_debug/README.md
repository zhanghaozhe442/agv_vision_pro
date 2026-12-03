# STM32 调参面板与 NX 远程调试

调试电脑用 BLE 连接车上的 BT04，面板通过 STM32 的 USART1 调参、读波形和观察状态机。NX 继续通过 USART3 与 STM32 交换视觉和任务帧。调试电脑通过 SSH 查看 NX 的 ROS 2 节点和话题，并在浏览器里看 NX 的相机预览。

| 链路 | 用途 | 设置 |
| --- | --- | --- |
| 调试电脑 ↔ BT04 ↔ STM32 USART1 | 调参、曲线、跑点、四状态机 | HC-05（`hc05V2.3_le`），BLE GATT FFE0/FFE1，模块 UART 115200 8N1 |
| NX ↔ STM32 USART3 | 视觉、任务触发与反馈 | PD8/PD9，115200 8N1，NX 侧由 `serial_bridge_node` 持有对应设备 |
| 调试电脑 ↔ NX | 相机预览、任务状态、日志 | SSH 及 SSH 本地端口转发 |

## 在调试电脑上打开

依赖只需安装在运行 Qt 面板的 Python 环境中。以下从当前源码目录运行，Python 3.10 或更新版本。若系统缺少 `venv`，先安装发行版的 `python3-venv`。

```bash
python3 -m venv ~/.venvs/agv-stm32-debug
~/.venvs/agv-stm32-debug/bin/python -m pip install -r agv_vision/stm32_debug/requirements.txt

source /opt/ros/humble/setup.bash
colcon build --packages-select agv_vision
source install/setup.bash

ros2 run agv_vision stm32_debug debug --python ~/.venvs/agv-stm32-debug/bin/python
ros2 run agv_vision stm32_debug mission --python ~/.venvs/agv-stm32-debug/bin/python
ros2 run agv_vision stm32_debug action --python ~/.venvs/agv-stm32-debug/bin/python
```

`debug` 是通用参数、曲线和 UART4 显示屏记录，`mission` 是路线和全流程，`action` 是抓取、放置、码垛、抓回的 Case 调参。三个入口任选一个连接。同一块蓝牙模块同时只保留一条调试连接。调试电脑没有 ROS 2 时，可直接用相同 Python 启动 `agv_vision/stm32_debug/dbg_panel.py --ble`，或换成 `mission_panel.py`、`action_tuner.py`。

默认 BLE 模式会扫描，按模块地址选中后点“连接”。Linux 使用 BlueZ 5.55 或更新版本。如果能扫描到模块但无 ACK，先断开面板，在 `bluetoothctl` 中开启扫描并用 `pair <模块地址>` 完成配对，再断开该工具建立的连接、停止扫描，回面板连接。Windows 原有“修复重连”仍可使用。[Bleak 后端要求](https://bleak.readthedocs.io/en/latest/backends/index.html)

真正的 SPP 模块可用 `--transport spp` 选择系统提供的串口。BT04 固件用 CH343 临时接入 USART1 时，也用该选项的 115200 设置。高速 USB 固件用 `--transport usb`（460800）。USART1 上使用 CH343 前先断开 BT04 的 TX/RX。首次连接确认日志依次出现 `ACK`、完整 `Q` 表及更新的波形，再核对路线回读。

## 从电脑看 NX

在 NX 上加载运行视觉任务的 ROS 2 工作空间及相同的 ROS 环境，然后启动预览。

```bash
ros2 run agv_vision web_preview --host 127.0.0.1 --port 8080
```

在电脑建立转发，把 `nxuser@nx-host` 换成 NX 的用户名和地址。

```bash
ssh -N -L 127.0.0.1:18080:127.0.0.1:8080 nxuser@nx-host
```

浏览器打开 `http://127.0.0.1:18080` 看相机、扫码、任务和串口状态。另开 SSH 会话按需执行 `ros2 topic echo /serial_bridge/mcu_ready --once`、`ros2 topic echo /task/status --once`，或者用 `ros2 topic echo /serial_bridge/rx` 跟踪 STM32 帧。

如果电脑超出 BLE 覆盖范围，可让车上的 NX 使用它自己的蓝牙适配器连接模块。电脑有 X server、NX 已启用 SSH X11 转发时，用 `ssh -X nxuser@nx-host` 登录，在 NX 上运行同一个调参入口，窗口显示在电脑上。需要先在 NX 验证扫描、配对、ACK 和完整参数表。相机画面仍走 SSH 转发的浏览器预览。

测试时先看 `mcu_ready`、波形和任务状态。随后用屏幕或面板其中一个入口发起流程，跟踪 `0x45` 启动、`0x39` 到位、`0x43` 动作完成。按现有固件行为，BLE 掉线后正在执行的任务会继续，实车动作联调需有现场急停。

## 源码参数与离线仿真

日志默认保存在 `~/.local/state/agv_vision/stm32_debug`，可通过 `XDG_STATE_HOME` 更换上级目录。四状态机的离线预览使用随面板导入的参数与 Case 说明。联机操作按 STM32 回读的参数表识别参数 ID。

设置 `AGV_STM32_ROOT` 指向对应的 STM32 工程可读本地参数注释、写回源码和使用离线仿真。写回源码还需重新编译烧录。仿真使用 `gcc` 编译该路径的 C 源码，在跑点面板选择“离线仿真”，或运行 `ros2 run agv_vision stm32_debug mission --simulate` 并按需附上 `--python`。仿真构建产物也保存在面板状态目录。

面板来自 `下载/agv_stm32_v1.0_0x42grab/pid_tuner`，保留了原项目的 CC0 许可证。现有固件工程可继续单独构建。
