# 区域作业模块

保存正式任务复用的步骤逻辑，当前主状态机按阶段调用。集成模式注入 ROS 相机图像和串口桥，不让各步骤另开硬件。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [__init__.py](__init__.py) | load_modules() 导入四个区域模块；仅显式指定目录时兼容外部旧脚本。 |
| [turntable_grab.py](turntable_grab.py) | 逐帧发送当前目标色的物料坐标，收到完成反馈后切换下一目标。旧停稳检测器存放在 [废弃逻辑](../../deprecated_logic/)。 |
| [ring_place_grab.py](ring_place_grab.py) | 粗加工放置与抓回基础类，供上层 RingProcessTask 继承并复用相机、协议和动作步骤。 |
| [ring_place.py](ring_place.py) | 第一轮暂存放置：根据任务颜色与环位映射发送目标圆心并等待完成。 |
| [stack_place.py](stack_place.py) | 第二轮按地面环 1→2→3 检测已有底块，选择车上同色槽位进行码垛。 |
| [ring_protocol.py](ring_protocol.py) | 圆环任务的公共 STM32Protocol 兼容类；0x31/0x33 使用公共 14 字节编码。 |
| [stack_protocol.py](stack_protocol.py) | 码垛任务的 0x33 协议适配，第三字段表示车上槽位。 |
| [camera_utils.py](camera_utils.py) | 独立运行时使用的视频设备发现、打开、分辨率设置和 int16 范围限制。 |
| [web_view.py](web_view.py) | 独立任务脚本的 MJPEG 页面与按键转发，并检测桌面显示是否可用。 |

## 关键约定

地面环号表示作业目标，车槽号表示从车上哪一槽取料或存料，两者不能互换。
0x31 表示圆心偏移，0x33 表示物料坐标，均含槽号与 yaw；0x43 完成反馈推进本件任务，不能用等待时长替代。
当前粗加工的实际入口是上级 [ring_process_task.py](../ring_process_task.py)，仍依赖本目录的基础模块。

独立调试可使用 `python3 -m agv_vision.tasks.stack_place --help` 等模块入口查看参数；真正执行脚本时会按参数打开设备。

[返回上级目录](../README.md)
