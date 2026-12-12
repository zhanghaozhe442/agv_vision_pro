# 区域作业模块

保存正式任务复用的步骤逻辑，当前主状态机按阶段调用。集成模式注入 ROS 相机图像和串口桥，不让各步骤另开硬件。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [__init__.py](__init__.py) | load_modules() 导入四个区域模块；仅显式指定目录时兼容外部旧脚本。 |
| [turntable_grab.py](turntable_grab.py) | 逐帧发送当前目标色的物料坐标，收到完成反馈后切换下一目标。旧停稳检测器存放在 [废弃逻辑](../../deprecated_logic/)。 |
| [ring_place_grab.py](ring_place_grab.py) | 粗加工放置与抓回基础类，供上层 RingProcessTask 继承并复用相机、协议和动作步骤。 |
| [ring_place.py](ring_place.py) | 第一轮暂存放置：根据任务颜色与环位映射发送目标圆心并等待完成。 |
| [stack_place.py](stack_place.py) | 第二轮按地面环 1→2→3 发送已有底块观测，帧内携带底块颜色，由下位机完成转位和放置。 |
| [ring_protocol.py](ring_protocol.py) | 为圆环脚本提供公共 STM32Protocol 类。 |
| [camera_utils.py](camera_utils.py) | 独立运行时使用的视频设备发现、打开、分辨率设置和 int16 范围限制。 |
| [web_view.py](web_view.py) | 独立任务脚本的 MJPEG 页面与按键转发，并检测桌面显示是否可用。 |

## 关键约定

主流程与单工位调试的站内观测均使用 0x35。放置帧的标签为地面环号，转盘料和抓回料的标签为车上存料槽号，码垛底块的标签为车上取料槽号。件号随 0x43 完成反馈推进。
粗加工放置和暂存平放先发送 2 号环观测，码垛先发送 2 号环上的底块观测。参考目标可见且成功发送时，像素坐标相对准心的 X、Y 偏差须连续三帧各在 ±5 px 内，之后从下一帧开始按任务顺序发送。对中期间的 0x43 不推进件号。
目标初次出现或位置突变后连续两帧确认。漏检帧标记不可见，连续三帧缺测后清空滤波状态。有效坐标与圆环偏航角使用 Kalman 滤波。
当前粗加工的实际入口是上级 [ring_process_task.py](../ring_process_task.py)，仍依赖本目录的基础模块。

独立调试可使用 `python3 -m agv_vision.tasks.stack_place --help` 等模块入口查看参数；真正执行脚本时会按参数打开设备。

[返回上级目录](../README.md)
