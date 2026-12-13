# 区域作业模块

保存正式任务复用的步骤逻辑，当前主状态机按阶段调用。集成模式注入 ROS 相机图像和串口桥，不让各步骤另开硬件。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [__init__.py](__init__.py) | load_modules() 导入四个区域模块；仅显式指定目录时兼容外部旧脚本。 |
| [turntable_grab.py](turntable_grab.py) | 逐帧发送当前目标色的物料坐标，收到完成反馈后切换下一目标。旧停稳检测器存放在 [废弃逻辑](../../deprecated_logic/)。 |
| [ring_place_grab.py](ring_place_grab.py) | 粗加工放置与抓回。独立运行和主状态机共用数字环号缓存、2 号环对中和 YOLO 抓回。 |
| [ring_place.py](ring_place.py) | 第一轮暂存放置：持续发送 2 号环，按任务映射记录每件完成。 |
| [stack_place.py](stack_place.py) | 第二轮按地面环 1→2→3 发送已有底块观测，帧内携带底块颜色，由下位机完成转位和放置。 |
| [ring_protocol.py](ring_protocol.py) | 为圆环脚本提供公共 STM32Protocol 类。 |
| [camera_utils.py](camera_utils.py) | 独立运行时使用的视频设备发现、打开、分辨率设置和 int16 范围限制。 |
| [web_view.py](web_view.py) | 独立任务脚本的 MJPEG 页面与按键转发，并检测桌面显示是否可用。 |

## 关键约定

主流程与单工位调试的站内观测均使用 0x35。放置帧的标签为地面环号，转盘料和抓回料的标签为车上存料槽号，码垛底块的标签为车上取料槽号。件号随 0x43 完成反馈推进。
转盘独立运行时用 `--task 412+321+214+312 --batch 1` 或 `--seq 412+123` 指定顺序。每帧只发一条当前物块观测（`type=1`），不计算或发送圆心。目标确认后直接使用当帧实测值，漏检立即标记不可见，不做预测。X 沿 U 向右、Y 沿 V 向下，单位 mm。

串口桥通过 `/serial_bridge/mcu_task_state` 发布 0x29 作业状态。粗加工放置和暂存平放持续发送 2 号环，收到本站 P2、P3 或 P4 后等待三次 0x43。下位机按任务码决定实际放置环。码垛 S0 发送 2 号环底块，S1 开始按环 1→2→3 逐件发送。每次真实 0x43 完成一件。

码垛底块和地面环均以全图中心为 (0, 0)，ROI 仅用于筛选检测框。

## 手动推进

四个独立脚本 在串口连接时也可按 `c` 或空格推进。独立脚本的网页预览支持按 `c` 或点击“手动推进”。`--manual-step` 仍用于关闭串口的预演。

主状态机在作业中接受终端或 OpenCV 窗口的 `c`、空格，也接受 `/task/cmd` 的 `step`。导航中按键仍确认到位，`/task/manual_arrive` 只确认导航。作业最后一步完成后按原配置进入下一段导航。

每次推进一件。粗加工前三次放置，后三次抓回。码垛在对中阶段首次按键进入 S1，之后逐件推进。手动操作只改变视觉任务进度，串口会继续发送新目标观测。操作前请确认机构已完成当前动作。手动和自动反馈相隔不到 250 ms 时只处理先到的一次，超过此间隔的迟到反馈可能推进下一件。

目标初次出现或位置突变后连续两帧确认。漏检帧标记不可见，连续三帧缺测后清空滤波状态。原料站坐标不使用 Kalman，其他工位沿用各自的坐标和偏航角滤波。

## 粗加工

在本目录执行 `python3 ring_place_grab.py --colors 1 2 4 --positions 1 2 3 --port /dev/ttyUSB0`。也可用 `--task-code 124+123+124+123 --batch 1` 指定任务批次。默认使用数字缓存，`--ring-id-mode tracking` 仅用于跟踪调试。

离线回放可用 `python3 ring_place_grab.py --image frame.png --preview --frames 30 --output /tmp/ring`。图片和视频在未指定串口时仅记录内存封包。ROS 命令 `ros2 run agv_vision ring_process_cached_test` 复用同一实现。

独立调试可使用 `python3 -m agv_vision.tasks.stack_place --help` 等模块入口查看参数；真正执行脚本时会按参数打开设备。

[返回上级目录](../README.md)
