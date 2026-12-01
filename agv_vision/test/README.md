# 视觉离线回归测试

保存当前保留的 unittest 回归，用内存图像和模拟协议验证算法与任务逻辑。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [test_qr_detector_glare.py](test_qr_detector_glare.py) | 二维码反光复原、间歇漏检确认及可用时的 Caffe 定位回退。 |
| [test_wechat_qr.py](test_wechat_qr.py) | WeChat 模型加载、模型缺失回退、识别结果与扫码超时行为。 |
| [test_ring_identity_cache.py](test_ring_identity_cache.py) | 身份确认、改号、重复编号、过期、缺环及后台样本时效。 |
| [test_ring_slot_tracker.py](test_ring_slot_tracker.py) | 遮挡、运动补偿、缺环和重新初始化时的环位关联。 |
| [test_ring_shift_v1.py](test_ring_shift_v1.py) | 0x23/0x24 编解码、请求关联、粗移门槛及视觉阻断。 |
| [test_serial_protocol_frames.py](test_serial_protocol_frames.py) | 0x31/0x33 的 14 字节编码、普通控制帧及断连不写入行为。 |
| [test_stack_place_logic.py](test_stack_place_logic.py) | 地面环顺序、同色车槽匹配、坐标有效性和完成反馈推进。 |
| [test_task_manager_manual.py](test_task_manager_manual.py) | 完整主状态机阶段切换、导航确认、扫码与码垛映射。 |
| [test_turntable_feedback.py](test_turntable_feedback.py) | 转盘任务的完成帧去重、回调时序和资源释放。 |
| [test_web_preview.py](test_web_preview.py) | 图像选择、过期、JPEG 缓存、手动启动以及 HTTP/MJPEG 接口。 |

## 运行

在本 ROS 包根目录，以已配置视觉和 ROS 依赖的 Python 执行：

```bash
python3 -m unittest discover -s test -v
```

默认 unittest 回归不连接真实相机或串口。HTTP 测试需允许监听本地端口；WeChat/Caffe 测试需相应 OpenCV 接口，不具备条件时会跳过。
`test_wechat_qr.py` 另有图片和相机命令行调试功能，该功能与 unittest 回归入口不同。

[返回上级目录](../README.md)
