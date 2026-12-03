# 废弃逻辑

[`turntable_monitor.py`](turntable_monitor.py) 保存早期转盘停止检测器。原流程通过帧差检测由动到静并等待连续稳定帧。当前转盘任务在检测到目标色时逐帧发送坐标。此目录位于 ROS Python 包之外，供查阅旧实现。
