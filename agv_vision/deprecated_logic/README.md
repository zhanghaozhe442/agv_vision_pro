# 废弃逻辑

[`turntable_monitor.py`](turntable_monitor.py) 保存早期转盘停止检测器。原流程通过帧差检测由动到静并等待连续稳定帧。当前转盘任务在检测到目标色时逐帧发送坐标。此目录位于 ROS Python 包之外，供查阅旧实现。

[`ring_shift_controller.py`](ring_shift_controller.py)、[`ring_view_search.py`](ring_view_search.py) 与 [`test_ring_shift_v1.py`](test_ring_shift_v1.py) 保存早期“粗加工区/暂存区 1/2/3 环间通过底盘粗移（0x23/0x24）切换”的控制器逻辑及对应单元测试。现已改为由下位机直接解算云台移动，任务流程中已移除该控制器调用。
