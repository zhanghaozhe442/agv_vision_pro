# 定位算法离线回归

通过人工构造的姿态、加速度、角速度与时间序列校验积分行为，不需要 IMU 硬件或 ROS 节点运行。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [test_imu.cpp](test_imu.cpp) | 验证初始化、运动积分、重力与坐标处理、异常输入、时间间断及抑噪约束等算法行为。 |

在工作空间根目录启用 `BUILD_TESTING` 构建后运行：

```bash
colcon test --packages-select rcs_location
colcon test-result --verbose
```

CTest 用例名为 `imu_algorithm`，测试目标为 `rcs_location_algorithm_test`，直接调用解算库。

[返回上级目录](../README.md)
