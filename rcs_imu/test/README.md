# IMU 转换回归

离线校验 SDK 数据到标准 Imu 的转换，不连接设备。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [test_conversion.cpp](test_conversion.cpp) | 验证输出使能位、缺失字段、姿态归一化、单位和安装旋转等转换行为。 |

在工作空间根目录启用 `BUILD_TESTING` 构建后，执行：

```bash
colcon test --packages-select rcs_imu
colcon test-result --verbose
```

CTest 用例名为 `imu_conversion`，可执行测试目标为 `rcs_imu_conversion_test`。

[返回上级目录](../README.md)
