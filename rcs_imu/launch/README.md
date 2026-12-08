# IMU 驱动启动文件

提供 IMU 驱动和里程计解算的独立入口。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_imu.launch.py](rcs_imu.launch.py) | 默认启动驱动和解算，配置参数为 `imu_config` 与 `imu_algorithm_config`。 |
| [rcs_imu_algorithm.launch.py](rcs_imu_algorithm.launch.py) | 单独启动 IMU 解算，配置参数为 `algorithm_config`。 |

```bash
ros2 launch rcs_imu rcs_imu.launch.py imu_config:=/实际路径/rcs_imu.yaml
```

只启动驱动时添加 `enable_algorithm:=false`。需要向 STM32 转发解算结果时，用 `agv_vision imu_serial.launch.py` 并设置 `imu_forward_enabled:=true`。

[返回上级目录](../README.md)
