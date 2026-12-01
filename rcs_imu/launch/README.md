# IMU 驱动启动文件

仅负责加载驱动配置并启动 rcs_imu_node，不启动位置解算或 STM32 串口桥。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_imu.launch.py](rcs_imu.launch.py) | 声明 imu_config 参数，默认加载本包 config/rcs_imu.yaml，将节点命名为 rcs_imu。 |

```bash
ros2 launch rcs_imu rcs_imu.launch.py imu_config:=/实际路径/rcs_imu.yaml
```

需要驱动与解算一起启动时，使用上层 `agv_vision imu_serial.launch.py` 或 `rcs_location rcs_location.launch.py`。

[返回上级目录](../README.md)
