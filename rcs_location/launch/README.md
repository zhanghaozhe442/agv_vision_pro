# 定位启动组合

提供完整 IMU 驱动加解算组合，以及仅运行算法的入口。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_location.launch.py](rcs_location.launch.py) | 读取 config 参数指向的组合 YAML，按 imu_enabled 包含驱动，并包含算法 launch。 |
| [rcs_location_algorithm.launch.py](rcs_location_algorithm.launch.py) | 读取 algorithm_config，启动 rcs_location_algorithm_node，节点名为 rcs_location_algorithm。 |

```bash
ros2 launch rcs_location rcs_location.launch.py
ros2 launch rcs_location rcs_location_algorithm.launch.py
```

第一条命令默认包含驱动，第二条适用于已有 IMU 输入的场景，按场景选择。
驱动参数与算法参数通过各自 YAML 传入；两个入口均不负责 STM32 的 0x66 串口转发。

[返回上级目录](../README.md)
