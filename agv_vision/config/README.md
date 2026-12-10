# 统一视觉运行配置

集中保存主任务、启动门槛、环号识别及环间粗移的运行参数，由 runtime_config.py 加载。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [agv_runtime.yaml](agv_runtime.yaml) | 主任务、视觉检测和启动门槛的运行配置。 |

## 参数分组

| 配置段 | 功能 |
| --- | --- |
| `ring_shift` | 两区域位移轴、粗移比例、时长或速度、等距确认及缺环消抖。 |
| `ring_vision` | CNN/OCR 后端、模型目录、确认次数、身份缓存和识别间隔。 |
| `detection_filter` | 目标初现或坐标突变的确认帧数、连续缺测后的清空帧数和坐标突变阈值（mm）。 |
| `startup_gate` | 屏幕启动门槛。 |
| `task` | 默认任务码、作业超时、码垛 ROI、导航及扫码参数。 |

这是应用配置字典，不是可直接传给 `--params-file` 的 `ros__parameters` 文件。
当前默认数字后端为 `cnn`，等待屏幕启动；launch 显式参数可覆盖相应默认值。
IMU 驱动与解算默认配置由 [rcs_imu/config](../../rcs_imu/config/README.md) 管理。

[返回上级目录](../README.md)
