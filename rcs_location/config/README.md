# 定位解算配置

分别保存启动组合配置与解算节点参数，避免把 launch 开关混入算法参数。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [rcs_location.yaml](rcs_location.yaml) | 总启动配置：是否包含 IMU 驱动，以及驱动和算法 YAML 路径。 |
| [rcs_location_algorithm.yaml](rcs_location_algorithm.yaml) | 解算节点的 ros__parameters，包括输入输出、坐标系、标定、补偿、死区、零速和噪声配置。 |

## 配置关系

`rcs_location.yaml` 是应用配置字典，不是节点 `--params-file`；相对文件路径以该配置文件所在目录解析。
`rcs_location_algorithm.yaml` 以 `rcs_location_algorithm` 为节点键，默认接收 `/rcs_imu/data`。
`length_unit` 默认 `cm`、`angle_unit` 默认 `deg`，只影响自定义状态输出；Odometry 和 TF 始终为米和弧度。
`acceleration_sign` 与驱动输出约定配套，`imu_position` 以米描述 IMU 相对车体原点的位置。

[返回上级目录](../README.md)
