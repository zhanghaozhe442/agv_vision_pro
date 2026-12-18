# 视觉推理模型

保存运行必需及可配置使用的推理资产，统一安装到 share/agv_vision/models，不保存训练权重与训练数据。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [best.onnx](best.onnx) | YOLO 物料检测模型，颜色类别 1～6，对应红、黄、蓝、绿、黑、浅蓝。 |

## 子目录

- [ring_digit_cnn_v7/](ring_digit_cnn_v7/README.md)：比赛现场数据续训后的默认环号 CNN。
- [ring_digit_cnn_v6/](ring_digit_cnn_v6/README.md)：历史环号识别模型。
- [ring_digit_cnn_v5/](ring_digit_cnn_v5/README.md)：历史环号识别模型。
- [wechat_qrcode/](wechat_qrcode/README.md)：WeChat 二维码模型。

## 选择规则

NX 的物料 YOLO 默认使用 `../agv_vision/tasks/data/close_range_finetune/best_close_range_v2.engine`。主流程可用 `tested_model_path` 指定模型。黑圆柱检测单独查找本目录的 `black_cylinder_yolo26n.engine`，缺失时使用同名 ONNX。
环号默认使用 [ring_digit_cnn_v7](ring_digit_cnn_v7/README.md)。
[wechat_qrcode](wechat_qrcode/README.md) 用于二维码定位与超分辨率。
所有路径由 Python 包的 `paths.py` 与读取器定位；普通安装不依赖原始源码目录。

[返回上级目录](../README.md)
