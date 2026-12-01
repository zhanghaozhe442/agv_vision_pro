# 视觉推理模型

保存运行必需及可配置使用的推理资产，统一安装到 share/agv_vision/models，不保存训练权重与训练数据。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [best.onnx](best.onnx) | YOLO 物料检测模型，颜色类别 1～6，对应红、黄、蓝、绿、黑、浅蓝。 |

## 子目录

- [ring_digit_cnn_v5/](ring_digit_cnn_v5/README.md)：轻量环内数字 CNN。
- [ring_ocr/](ring_ocr/README.md)：通用环号 OCR 模型。
- [wechat_qrcode/](wechat_qrcode/README.md)：WeChat 二维码模型。

## 选择规则

YOLO 默认使用本目录 `best.onnx`；`AGV_YOLO_MODEL` 或主流程 `tested_model_path` 可指定其他 ONNX 或 NX `.engine` 文件。
环号默认使用 [ring_digit_cnn_v5](ring_digit_cnn_v5/README.md)，`ring_digit_backend:=ocr` 切换 [ring_ocr](ring_ocr/README.md)。
[wechat_qrcode](wechat_qrcode/README.md) 用于二维码定位与超分辨率。
所有路径由 Python 包的 `paths.py` 与读取器定位；普通安装不依赖原始源码目录。

[返回上级目录](../README.md)
