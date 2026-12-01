# 通用环号 OCR 模型

供选择 OCR 后端时识别环内印刷数字，作为轻量 CNN 之外的可选识别路径。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [PP-OCRv6_rec_small.onnx](PP-OCRv6_rec_small.onnx) | RapidOCR 文字识别网络，对圆环内裁剪 ROI 进行识别。 |
| [manifest.json](manifest.json) | 记录模型名称、来源、用途及 SHA256。 |

## 使用方式

主流程设置 `ring_digit_backend:=ocr`，默认定位到本目录；也可用 `ring_digit_model_dir` 指定其他模型目录。
由 `RingDigitReader` 加载 `rapidocr`，仅接受完整的环号 1/2/3，并处理多个旋转方向。
本目录不提供文字检测网络，也不以文字框中心代替圆环几何中心。

[返回上级目录](../README.md)
