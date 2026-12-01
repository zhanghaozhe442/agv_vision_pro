# 轻量环内数字 CNN

供 LightRingDigitReader 读取环内 1/2/3，输入为 64×64 的整环与笔画双视图。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [digit_17.onnx](digit_17.onnx) | 清单中的第一个分类器；默认 max_models=1 时加载此模型。 |
| [digit_83.onnx](digit_83.onnx) | 清单中的第二个分类器；配置多模型时参与一致性判定。 |
| [manifest.json](manifest.json) | 记录输入版本、类别、阈值、置信差、模型文件及 SHA256。 |

## 加载关系

`RingDigitReader → LightRingDigitReader` 根据 `manifest.json` 识别模型类型，加载时核对哈希。
多模型结果需符合标签、阈值及置信差要求，不能确认时返回未识别结果。
模型选择由 `ring_vision.ring_digit_backend` 与 `ring_digit_model_dir` 控制，运行依赖 `onnxruntime`。

[返回上级目录](../README.md)
