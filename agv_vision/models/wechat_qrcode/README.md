# WeChat 二维码模型

为 QRDetector 提供二维码定位和超分辨率模型，四个文件组成一组运行资产。

## 文件功能

| 文件 | 功能 |
| --- | --- |
| [detect.prototxt](detect.prototxt) | 二维码定位网络结构。 |
| [detect.caffemodel](detect.caffemodel) | 二维码定位网络权重。 |
| [sr.prototxt](sr.prototxt) | 二维码超分辨率网络结构。 |
| [sr.caffemodel](sr.caffemodel) | 二维码超分辨率网络权重。 |

## 后端关系

有 OpenCV contrib 的 `wechat_qrcode_WeChatQRCode` 时优先使用完整 WeChat 检测器。
缺少该模块但存在 `cv2.dnn.readNetFromCaffe` 时，可加载定位与超分网络，配合其余解码路径。
两种接口均不可用时由 QRDetector 继续走其他二维码检测路径；模型文件存在不代表当前 OpenCV 一定提供上述接口。

[返回上级目录](../README.md)
