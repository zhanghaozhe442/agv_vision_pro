# 比赛现场数字识别续训

训练入口 `train.py` 从仓库中的 v6 ONNX 还原权重，并在固定随机种子下微调。`labels.json` 记录现场图片的人工阅图标签、原图圆心、半径和按场景划分的数据集。`digit_83.pt` 为选中模型的 PyTorch 参数（温度已折入最后一层），`metrics.json` 为训练曲线和最终评测数据。

复现训练需要原始 `123.zip`、历史现场 `field_rings.npz` 和历史运动增强 `motion_sim_dataset.npz`。历史数据使用既有训练数据，位置如下。

```bash
history_dir=/home/zhanghaozhe/.gemini/antigravity/brain/462e6881-6932-49a7-bd12-65a054a83257/scratch
/home/zhanghaozhe/miniconda3/envs/project/bin/python training/ring_digit_v7/train.py \
  --archive /home/zhanghaozhe/下载/123.zip \
  --history "$history_dir/field_rings.npz" \
  --replay "$history_dir/motion_sim_dataset.npz"
```

模型及带 SHA256 校验的推理清单输出至 `agv_vision/models/ring_digit_cnn_v7/`。`metrics.json` 中 `v7_uncalibrated` 表示统一 0.92 门槛的表现，`v7` 表示最终部署门槛的表现。历史模拟运动数据在模型选择之后用于校准部署门槛，现场留出数据没有参与模型参数训练或门槛计算。
