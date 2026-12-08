"""Train a separate one-class YOLO26n detector for the 50×100 mm black cylinder."""

import argparse
from pathlib import Path

import torch
from ultralytics import YOLO, settings


ROOT = Path(__file__).resolve().parent
DATA = ROOT / 'dataset' / 'data.yaml'
BASE_WEIGHTS = Path('/home/zhanghaozhe/agv_vision/weights/yolo26n.pt')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', default='0')
    parser.add_argument('--epochs', type=int, default=100)
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--batch', type=int, default=12)
    parser.add_argument('--patience', type=int, default=42)
    parser.add_argument('--output', type=Path, default=ROOT / 'black_cylinder_yolo26n.pt')
    args = parser.parse_args()
    if not DATA.is_file():
        parser.error('Run prepare_dataset.py first')
    if args.device != 'cpu' and not torch.cuda.is_available():
        parser.error('PyTorch CUDA is unavailable; use --device cpu for CPU training')
    torch.set_num_threads(min(8, torch.get_num_threads()))
    settings.update({'sync': False, 'wandb': False})
    model = YOLO(str(BASE_WEIGHTS), task='detect')
    model.train(
        data=str(DATA), project=str(ROOT / 'runs'), name=f'yolo26n_{args.imgsz}', exist_ok=False,
        end2end=False, epochs=args.epochs, patience=args.patience, imgsz=args.imgsz,
        batch=args.batch, device=args.device, workers=4, cache='ram', amp=False,
        optimizer='AdamW', lr0=.0015, lrf=.06, cos_lr=True, warmup_epochs=2,
        hsv_h=.008, hsv_s=.28, hsv_v=.32, degrees=9, translate=.1, scale=.40,
        fliplr=.5, flipud=0.0, mosaic=.65, close_mosaic=12, mixup=0.0,
        seed=42, plots=False, verbose=True,
    )
    best = Path(model.trainer.best)
    deliverable = args.output.resolve()
    deliverable.parent.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(best), task='detect')
    model.model.end2end = False
    model.save(deliverable)
    model = YOLO(str(deliverable), task='detect')
    model.export(format='onnx', imgsz=args.imgsz, batch=1, dynamic=False, opset=13,
                 simplify=False, nms=False, end2end=False, device='cpu')


if __name__ == '__main__':
    main()
