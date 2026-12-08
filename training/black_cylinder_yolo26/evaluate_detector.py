"""Score the held-out video groups and verify that the single-class ONNX can run."""

import argparse
from collections import Counter
import json
from pathlib import Path
import time

import cv2
import numpy as np
import onnx
import onnxruntime as ort
from PIL import Image, ImageDraw
import torch
from ultralytics import YOLO


ROOT = Path(__file__).resolve().parent
IOU_THRESHOLD = .50


def overlap(a, b):
    w = max(0., min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0., min(a[3], b[3]) - max(a[1], b[1]))
    inter = w*h
    return inter / ((a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - inter)


def report(rows, cutoff):
    tp = fp = fn = 0
    counts = Counter()
    matched_by_count = Counter()
    details = []
    for row in rows:
        gt = row['boxes']
        pred = [(box, conf) for box,conf in row['detections'] if conf >= cutoff]
        remaining = set(range(len(gt)))
        n_tp = 0
        for box, conf in sorted(pred,key=lambda p: -p[1]):
            if remaining:
                idx = max(remaining,key=lambda i:overlap(box,gt[i]))
                if overlap(box,gt[idx]) >= IOU_THRESHOLD:
                    remaining.remove(idx)
                    n_tp += 1
        tp += n_tp
        fp += len(pred)-n_tp
        fn += len(gt)-n_tp
        counts[len(gt)] += 1
        matched_by_count[len(gt)] += n_tp == len(pred) == len(gt)
        details.append(dict(index=row['index'], photo=row['photo'], boxes=gt,
                            predictions=pred, true_positives=n_tp))
    return (dict(tp=tp,fp=fp,fn=fn,precision=tp/max(1,tp+fp),recall=tp/max(1,tp+fn),
                 f1=2*tp/max(1,2*tp+fp+fn), all_objects_correct=sum(matched_by_count.values()),
                 frames=len(rows), image_matches_by_count={n:[matched_by_count[n],counts[n]] for n in sorted(counts)}), details)


def review(split, details, output):
    panel = Image.new('RGB',(1000,168*((len(details)+4)//5)),'#16243a')
    mark = ImageDraw.Draw(panel)
    for i, row in enumerate(details):
        left, top = i%5*200, i//5*168
        with Image.open(ROOT / 'dataset' / 'images' / split / row['photo']) as src:
            panel.paste(src.resize((198,149)),(left,top))
        for l,t,r,b in row['boxes']:
            mark.rectangle((left+l*198/640,top+t*149/480,left+r*198/640,top+b*149/480),outline='#50df82')
        for (l,t,r,b), conf in row['predictions']:
            mark.rectangle((left+l*198/640,top+t*149/480,left+r*198/640,top+b*149/480),outline='#ffb45a')
        mark.text((left+5,top+151),f"{row['index']:03d}  GT {len(row['boxes'])} / model {len(row['predictions'])}",fill='white')
    panel.save(output / f'{split}_predictions.jpg',quality=94)


def verify_onnx(path, sample, size):
    onnx.checker.check_model(str(path))
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 4
    opts.inter_op_num_threads = 1
    runner = ort.InferenceSession(str(path),sess_options=opts,providers=['CPUExecutionProvider'])
    input_info, output_info = runner.get_inputs()[0], runner.get_outputs()[0]
    if input_info.shape != [1,3,size,size] or output_info.shape[:2] != [1,5]:
        raise RuntimeError(f'Unexpected ONNX tensor shapes: {input_info.shape} -> {output_info.shape}')
    source = cv2.imread(str(sample))
    canvas = np.full((size,size,3),114,dtype=np.uint8)
    resized = cv2.resize(source,(size,round(size*source.shape[0]/source.shape[1])))
    start = (size-resized.shape[0])//2
    canvas[start:start+resized.shape[0]] = resized
    data = np.ascontiguousarray(canvas[:,:,::-1].transpose(2,0,1)[None],dtype=np.float32) / 255.
    result = runner.run(None,{input_info.name:data})[0]
    if not np.isfinite(result).all() or not (result[0,4] >= 0).all() or not (result[0,4] <= 1).all():
        raise RuntimeError('Unexpected values from the ONNX detector')
    try:
        net = cv2.dnn.readNetFromONNX(str(path))
        net.setInput(data)
        dnn = net.forward()
        opencv = {'version':cv2.__version__,'output':list(dnn.shape),
                  'max_abs_diff_vs_ort':float(np.max(np.abs(dnn-result)))}
    except cv2.error as err:
        opencv = {'version': cv2.__version__, 'error': str(err)}
    elapsed=[]
    for _ in range(25):
        t=time.perf_counter()
        runner.run(None,{input_info.name:data})
        elapsed.append((time.perf_counter()-t)*1000)
    return dict(input=input_info.shape, output=output_info.shape,
                laptop_ort_cpu_median_ms=round(float(np.median(elapsed)),2),opencv_dnn=opencv)


def predict_split(model, rows, split, size, batch, nms_iou):
    part = [dict(row) for row in rows if row['split'] == split]
    images = [str(ROOT / 'dataset' / 'images' / split / row['photo']) for row in part]
    # A list of image paths is read as a single batch by the Ultralytics image loader.
    for start in range(0, len(images), batch):
        end = start + batch
        results = model.predict(images[start:end], conf=.02, iou=nms_iou, imgsz=size, end2end=False,
                                rect=False, verbose=False, stream=True, device='cpu')
        for row, result in zip(part[start:end], results, strict=True):
            row['detections'] = list(zip(result.boxes.xyxy.tolist(), result.boxes.conf.tolist(), strict=True))
    return part


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, default=ROOT / 'black_cylinder_yolo26n.pt')
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--val-only', action='store_true')
    parser.add_argument('--output', type=Path, default=ROOT)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(6)
    cv2.setNumThreads(2)
    model = YOLO(args.weights,task='detect')
    rows = json.loads((ROOT/'annotations.json').read_text())
    cutoffs = (.03,.05,.075,.10,.125,.15,.175,.20,.25,.30,.35,.40,.45,.50,.55,.60,.65,.70)
    val_predictions = {iou: predict_split(model, rows, 'val', args.imgsz, 4, iou)
                       for iou in (.25, .35, .45, .55)}
    scores = {(iou, cut): report(part, cut)[0] for iou, part in val_predictions.items() for cut in cutoffs}
    nms_iou, cutoff = max(scores, key=lambda pair: (scores[pair]['f1'], scores[pair]['all_objects_correct'],
                                                   -abs(pair[0]-.45), pair[1]))
    result = {'image_size':args.imgsz,'confidence':cutoff,'nms_iou':nms_iou,'match_iou':IOU_THRESHOLD,
              'validation_threshold_sweep':[{**score, 'nms_iou':iou, 'confidence':cut}
                                            for (iou, cut), score in scores.items()]}
    predictions = {'val': val_predictions[nms_iou]}
    if not args.val_only:
        predictions['test'] = predict_split(model, rows, 'test', args.imgsz, 4, nms_iou)
    for split, part in predictions.items():
        result[split], details = report(part, cutoff)
        review(split,details,args.output)
    if not args.val_only:
        sample = ROOT/'dataset'/'images'/'test'/predictions['test'][0]['photo']
        onnx_path = args.weights.with_suffix('.onnx')
        result['onnx'] = verify_onnx(onnx_path,sample,args.imgsz)
        onnx_model = YOLO(onnx_path, task='detect')
        onnx_predictions = predict_split(onnx_model, rows, 'test', args.imgsz, 1, nms_iou)
        result['onnx']['test'], onnx_details = report(onnx_predictions, cutoff)
        if result['onnx']['test'] != result['test']:
            review('test', onnx_details, args.output)
        metrics = model.val(data=str(ROOT/'dataset'/'data.yaml'),split='test',device='cpu',imgsz=args.imgsz,
                            batch=4,plots=False,project=str(ROOT/'runs'),name='test_metrics',verbose=False,
                            end2end=False, rect=False, iou=nms_iou)
        result['test']['map50']=float(metrics.box.map50)
        result['test']['map50_95']=float(metrics.box.map)
    (args.output/'evaluation.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='validation_threshold_sweep'},indent=2))


if __name__=='__main__':
    main()
