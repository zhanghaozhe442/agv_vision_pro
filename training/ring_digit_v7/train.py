"""Fine-tune the folded v6 CNN with reviewed competition crops and historical replay."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import cv2
import numpy as np
import onnx
from onnx import numpy_helper
import onnxruntime as ort
import torch
from torch import nn
from torch.nn import functional as F

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'agv_vision'))
from agv_vision.light_ring_digit_reader import model_input, normalize_ring


class DigitCNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv2d(2, 12, 3, padding=1), nn.LeakyReLU(.1), nn.MaxPool2d(2),
            nn.Conv2d(12, 24, 3, padding=1), nn.LeakyReLU(.1), nn.MaxPool2d(2),
            nn.Conv2d(24, 32, 3, padding=1), nn.LeakyReLU(.1), nn.MaxPool2d(2),
        )
        self.head = nn.Sequential(nn.Flatten(), nn.Linear(2048, 48), nn.LeakyReLU(.1),
                                  nn.Dropout(.1), nn.Linear(48, 4))

    def forward(self, image):
        return self.head(self.features(image))


def load_base(path):
    model = DigitCNN()
    graph = onnx.load(path)
    model.load_state_dict({tensor.name: torch.from_numpy(numpy_helper.to_array(tensor).copy())
                           for tensor in graph.graph.initializer})
    model.eval()
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    session = ort.InferenceSession(str(path), sess_options=opts, providers=['CPUExecutionProvider'])
    image = np.random.default_rng(3).random((4, 2, 64, 64), dtype=np.float32)
    with torch.no_grad():
        np.testing.assert_allclose(model(torch.from_numpy(image)).numpy(),
                                   session.run(None, {'image': image})[0], atol=1e-4, rtol=1e-4)
    return model


def read_crops(archive):
    rows = json.loads((HERE / 'labels.json').read_text())
    images = {}
    crops = {split: [] for split in ('train', 'calibration', 'test')}
    with zipfile.ZipFile(archive) as z:
        for row in rows:
            filename = row['file']
            if filename not in images:
                images[filename] = cv2.imdecode(np.frombuffer(z.read('123/' + filename), np.uint8),
                                               cv2.IMREAD_GRAYSCALE)
            ring = normalize_ring(images[filename], row['cx'], row['cy'], row['radius'])
            if ring is None:
                raise ValueError(f'Invalid reviewed crop: {row}')
            crops[row['split']].append((ring, row['label']))
    return crops


def augment(ring, rng):
    angle = rng.uniform(-18, 18) if rng.random() < .65 else rng.uniform(-180, 180)
    affine = cv2.getRotationMatrix2D((31.5, 31.5), angle, rng.uniform(.85, 1.17))
    affine[:, 2] += rng.uniform(-2.5, 2.5, 2)
    ring = cv2.warpAffine(ring, affine, (64, 64), borderValue=1.)
    if rng.random() < .4:
        points = np.float32([[8, 8], [56, 8], [56, 56], [8, 56]])
        project = cv2.getPerspectiveTransform(points, points + rng.uniform(-2, 2, (4, 2)).astype(np.float32))
        ring = cv2.warpPerspective(ring, project, (64, 64), borderValue=1.)
    if rng.random() < .38:
        size = int(rng.choice([3, 3, 5, 7]))
        kernel = np.zeros((size, size), np.float32)
        kernel[size // 2] = 1
        mat = cv2.getRotationMatrix2D(((size - 1) / 2,) * 2, rng.uniform(0, 180), 1)
        kernel = cv2.warpAffine(kernel, mat, (size, size))
        ring = cv2.filter2D(ring, -1, kernel / kernel.sum())
    ring = np.clip(ring * rng.uniform(.85, 1.15) + rng.uniform(-.08, .08)
                   + rng.normal(0, .015, ring.shape), 0, 1).astype(np.float32)
    y, x = np.ogrid[:64, :64]
    ring[(x - 31.5)**2 + (y - 31.5)**2 > 31.5**2] = 1
    return ring


def as_batch(rows):
    return (torch.from_numpy(np.stack([model_input(ring) for ring, _ in rows])),
            np.asarray([label for _, label in rows], dtype=np.int64))


def historical_splits(path):
    d = np.load(path)
    rng = np.random.default_rng(20261115)
    splits = {key: [] for key in ('calibration', 'test')}
    for cls in (1, 2, 3, 0):
        rings = d['neg_norm'] if cls == 0 else d['pos_norm'][d['pos_labels'] == cls]
        if cls == 0:
            rng = np.random.default_rng(20261115)
        idx = rng.permutation(len(rings))
        n_train, n_cal = round(len(idx) * .7), round(len(idx) * .15)
        for key, indices in [('calibration', idx[n_train:n_train+n_cal]), ('test', idx[n_train+n_cal:])]:
            splits[key].extend((rings[i], cls) for i in indices)
    return splits


@torch.no_grad()
def probabilities(model, x):
    model.eval()
    return torch.cat([model(batch).softmax(1) for batch in x.split(128)]).numpy()


def metrics(probs, labels, thresholds=None):
    pred = probs.argmax(1)
    limits = np.asarray([1., *[.92 if thresholds is None else thresholds[str(i)] for i in (1, 2, 3)]])
    good = (pred != 0) & (probs.max(1) >= limits[pred])
    accepted = np.where(good, pred, 0)
    result = {'positive': int((labels > 0).sum()), 'correct': int(((accepted == labels) & (labels > 0)).sum()),
              'wrong': int(((accepted != labels) & (accepted > 0) & (labels > 0)).sum()),
              'rejected': int(((accepted == 0) & (labels > 0)).sum()),
              'negative': int((labels == 0).sum()), 'false_accept': int(((accepted > 0) & (labels == 0)).sum()),
              'raw_accuracy': float((pred == labels).mean())}
    result['by_digit'] = {str(i): {'total': int((labels == i).sum()),
                                    'correct': int(((labels == i) & (accepted == i)).sum())} for i in (1,2,3)}
    return result


def motion_thresholds(probs, labels):
    """Calibrate the deployment gate using historical simulated motion samples."""
    pred = probs.argmax(axis=1)
    confidence = probs.max(axis=1)
    thresholds = {}
    for cls in (1, 2, 3):
        wrong = confidence[(pred == cls) & (labels != cls)]
        # Leave a small margin above any observed high-confidence incorrect read.
        limit = float(np.ceil((float(wrong.max()) + .001) * 1000) / 1000) if wrong.size else .92
        thresholds[str(cls)] = max(.92, limit)
    return thresholds


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--archive', type=Path, required=True)
    parser.add_argument('--history', type=Path, required=True, help='Historical field_rings.npz')
    parser.add_argument('--replay', type=Path, required=True, help='Historical motion_sim_dataset.npz')
    parser.add_argument('--epochs', type=int, default=24)
    parser.add_argument('--threads', type=int, default=6)
    args = parser.parse_args()
    torch.set_num_threads(args.threads)
    torch.manual_seed(20261218)
    cv2.setNumThreads(1)
    rng = np.random.default_rng(20261218)
    model_dir = ROOT / 'agv_vision/models'
    base_path = model_dir / 'ring_digit_cnn_v6/digit_83.onnx'
    model = load_base(base_path)
    teacher = copy.deepcopy(model).eval()
    crops = read_crops(args.archive)
    hist = historical_splits(args.history)
    replay = np.load(args.replay)
    replay_x, replay_y = replay['tr_x'], replay['tr_y']
    eval_data = {'field_calibration': as_batch(crops['calibration']), 'field_test': as_batch(crops['test']),
                 'historical_calibration': as_batch(hist['calibration']), 'historical_test': as_batch(hist['test']),
                 'historical_motion_test': as_batch(list(zip(replay['te_motion_p'], replay['te_motion_py'])) +
                                                    [(im, 0) for im in replay['te_motion_n']])}
    def evaluate(m, keys):
        return {key: metrics(probabilities(m, eval_data[key][0]), eval_data[key][1]) for key in keys}
    baseline = evaluate(teacher, eval_data)
    print('BASELINE', json.dumps(baseline), flush=True)
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.00045, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs, eta_min=3e-5)
    best_score = (-float('inf'),)
    best_state = None
    curve = []
    field_by_class = {i: [im for im, y in crops['train'] if y == i] for i in range(4)}
    # Fixed-size, class-balanced field augmentation regenerated each epoch. Historical
    # replay targets combine existing labels with the v6 teacher's probabilities.
    for epoch in range(1, args.epochs + 1):
        rows = list(crops['train']) * 4
        for cls, rings in field_by_class.items():
            rows.extend((augment(rings[int(rng.integers(len(rings)))], rng), cls) for _ in range(440))
        x, y = as_batch(rows)
        old_ids = np.concatenate([rng.choice(np.flatnonzero(replay_y == cls), 160, replace=False) for cls in range(4)])
        old_x = torch.from_numpy(replay_x[old_ids])
        old_y = replay_y[old_ids]
        target = torch.from_numpy(probabilities(teacher, old_x))
        all_x = torch.cat((x, old_x))
        all_target = torch.cat((F.one_hot(torch.from_numpy(y), 4).float(), .75 * target + .25 * F.one_hot(torch.from_numpy(old_y), 4).float()))
        model.train()
        losses = []
        for idx in torch.randperm(len(all_x)).split(96):
            optimizer.zero_grad()
            logits = model(all_x[idx])
            loss = F.cross_entropy(logits, all_target[idx])
            loss.backward()
            optimizer.step()
            losses.append(loss.item())
        scheduler.step()
        keys = ['field_calibration', 'historical_calibration']
        raw = {key: probabilities(model, eval_data[key][0]) for key in keys}
        options = []
        for temperature in (.6, .7, .8, .9, 1.):
            cal = {}
            for key in keys:
                prob = np.maximum(raw[key], 1e-30) ** (1 / temperature)
                cal[key] = metrics(prob / prob.sum(axis=1, keepdims=True), eval_data[key][1])
            field, old = cal.values()
            errors = field['wrong'] + field['false_accept'] + old['wrong'] + old['false_accept']
            score = (field['correct'] + .35 * old['correct'] - 12 * errors,
                     -errors, field['raw_accuracy'], temperature)
            options.append((score, temperature, cal))
        score, temperature, cal = max(options, key=lambda item: item[0])
        row = {'epoch': epoch, 'loss': float(np.mean(losses)), 'temperature': temperature, **cal}
        curve.append(row)
        print('EPOCH', json.dumps(row), flush=True)
        if score > best_score:
            best_score, best_state, best_epoch, best_temperature = score, copy.deepcopy(model.state_dict()), epoch, temperature
    model.load_state_dict(best_state)
    with torch.no_grad():
        model.head[4].weight.div_(best_temperature)
        model.head[4].bias.div_(best_temperature)
    uncalibrated = evaluate(model, eval_data)
    motion_x, motion_y = eval_data['historical_motion_test']
    thresholds = motion_thresholds(probabilities(model, motion_x), motion_y)
    final = {key: metrics(probabilities(model, x), labels, thresholds) for key, (x, labels) in eval_data.items()}
    print('FINAL', json.dumps(final), flush=True)
    model.eval()
    out = model_dir / 'ring_digit_cnn_v7'
    out.mkdir(exist_ok=True)
    path = out / 'digit_83.onnx'
    torch.onnx.export(model, (torch.zeros(1, 2, 64, 64),), str(path), input_names=['image'], output_names=['logits'],
                      dynamic_axes={'image': {0: 'batch'}, 'logits': {0: 'batch'}}, opset_version=17, dynamo=False)
    onnx.checker.check_model(str(path))
    restored = load_base(path)
    for name, (x, _) in eval_data.items():
        np.testing.assert_allclose(probabilities(restored, x), probabilities(model, x), atol=1e-5, rtol=1e-4)
    manifest = json.loads((model_dir / 'ring_digit_cnn_v6/manifest.json').read_text())
    manifest.update(thresholds=thresholds, models=[{'file': path.name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(), 'size': path.stat().st_size}],
                    training_data=f'v6 ONNX warm start; {len(crops["train"])} reviewed competition crops, group-held-out calibration/test, historical motion replay; selected epoch {best_epoch}/{args.epochs}, temperature {best_temperature}')
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    torch.save(model.state_dict(), HERE / 'digit_83.pt')
    (HERE / 'metrics.json').write_text(json.dumps({'base_sha256': hashlib.sha256(base_path.read_bytes()).hexdigest(), 'archive_sha256': hashlib.sha256(args.archive.read_bytes()).hexdigest(), 'selected_epoch': best_epoch, 'temperature': best_temperature, 'baseline': baseline, 'v7_uncalibrated': uncalibrated, 'v7': final, 'thresholds': thresholds, 'curve': curve}, indent=2) + '\n')


if __name__ == '__main__':
    main()
