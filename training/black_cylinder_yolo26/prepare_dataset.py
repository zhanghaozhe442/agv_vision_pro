"""Convert reviewed thumbnail seeds into YOLO boxes using local foreground segmentation."""

from collections import Counter
import json
from pathlib import Path
import shutil

import cv2
import numpy as np
from PIL import Image, ImageDraw


WORK = Path(__file__).resolve().parent
CAPTURES = Path('/home/zhanghaozhe/agv_vision/captures')
FIRST = 'usb_20261206_231553_924.jpg'
LAST = 'usb_20261206_232333_910.jpg'
# Assign whole time ranges to evaluation instead of randomly splitting adjacent frames.
VAL = set(range(23, 30)) | set(range(48, 59))
TEST = set(range(17, 23)) | set(range(90, 94)) | set(range(112, 119))


def thumbnail_to_image(box, width, shape):
    h, w = shape[:2]
    if width == 178:
        # Overview contact sheets used a centered crop to 178×132.
        scale = max(178 / w, 132 / h)
        return tuple(round((v + pad) / scale) for v, pad in zip(box, ((w*scale-178)/2, (h*scale-132)/2)*2))
    sx, sy = w / width, h / (width * 0.75)
    return tuple(round(v * s) for v, s in zip(box, (sx, sy, sx, sy)))


def refine_box(img, seed):
    x1, y1, x2, y2 = seed
    w, h = x2 - x1, y2 - y1
    px, py = max(5, round(w * .40)), max(5, round(h * .20))
    left, top = max(0, x1-px), max(0, y1-py)
    right, bottom = min(img.shape[1], x2+px), min(img.shape[0], y2+py)
    area = img[top:bottom, left:right]
    if min(w, h) < 5 or min(area.shape[:2]) < 9:
        return seed, 'seed'
    x, y = x1-left, y1-top
    mask = np.full(area.shape[:2], cv2.GC_PR_BGD, np.uint8)
    mask[y:y+h, x:x+w] = cv2.GC_PR_FGD
    core_x = slice(x + w//3, x + w - w//3)
    core_y = slice(y + h//4, y + h - h//4)
    gray = cv2.cvtColor(area, cv2.COLOR_BGR2GRAY)
    core_gray = gray[core_y, core_x]
    strong_fg = core_gray <= np.percentile(core_gray, 75)
    mask[core_y, core_x][strong_fg] = cv2.GC_FGD
    mask[[0, -1], :] = cv2.GC_BGD
    mask[:, [0, -1]] = cv2.GC_BGD
    try:
        cv2.grabCut(area, mask, None, np.zeros((1, 65)), np.zeros((1, 65)), 3, cv2.GC_INIT_WITH_MASK)
    except cv2.error:
        return seed, 'seed'
    binary = ((mask == cv2.GC_FGD) | (mask == cv2.GC_PR_FGD)).astype(np.uint8)
    _, components, stats, _ = cv2.connectedComponentsWithStats(binary)
    overlap = Counter(components[core_y, core_x][strong_fg].tolist())
    overlap.pop(0, None)
    if not overlap:
        return seed, 'seed'
    component, _ = overlap.most_common(1)[0]
    bx, by, bw, bh, pixels = stats[component]
    if not (.65 * w <= bw <= 1.40 * w and .65 * h <= bh <= 1.30 * h
            and pixels >= bw * bh * .50):
        return seed, 'seed'
    # Expand a pixel to retain dim edge pixels and small rounding differences.
    return (max(0, int(left+bx-1)), max(0, int(top+by-1)),
            min(img.shape[1], int(left+bx+bw+1)), min(img.shape[0], int(top+by+bh+1))), 'grabcut'


def draw_review(records):
    qa = WORK / 'label_review'
    qa.mkdir(exist_ok=True)
    for offset in range(0, len(records), 24):
        batch = records[offset:offset+24]
        mosaic = Image.new('RGB', (1080, 161*((len(batch)+5)//6)), '#122035')
        draw = ImageDraw.Draw(mosaic)
        for i, (p, row) in enumerate(batch):
            left, top = i % 6 * 180, i // 6 * 161
            with Image.open(p) as src:
                img = src.resize((178, 134))
            mosaic.paste(img, (left, top))
            for x1, y1, x2, y2 in row['boxes']:
                draw.rectangle((left+x1*178/640, top+y1*134/480, left+x2*178/640, top+y2*134/480),
                               outline='#54ff94', width=1)
            draw.text((left+5, top+136), f"{row['index']:03d} {row['split']} | {len(row['boxes'])}", fill='white')
        mosaic.save(qa / f'labels_{offset+1:03d}.jpg', quality=90)
    crops = [(p, r['index'], box) for p, r in records for box in r['boxes']]
    for offset in range(0, len(crops), 40):
        batch = crops[offset:offset+40]
        mosaic = Image.new('RGB', (1056, 131*((len(batch)+7)//8)), '#122035')
        draw = ImageDraw.Draw(mosaic)
        for i,(p,index,box) in enumerate(batch):
            l,t,r,b = box; pad = max(5,round((b-t)*.25)); x,y=i%8*132,i//8*131
            with Image.open(p) as src:
                l0,t0=max(0,l-pad),max(0,t-pad)
                part=src.crop((l0,t0,min(640,r+pad),min(480,b+pad)))
                sx=min(126/part.width,112/part.height)
                size=tuple(round(dim*sx) for dim in part.size)
                ox=x+(132-size[0])//2; oy=y+(113-size[1])//2
                mosaic.paste(part.resize(size), (ox,oy))
                draw.rectangle([ox+(l-l0)*sx,oy+(t-t0)*sx,ox+(r-l0)*sx,oy+(b-t0)*sx], outline='#54ff94')
            draw.text((x+3,y+114),f'{index:03d} {r-l}×{b-t}',fill='white')
        mosaic.save(qa / f'crops_{offset+1:03d}.jpg',quality=92)


def main():
    files = sorted(p for p in CAPTURES.glob('usb_20261206_23*.jpg') if FIRST <= p.name <= LAST)
    if len(files) != 118:
        raise ValueError(f'Expected 118 captures, found {len(files)}')
    for mode in ('train', 'val', 'test'):
        for kind in ('images', 'labels'):
            (WORK / 'dataset' / kind / mode).mkdir(parents=True, exist_ok=True)
    patches_path = WORK / 'box_overrides.json'
    patches = json.loads(patches_path.read_text()) if patches_path.exists() else {}
    records = []
    for line in (WORK / 'seed_boxes.tsv').read_text().splitlines():
        if not line.strip() or line.startswith('#'):
            continue
        header, *coords = line.split(';')
        index, width = map(int, header.split())
        path = files[index-1]
        image = cv2.imread(str(path))
        if image is None or image.shape[:2] != (480,640):
            raise ValueError(f'Unreadable or wrong capture size: {path}')
        if str(index) in patches:
            boxes = [tuple(b) for b in patches[str(index)]]
            methods = ['reviewed'] * len(boxes)
        else:
            boxes, methods = [], []
            for item in coords:
                seed = thumbnail_to_image(tuple(map(int,item.split())), width, image.shape)
                box, method = refine_box(image, seed)
                boxes.append(box)
                methods.append(method)
        split = 'val' if index in VAL else 'test' if index in TEST else 'train'
        lines = []
        for l,t,r,b in boxes:
            if not 0 <= l < r <= 640 or not 0 <= t < b <= 480:
                raise ValueError(f'Invalid box in {path.name}: {l,t,r,b}')
            coords_out = ((l+r)/1280, (t+b)/960, (r-l)/640, (b-t)/480)
            lines.append('0 ' + ' '.join(f'{f:.7f}' for f in coords_out))
        shutil.copy2(path, WORK / 'dataset' / 'images' / split / path.name)
        (WORK / 'dataset' / 'labels' / split / (path.stem+'.txt')).write_text('\n'.join(lines)+'\n')
        records.append((path, dict(index=index, photo=path.name, split=split, boxes=boxes, label_source=methods)))
    if len(records) != len(files) or len({r['index'] for _,r in records}) != len(files):
        raise ValueError('Capture index coverage is incomplete or duplicated')
    (WORK / 'dataset' / 'data.yaml').write_text(
        f'path: {WORK / "dataset"}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n  0: black_cylinder\n')
    (WORK / 'annotations.json').write_text(json.dumps([r for _,r in records],indent=2)+'\n')
    draw_review(records)
    print('images per split:', dict(Counter(r['split'] for _,r in records)))
    print('boxes per split:', {m:sum(len(r['boxes']) for _,r in records if r['split']==m) for m in ('train','val','test')})
    print('image counts by number of boxes:', dict(Counter(len(r['boxes']) for _,r in records)))
    print('sources:', dict(Counter(method for _,r in records for method in r['label_source'])))


if __name__ == '__main__':
    cv2.setNumThreads(2)
    main()
