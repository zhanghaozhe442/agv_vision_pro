"""比赛任务码抗反光匹配。仅支持 25×25、M 纠错、字节编码，支持八种掩码。"""
from functools import lru_cache
from itertools import permutations
from pathlib import Path

import cv2
import numpy as np


@lru_cache(maxsize=1)
def _templates():
    with np.load(Path(__file__).with_name('task_qr_basis.npz')) as basis:
        masks, delta = basis['masks'], basis['delta']
    positions = [''.join(p) for p in permutations('123')]
    codes = ['+'.join((first, a, ''.join(second), b))
             for first in map(''.join, permutations('123456', 3))
             for a in positions for second in permutations(first) for b in positions]
    digits = np.frombuffer(''.join(codes).replace('+', '').encode(), np.uint8).reshape(-1, 12)
    variable = delta.any(axis=0)
    # 仅缓存随数字变化的网格，掩码和公共结构在匹配时单独核对。
    signs = np.ones((len(codes), int(variable.sum())), np.int8)
    for i, change in enumerate(delta[:, variable]):
        rows = (digits[:, i // 3] & (1 << (i % 3))) != 0
        signs[np.ix_(rows, change)] *= -1
    return codes, signs, variable, np.where(masks, -1, 1).astype(np.int8)


def preload_templates():
    """在等待到位之前构建缓存，同一进程内重复调用直接复用。"""
    _templates()


def _quads(gray):
    # 多尺度闭运算连接码内黑块。保留原图用于采样，避免闭运算覆盖数据。
    # 低曝光时纸面可能比固定阈值 55 还暗。用中位数排除少量强反光的影响。
    median = float(np.median(gray[::8, ::8]))
    adaptive = int(np.clip(median * .45, 12, 55))
    kernel = int(np.clip(round(max(gray.shape) / 95), 7, 25)) | 1
    passes = [(adaptive, kernel), (adaptive, 7), (adaptive, 23), (55, 7), (105, 7),
              (55, 15), (130, 15), (170, 23)]
    for threshold, size in dict.fromkeys(passes):
        dark = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY_INV)[1]
        closed = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((size, size), np.uint8))
        contours = cv2.findContours(closed, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[-2]
        for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:16]:
            if cv2.contourArea(contour) < 65 ** 2:
                break
            hull = cv2.convexHull(contour)
            quad = cv2.approxPolyDP(hull, 0.035 * cv2.arcLength(hull, True), True)
            if len(quad) != 4:
                continue
            points = quad.reshape(4, 2).astype(np.float32)
            sides = np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1)
            if sides.min() < 62 or sides.max() > 1.6 * sides.min():
                continue
            yield points


def _sample(gray, points):
    size = np.linalg.norm(points[0] - points[1])
    # 轮廓落在外缘像素中心，略向外扩展到模块边界。
    points = points + (points - points.mean(axis=0)) * (2.5 / size)
    dst = np.float32([[0, 0], [250, 0], [250, 250], [0, 250]]) - 0.5
    image = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(points, dst), (250, 250))
    cells = image.reshape(25, 10, 25, 10)[:, 2:8, :, 2:8].mean(axis=(1, 3))
    black, white = np.percentile(cells, [20, 75])
    if white - black < 22:
        return None
    # 正值表示白，负值表示黑。灰度不确定或明显比纸面更亮的格子降低权重。
    level = (cells - black) / (white - black)
    return (np.clip((level - .5) * 2.5, -1, 1) * np.clip((1.55-level)*3, 0, 1)).astype('f')


def _match(weights):
    codes, signs, variable, masks = _templates()
    fixed = ~variable
    views = np.stack([np.rot90(weights, k) for k in range(4)])
    support = np.abs(views[:, fixed]).sum(axis=1)
    scores = np.einsum('ij,kj->ik', views[:, fixed], masks[:, fixed]) / np.maximum(support[:, None], 1)
    view, mask = np.unravel_index(scores.argmax(), scores.shape)
    if support[view] < 260 or scores[view, mask] < .78:
        return None
    evidence = views[view][variable] * masks[mask][variable]
    total = np.abs(evidence).sum()
    if total < 85:
        return None
    ranked = np.einsum('ij,j->i', signs, evidence) / total
    runner, best = np.argpartition(ranked, -2)[-2:]
    # 相关系数 0.70 对应 85% 加权一致率。第二名太接近时放弃。
    if ranked[best] < .70 or ranked[best] - ranked[runner] < .16:
        return None
    return codes[best]


def match_task_qr(gray):
    # 大图先在缩小的画面上搜索，避免高分辨率下模块间隙过大。
    # 若远处小码缩放后细节不足，继续用原图。
    if max(gray.shape) > 1000:
        scale = 960 / max(gray.shape)
        small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        result = _search(small)
        if result:
            return result
    return _search(gray)


def _search(gray):
    for points in _quads(gray):
        weights = _sample(gray, points)
        if weights is not None:
            code = _match(weights)
            if code:
                return code
    return None
