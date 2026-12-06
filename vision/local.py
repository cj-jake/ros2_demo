"""RGB pixel classifier followed by a trained silhouette/appearance classifier."""

from functools import lru_cache
import json
from pathlib import Path

import numpy as np

WEIGHTS = Path(__file__).with_name("tabletop.json")


def pixel_features(rgb):
    x = rgb.astype(np.float32) / 255
    chroma = x / np.maximum(x.sum(axis=-1, keepdims=True), 0.04)
    return np.concatenate((chroma[..., :2], x, np.ones_like(x[..., :1])), axis=-1)


def components(mask):
    """Connected foreground runs, using 4-neighbour adjacency between rows."""
    parent = []
    records = []

    def root(i):
        while i != parent[i]:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    padded = np.pad(mask, ((0, 0), (1, 1)))
    ys, xs = np.nonzero(padded[:, 1:] != padded[:, :-1])
    previous = []
    current = []
    last_y = -2
    for y, start, end in zip(ys[::2], xs[::2], xs[1::2]):
        if y != last_y:
            previous = current if y == last_y + 1 else []
            current = []
            cursor = 0
            last_y = y
        idx = len(parent)
        parent.append(idx)
        while cursor < len(previous) and previous[cursor][1] <= start:
            cursor += 1
        j = cursor
        while j < len(previous) and previous[j][0] < end:
            parent[root(previous[j][2])] = idx
            j += 1
        current.append((start, end, idx))
        records.append((int(y), int(start), int(end)))
    groups = {}
    for i, run in enumerate(records):
        groups.setdefault(root(i), []).append(run)
    yield from groups.values()


def cross(a, b, c):
    return (b[0]-a[0]) * (c[1]-a[1]) - (b[1]-a[1]) * (c[0]-a[0])


def hull(points):
    def half(points):
        chain = []
        for p in points:
            while len(chain) > 1 and cross(chain[-2], chain[-1], p) <= 0:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    points = sorted(set(points))
    return half(points) + half(reversed(points))


def region_features(rgb, runs):
    """A projected cuboid has at most six silhouette edges and flat faces."""
    points = []
    colors = []
    for y, a, b in runs:
        points.extend(((a, y), (a, y+1), (b, y), (b, y+1)))
        colors.append(rgb[y, a:b, 2])
    polygon = hull(points)
    area = sum(p[0]*q[1] - p[1]*q[0] for p, q in zip(polygon, polygon[1:]+polygon[:1])) / 2
    remaining = area
    ratios = []
    for vertices in (6, 4):
        while len(polygon) > vertices:
            costs = [cross(polygon[i-1], p, polygon[(i+1) % len(polygon)])
                     for i, p in enumerate(polygon)]
            i = costs.index(min(costs))
            remaining -= costs[i] / 2
            polygon.pop(i)
        ratios.append(remaining / area)
    blue = np.concatenate(colors)
    counts = np.bincount(blue // 4, minlength=64)
    return [*ratios, len(blue) / area, counts.max() / len(blue)]


@lru_cache(maxsize=8)
def _load(path, modified):
    model = json.loads(path.read_text())
    if model["format"] != "tabletop-segmenter-v1":
        raise ValueError(f"Unsupported vision model: {path}")
    return model


def load(path):
    path = Path(path).resolve()
    return _load(path, path.stat().st_mtime_ns)


def predict(rgb, model):
    weights = np.asarray(model["pixel_weights"], dtype=np.float32)
    blue = ((pixel_features(rgb) @ weights) > 0) & (rgb[..., 2] > np.maximum(rgb[..., 0], rgb[..., 1]))
    mask = np.zeros(rgb.shape[:2], dtype=bool)
    chosen = None
    for runs in components(blue):
        size = sum(b-a for _, a, b in runs)
        if size < max(12, mask.size * .0004) or size > mask.size * .75 or len(runs) < 3:
            continue
        features = region_features(rgb, runs)
        node = model["region_tree"]
        while isinstance(node, list):
            feature, threshold, left, right = node
            node = left if features[feature] <= threshold else right
        if node:
            if chosen is not None:
                return mask
            chosen = runs
    if chosen:
        for y, a, b in chosen:
            mask[y, a:b] = True
    return mask
