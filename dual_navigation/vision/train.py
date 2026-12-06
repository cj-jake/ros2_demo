"""Render independent scenes, fit the two local classifiers, export and evaluate."""

import argparse
import json
from pathlib import Path
import tempfile

import numpy as np

from .evaluate import FIXTURE, evaluate
from .local import WEIGHTS, components, pixel_features, region_features
from .scenes import render_scenes


def split_scenes(count, seed):
    if count < 24:
        raise ValueError("at least 24 scenes required for all eight scene types")
    rng = np.random.default_rng(seed)
    train, test = [], []
    for kind in range(8):
        ids = rng.permutation(np.arange(kind, count, 8)).tolist()
        boundary = max(1, round(len(ids) * .2))
        test.extend(ids[:boundary])
        train.extend(ids[boundary:])
    return sorted(train), sorted(test)


def fit_pixels(frames, rng):
    features, labels = [], []
    for _, _, rgb, blue, _, _ in frames:
        for label in (False, True):
            pool = np.flatnonzero(blue == label)
            if pool.size:
                indices = rng.choice(pool, min(pool.size, 96), replace=False)
                if not label:
                    # Sample difficult distractor pixels too. Uniform background
                    # sampling is dominated by the large tabletop.
                    colors = rgb.reshape(-1, 3)[pool].astype(float)
                    excess = colors[:, 2] - np.maximum(colors[:, 0], colors[:, 1])
                    hard = pool[excess > 0]
                    if hard.size:
                        indices = np.concatenate((indices, rng.choice(hard, min(hard.size, 96), replace=False)))
                features.append(pixel_features(rgb.reshape(-1, 3)[indices]))
                labels.extend([label] * len(indices))
    x = np.concatenate(features).astype(float)
    y = np.array(labels)
    # Penalized logistic regression by Newton steps; no ML runtime needed.
    weights = np.zeros(x.shape[1])
    reg = np.eye(x.shape[1]) * .4
    for _ in range(30):
        prob = 1 / (1 + np.exp(-np.clip(x @ weights, -35, 35)))
        curvature = (x.T * (prob * (1-prob))) @ x + reg
        step = np.linalg.solve(curvature, x.T @ (prob-y) + reg @ weights)
        weights -= step
        if np.max(np.abs(step)) < 1e-6:
            break
    return weights


def fit_tree(x, y, depth=0):
    """CART: choose splits that minimize sample-weighted Gini impurity."""
    order = np.argsort(x, axis=0)
    best = None
    n = len(y)
    if depth < 4 and n >= 8 and np.any(y != y[0]):
        sizes = np.arange(1, n)
        for feature, idx in enumerate(order.T):
            values = x[idx, feature]
            positives = np.cumsum(y[idx])[:-1]
            others = y.sum() - positives
            loss = positives*(1-positives/sizes) + others*(1-others/(n-sizes))
            valid = (values[:-1] != values[1:]) & (sizes >= 3) & (n-sizes >= 3)
            if np.any(valid):
                i = np.argmin(np.where(valid, loss, np.inf))
                candidate = (loss[i], feature, (values[i]+values[i+1])/2)
                if best is None or candidate < best:
                    best = candidate
    if best is None:
        return bool(np.mean(y) > .5)
    _, feature, threshold = best
    left = x[:, feature] <= threshold
    return [feature, float(threshold), fit_tree(x[left], y[left], depth+1),
            fit_tree(x[~left], y[~left], depth+1)]


def fit_regions(frames, weights):
    descriptors, labels = [], []
    for _, _, rgb, _, boxes, _ in frames:
        for runs in components(pixel_features(rgb) @ weights.astype(np.float32) > 0):
            area = sum(b-a for _, a, b in runs)
            if area < 12 or len(runs) < 3:
                continue
            overlap = sum(np.count_nonzero(boxes[y, a:b]) for y, a, b in runs)
            features = region_features(rgb, runs)
            # Also train on a flat-shaded version of each silhouette.
            descriptors.extend([features, [*features[:-1], 1.]])
            labels.extend([overlap / area > .75] * 2)
    return fit_tree(np.array(descriptors), np.array(labels))


def train(args):
    import mujoco
    train_ids, held_out = split_scenes(args.scenes, args.seed)
    frames = list(render_scenes(train_ids, args.seed, args.views))
    weights = fit_pixels(frames, np.random.default_rng(args.seed))
    model = {
        "format": "tabletop-segmenter-v1", "prompt": "blue box",
        "pixel_weights": weights.tolist(), "region_tree": fit_regions(frames, weights),
        "training": {"seed": args.seed, "views_per_scene": args.views,
                     "train_scene_ids": train_ids, "held_out_scene_ids": held_out,
                     "resolution_hw": [120, 160], "numpy": np.__version__,
                     "mujoco": mujoco.__version__},
    }
    del frames
    test = list(render_scenes(held_out, args.seed, args.views))
    rgb = np.stack([frame[2] for frame in test])
    mask = np.stack([frame[5] for frame in test])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.fixture.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as folder:
        path = Path(folder) / "model.json"
        path.write_text(json.dumps(model))
        model["metrics"] = evaluate(rgb, mask, path)
        path.write_text(json.dumps(model, indent=2) + "\n")
        with tempfile.NamedTemporaryFile(dir=args.fixture.parent, suffix=".npz",
                                         delete=False) as fixture:
            np.savez_compressed(fixture, rgb=rgb, mask=mask,
                                scene_id=[f[0] for f in test], view=[f[1] for f in test])
        Path(fixture.name).replace(args.fixture)
        path.replace(args.output)
    return model["metrics"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scenes", type=int, default=320)
    p.add_argument("--views", type=int, default=2)
    p.add_argument("--seed", type=int, default=2741)
    p.add_argument("--output", type=Path, default=WEIGHTS)
    p.add_argument("--fixture", type=Path, default=FIXTURE)
    args = p.parse_args()
    if args.views < 1 or args.scenes < 24 or args.seed < 0:
        p.error("need --views >= 1, --scenes >= 24, and --seed >= 0")
    if args.output.suffix != ".json" or args.fixture.suffix != ".npz":
        p.error("use .json for the model and .npz for the fixture")
    print(json.dumps(train(args), indent=2))


if __name__ == "__main__":
    main()
