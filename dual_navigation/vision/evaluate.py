"""Replay a frozen held-out evaluation fixture without MuJoCo or graphics."""

import argparse
import json
from pathlib import Path

import numpy as np

from . import detect

FIXTURE = Path(__file__).with_name("held_out.npz")


def evaluate(images, masks, model="local"):
    """Positive image IoU includes misses (IoU=0); negatives scored separately."""
    ious = []
    negative_correct = []
    tp = fp = fn = 0
    for rgb, expected in zip(images, masks, strict=True):
        result = detect(rgb, "blue box", model)
        overlap = np.count_nonzero(result & expected)
        extra = np.count_nonzero(result & ~expected)
        missed = np.count_nonzero(~result & expected)
        tp += overlap
        fp += extra
        fn += missed
        if expected.any():
            ious.append(overlap / (overlap + extra + missed))
        else:
            negative_correct.append(not result.any())
    return {
        "positive_frames": len(ious), "negative_frames": len(negative_correct),
        "mean_positive_iou": float(np.mean(ious)) if ious else None,
        "negative_rejection_rate": float(np.mean(negative_correct)) if negative_correct else None,
        "pixel_precision": tp / (tp + fp) if tp + fp else None,
        "pixel_recall": tp / (tp + fn) if tp + fn else None,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--fixture", type=Path, default=FIXTURE)
    p.add_argument("--model", default="local")
    args = p.parse_args()
    with np.load(args.fixture, allow_pickle=False) as f:
        print(json.dumps(evaluate(f["rgb"], f["mask"], args.model), indent=2))


if __name__ == "__main__":
    main()
