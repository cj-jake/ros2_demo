"""Portable policy: front camera depth and base-frame goal -> candidate velocity."""

import math
from pathlib import Path

import numpy as np

WEIGHTS = Path(__file__).with_name("depth_policy.txt")
LOCAL_WEIGHTS = Path(__file__).with_name("local_goal_policy.txt")
ROWS = (9, 15, 21)
COLS = (4, 9, 14, 19, 24, 29, 34, 39, 44)
INPUTS = len(ROWS) * len(COLS) + 6
HIDDEN = 64
SPEED, TURN = .4, 1.4


def features(depth, goal):
    frame = np.asarray(depth, dtype=np.float32)
    target = np.asarray(goal, dtype=np.float32)
    if (frame.ndim != 2 or min(frame.shape) < 8 or target.shape != (3,)
            or not np.isfinite(target).all()):
        raise ValueError("expected a depth image and a finite (forward, left, heading) goal")
    rows = np.asarray(ROWS) * frame.shape[0] // 32
    cols = np.asarray(COLS) * frame.shape[1] // 48
    ranges = frame[np.ix_(rows, cols)]
    valid = np.isfinite(ranges) & (ranges > 0)
    if np.count_nonzero(valid) < ranges.size * .7:
        raise ValueError("navigation camera has insufficient valid depth")
    ranges = np.where(valid, np.clip(ranges, .12, 3.), .12)
    x, y, heading = target.tolist()
    d = math.hypot(x, y)
    return np.r_[(1. / ranges - .33333333).ravel() / 3,
                 np.clip(x, -3., 3.) / 3, np.clip(y, -3., 3.) / 3,
                 min(d, 3.) / 3, math.sin(heading), math.cos(heading), min(1., d * 4)]


class Policy:
    def __init__(self, w1, b1, w2, b2):
        self.w1, self.b1, self.w2, self.b2 = w1, b1, w2, b2

    @classmethod
    def load(cls, path=WEIGHTS):
        with open(path, encoding="ascii") as file:
            if file.readline().strip() != f"depth-policy-v1 {INPUTS} {HIDDEN}":
                raise ValueError("unknown navigation checkpoint format")
            weights = np.fromstring(file.read(), dtype=np.float64, sep=" ")
        split = INPUTS * HIDDEN
        if weights.size != split + HIDDEN + 2 * HIDDEN + 2 or not np.isfinite(weights).all():
            raise ValueError("invalid navigation checkpoint weight count or value")
        return cls(weights[:split].reshape(INPUTS, HIDDEN), weights[split:split+HIDDEN],
                   weights[split+HIDDEN:-2].reshape(HIDDEN, 2), weights[-2:])

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        weights = np.concatenate([a.ravel() for a in (self.w1, self.b1, self.w2, self.b2)])
        with path.open("w", encoding="ascii") as file:
            file.write(f"depth-policy-v1 {INPUTS} {HIDDEN}\n")
            np.savetxt(file, weights, fmt="%.10g")

    def predict(self, batch):
        return np.tanh(batch @ self.w1 + self.b1) @ self.w2 + self.b2

    def command(self, depth, goal):
        v, w = self.predict(features(depth, goal))
        # Limit the permitted forward speed during the terminal approach.
        limit = min(SPEED, 1.45 * math.hypot(*goal[:2]))
        return float(np.clip(v * SPEED, 0, limit)), float(np.clip(w * TURN, -TURN, TURN))
