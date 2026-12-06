"""2-D lidar occupancy mapping and footprint-aware planning (metres, radians)."""

import heapq
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass
class GridMap:
    xmin: float
    ymin: float
    resolution: float
    evidence: np.ndarray

    @classmethod
    def empty(cls, xmin, ymin, width_m, height_m, resolution):
        if not all(map(math.isfinite, (xmin, ymin, width_m, height_m, resolution))):
            raise ValueError("non-finite map dimensions")
        if min(width_m, height_m, resolution) <= 0:
            raise ValueError("map dimensions must be positive")
        shape = (math.ceil(height_m / resolution), math.ceil(width_m / resolution))
        return cls(xmin, ymin, resolution, np.zeros(shape, dtype=np.int16))

    def observe(self, pose, ranges, angle_min, angle_increment, range_max):
        """Fuse one scan at the lidar pose; +inf means no return up to range_max."""
        x, y, yaw = pose
        distances = np.asarray(ranges, dtype=float)
        if distances.ndim != 1 or not all(map(math.isfinite, (*pose, angle_min, angle_increment, range_max))) or range_max <= 0:
            raise ValueError("invalid scan geometry")
        valid = (distances > 0) & ~np.isnan(distances)
        angles = yaw + angle_min + angle_increment * np.flatnonzero(valid)
        distances = distances[valid]
        if not distances.size:
            return
        hit = distances < range_max
        lengths = np.minimum(distances, range_max)
        dx, dy = np.cos(angles), np.sin(angles)
        height, width = self.evidence.shape

        def indices(xs, ys):
            cols = np.floor((xs - self.xmin) / self.resolution).astype(int)
            rows = np.floor((ys - self.ymin) / self.resolution).astype(int)
            inside = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
            return np.unique(rows[inside] * width + cols[inside])

        # Clip sampling to the farthest corner. Very large max ranges must not
        # allocate a grid of samples extending far beyond the map.
        far_x = max(abs(x - self.xmin), abs(x - self.xmin - width * self.resolution))
        far_y = max(abs(y - self.ymin), abs(y - self.ymin - height * self.resolution))
        limit = min(float(lengths.max()), math.hypot(far_x, far_y))
        steps = np.arange(0, limit, self.resolution * 0.45)
        radii = np.minimum(steps[None, :], lengths[:, None])
        free_cells = indices(x + dx[:, None] * radii, y + dy[:, None] * radii)
        endpoints_x = x + dx * lengths
        endpoints_y = y + dy * lengths
        free_ends = indices(endpoints_x[~hit], endpoints_y[~hit])
        hits = indices(endpoints_x[hit], endpoints_y[hit])
        free = np.setdiff1d(np.union1d(free_cells, free_ends), hits)
        flat = self.evidence.reshape(-1)
        flat[free] = np.maximum(-12, flat[free] - 1)
        flat[hits] = np.minimum(12, flat[hits] + 4)

    def occupancy(self):
        return np.where(self.evidence > 0, 100, np.where(self.evidence < 0, 0, -1)).astype(np.int8)

    def _blocked(self, radius, allow_unknown):
        if not math.isfinite(radius) or radius < 0:
            raise ValueError("invalid footprint radius")
        blocked = self.evidence > 0 if allow_unknown else self.evidence >= 0
        n = math.ceil(radius / self.resolution)
        if n == 0:
            return blocked
        h, w = blocked.shape
        if radius * 2 > min(h, w) * self.resolution:
            return np.ones_like(blocked)
        padded = np.pad(blocked, n, constant_values=True)
        inflated = blocked.copy()
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                # Distance from this cell centre to the nearest point of the
                # occupied cell, rather than just the distance between centres.
                gap = math.hypot(max(abs(dr) - 0.5, 0), max(abs(dc) - 0.5, 0))
                if gap * self.resolution <= radius:
                    inflated |= padded[n+dr:n+dr+h, n+dc:n+dc+w]
        return inflated

    def plan(self, start, goal, radius=0.0, allow_unknown=False):
        """A* on 8-connected cells. No diagonal corner cutting. Returns world xy."""
        blocked = self._blocked(radius, allow_unknown)
        h, w = blocked.shape

        def cell(point):
            x, y = point
            c = math.floor((x - self.xmin) / self.resolution)
            r = math.floor((y - self.ymin) / self.resolution)
            if not (0 <= r < h and 0 <= c < w) or blocked[r, c]:
                raise ValueError(f"waypoint {point} outside traversable space")
            return r, c

        first, last = cell(start), cell(goal)
        if first == last:
            return [tuple(start), tuple(goal)] if tuple(start) != tuple(goal) else [tuple(start)]
        queue = [(math.dist(first, last), 0.0, first)]
        parent = {}
        costs = {first: 0.0}
        while queue:
            _, cost, here = heapq.heappop(queue)
            if here == last:
                break
            if cost > costs[here]:
                continue
            r, c = here
            for dr, dc in ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nr, nc = r + dr, c + dc
                if not (0 <= nr < h and 0 <= nc < w) or blocked[nr, nc]:
                    continue
                diagonal = bool(dr and dc)
                if diagonal and (blocked[nr, c] or blocked[r, nc]):
                    continue
                nxt = nr, nc
                candidate = cost + (math.sqrt(2) if diagonal else 1.0)
                if candidate < costs.get(nxt, math.inf):
                    costs[nxt] = candidate
                    parent[nxt] = here
                    heapq.heappush(queue, (candidate + math.dist(nxt, last), candidate, nxt))
        else:
            raise ValueError("no traversable path")
        route = [last]
        while route[-1] != first:
            route.append(parent[route[-1]])
        points = [(self.xmin + (c + 0.5) * self.resolution, self.ymin + (r + 0.5) * self.resolution)
                  for r, c in reversed(route)]
        points[0], points[-1] = tuple(start), tuple(goal)
        return points

    def save(self, path):
        """Write a Nav2 trinary PGM/YAML pair; JSON metadata is valid YAML."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        image = path.with_suffix(".pgm")
        h, w = self.evidence.shape
        pixels = np.where(self.evidence > 0, 0, np.where(self.evidence < 0, 254, 205))
        image.write_bytes(f"P5\n{w} {h}\n255\n".encode() + np.flipud(pixels).astype(np.uint8).tobytes())
        metadata = dict(image=image.name, mode="trinary", resolution=self.resolution,
                        origin=[self.xmin, self.ymin, 0.0], negate=0, occupied_thresh=0.65, free_thresh=0.196)
        path.with_suffix(".yaml").write_text(json.dumps(metadata, indent=2) + "\n")

    @classmethod
    def load(cls, path):
        """Reload a map written by save()."""
        path = Path(path).with_suffix(".yaml")
        meta = json.loads(path.read_text())
        magic, size, maximum, body = (path.parent / meta["image"]).read_bytes().split(b"\n", 3)
        if magic != b"P5" or maximum != b"255":
            raise ValueError("expected a binary 8-bit PGM")
        width, height = map(int, size.split())
        pixels = np.flipud(np.frombuffer(body, dtype=np.uint8).reshape(height, width))
        evidence = np.where(pixels == 0, 4, np.where(pixels == 254, -1, 0)).astype(np.int16)
        return cls(*meta["origin"][:2], meta["resolution"], evidence)
