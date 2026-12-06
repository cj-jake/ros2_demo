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

    def _cell(self, point):
        x, y = point
        return (math.floor((y - self.ymin) / self.resolution),
                math.floor((x - self.xmin) / self.resolution))

    def _center(self, cell):
        row, col = cell
        return (self.xmin + (col + .5) * self.resolution,
                self.ymin + (row + .5) * self.resolution)

    def plan(self, start, goal, radius=0.0, allow_unknown=False):
        """A* on 8-connected cells. No diagonal corner cutting. Returns world xy."""
        return self._plan(start, goal, self._blocked(radius, allow_unknown))

    def plan_observed(self, start, goal, radius):
        """Plan through observed free centers with clearance from obstacles."""
        return self._plan(start, goal, self.frontier_blocked(radius))

    def _plan(self, start, goal, blocked):
        h, w = blocked.shape

        def cell(point):
            r, c = self._cell(point)
            if not (0 <= r < h and 0 <= c < w) or blocked[r, c]:
                raise ValueError(f"waypoint {point} outside traversable space")
            return r, c

        first, last = cell(start), cell(goal)
        if first == last:
            return [tuple(start), tuple(goal)] if tuple(start) != tuple(goal) else [tuple(start)]
        route = self._search(blocked, first, lambda node: node == last,
                             lambda node: math.dist(node, last))
        if route is None:
            raise ValueError("no traversable path")
        points = [self._center(node) for node in route]
        points[0], points[-1] = tuple(start), tuple(goal)
        return points

    def frontier_route(self, start, radius=0.0, min_distance=0.0):
        """Find the nearest reachable free cell next to unknown space, or None.

        Path centers stay in known free space with clearance from observed
        obstacles. The runtime still checks for unseen obstacles.
        """
        blocked = self.frontier_blocked(radius)
        height, width = blocked.shape
        row, col = first = self._cell(start)
        if not (0 <= row < height and 0 <= col < width) or blocked[first]:
            return None
        unknown = self.evidence == 0
        adjacent = np.zeros_like(unknown)
        adjacent[1:] |= unknown[:-1]
        adjacent[:-1] |= unknown[1:]
        adjacent[:, 1:] |= unknown[:, :-1]
        adjacent[:, :-1] |= unknown[:, 1:]

        def is_frontier(node):
            return (node != first and adjacent[node]
                    and math.dist(start, self._center(node)) >= min_distance)

        route = self._search(blocked, first, is_frontier, lambda _: 0.0)
        if route is None:
            return None
        return [tuple(start), *(self._center(node) for node in route[1:])]

    def frontier_blocked(self, radius):
        """Block unknown centers and leave clearance around observed obstacles."""
        return self._blocked(radius, allow_unknown=True) | (self.evidence >= 0)

    def frontier_route_is_clear(self, route, blocked):
        """Check consecutive route cells against a current frontier mask."""
        cells = [self._cell(point) for point in route]
        h, w = blocked.shape
        if any(not (0 <= r < h and 0 <= c < w) or blocked[r, c] for r, c in cells):
            return False
        return not any(
            blocked[r, nc] or blocked[nr, c]
            for (r, c), (nr, nc) in zip(cells, cells[1:])
            if r != nr and c != nc
        )

    @staticmethod
    def _search(blocked, first, is_goal, estimate):
        h, w = blocked.shape
        queue = [(estimate(first), 0.0, first)]
        parent = {}
        costs = {first: 0.0}
        while queue:
            _, cost, here = heapq.heappop(queue)
            if cost > costs[here]:
                continue
            if is_goal(here):
                route = [here]
                while route[-1] != first:
                    route.append(parent[route[-1]])
                return route[::-1]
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
                    heapq.heappush(queue, (candidate + estimate(nxt), candidate, nxt))
        return None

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
