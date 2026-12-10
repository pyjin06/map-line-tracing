"""Load the supplied masks and ordered path without modifying their geometry."""

import csv
from dataclasses import dataclass
import hashlib
import json
import math

import numpy as np
from PIL import Image

ZONES = (
    (0, "depart"), (650, "bottom_lefts"), (1440, "lower_u"), (1940, "lower_exit"),
    (2120, "middle_straight"), (2400, "upper_entry"), (2760, "upper_u"),
    (3100, "top_lefts"), (3800, "home_straight"),
)


def zone(s, length):
    return next(name for start, name in reversed(ZONES) if s % length >= start)


class Mask:
    def __init__(self, path, size):
        with Image.open(path) as image:
            if image.size != size or image.mode != "L" or set(image.getdata()) - {0, 255}:
                raise ValueError(f"Expected a binary grayscale image with size {size}: {path.name}")
            self.data = image.tobytes()
        self.width, self.height = size

    def hit(self, x, y):
        ix, iy = math.floor(x + .5), math.floor(y + .5)
        return (0 <= ix < self.width and 0 <= iy < self.height
                and self.data[iy * self.width + ix] == 255)


@dataclass(frozen=True)
class Start:
    x: float
    y: float
    heading_rad: float
    tape_px: float


class Centerline:
    """Evaluation-only closest point on the original closed polyline."""

    def __init__(self, path, length, start):
        with path.open(newline="", encoding="utf-8") as file:
            data = np.array([(float(r["s_px"]), float(r["x_px"]), float(r["y_px"]))
                             for r in csv.DictReader(file)], dtype=np.float64)
        self.length = length
        self.s = data[:, 0]
        if len(data) < 3 or tuple(data[0]) != (0, start.x, start.y):
            raise ValueError("centerline must begin at the declared crossing")
        if self.s[-1] >= length or not np.all(np.diff(self.s) > 0):
            raise ValueError("invalid ordered centerline distance")
        p = data[:, 1:]
        self.x, self.y = p.T
        self.dx, self.dy = (np.roll(p, -1, axis=0) - p).T
        self.d2 = self.dx**2 + self.dy**2
        self.ds = np.diff(np.append(self.s, length))
        if np.any(self.d2 == 0):
            raise ValueError("zero-length centerline segment")
        # Index each segment into the surrounding cells. A global query is
        # retained for poses far off the tape, where precision is less urgent.
        self.cells = {}
        self.cell = 32
        for i, (x, y) in enumerate(p):
            lo_x = math.floor((min(x, x + self.dx[i]) - 48) / self.cell)
            hi_x = math.floor((max(x, x + self.dx[i]) + 48) / self.cell)
            lo_y = math.floor((min(y, y + self.dy[i]) - 48) / self.cell)
            hi_y = math.floor((max(y, y + self.dy[i]) + 48) / self.cell)
            for cy in range(lo_y, hi_y + 1):
                for cx in range(lo_x, hi_x + 1):
                    self.cells.setdefault((cx, cy), []).append(i)
        self.cells = {cell: np.asarray(ids) for cell, ids in self.cells.items()}
        self.all = np.arange(len(data))

    def _candidate(self, x, y, ids):
        vx, vy = x - self.x[ids], y - self.y[ids]
        dx, dy = self.dx[ids], self.dy[ids]
        f = np.clip((vx * dx + vy * dy) / self.d2[ids], 0, 1)
        distance2 = (vx - f * dx)**2 + (vy - f * dy)**2
        i = int(np.argmin(distance2))
        return float(self.s[ids[i]] + f[i] * self.ds[ids[i]]) % self.length, float(distance2[i])

    def project(self, x, y):
        ids = self.cells.get((math.floor(x / self.cell), math.floor(y / self.cell)))
        if ids is not None:
            s, d2 = self._candidate(x, y, ids)
            if d2 < 48**2:
                return s, math.sqrt(d2)
        s, d2 = self._candidate(x, y, self.all)
        return s, math.sqrt(d2)


class Track:
    FILES = ("track.json", "sensor_mask.png", "race_line_mask.png", "finish_mask.png", "centerline.csv")

    def __init__(self, root):
        self.meta = json.loads((root / "track.json").read_text(encoding="utf-8"))
        spec = self.meta["coordinate_system"]
        expected = ("top-left", "right", "down", "right", "clockwise in image coordinates")
        if tuple(spec[k] for k in ("origin", "x", "y", "heading_zero", "heading_positive")) != expected:
            raise ValueError("unsupported coordinate convention")
        if self.meta["mask"]["white"] != 255 or self.meta["mask"]["black"] != 0:
            raise ValueError("unsupported mask polarity")
        self.size = tuple(self.meta["rectified_size_px"])
        self.start = Start(*spec["start_finish_crossing_xy_px"], math.radians(spec["start_heading_deg"]),
                           self.meta["mask"]["nominal_tape_width_px"])
        self.sensor = Mask(root / "sensor_mask.png", self.size)
        self.race = Mask(root / "race_line_mask.png", self.size)
        self.finish = Mask(root / "finish_mask.png", self.size)
        self.line = Centerline(root / "centerline.csv", self.meta["centerline"]["closed_length_px"], self.start)
        self.hashes = {name: hashlib.sha256((root / name).read_bytes()).hexdigest() for name in self.FILES}
