from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np


@dataclass
class Box:
    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    yaw: float = 0.0

    def corners(self) -> List[tuple]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        hx, hy = self.sx / 2.0, self.sy / 2.0
        local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        return [(self.cx + c * x - s * y, self.cy + s * x + c * y) for x, y in local]

    def distance(self, x: float, y: float) -> float:
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        dx, dy = x - self.cx, y - self.cy
        lx, ly = c * dx - s * dy, s * dx + c * dy
        ox = max(abs(lx) - self.sx / 2.0, 0.0)
        oy = max(abs(ly) - self.sy / 2.0, 0.0)
        return math.hypot(ox, oy)


def _pose(element: Optional[ET.Element]) -> List[float]:
    if element is None or not element.text:
        return [0.0] * 6
    values = [float(v) for v in element.text.split()]
    values += [0.0] * (6 - len(values))
    if element.get("degrees") == "true":
        values[3:6] = [math.radians(v) for v in values[3:6]]
    return values


class SimWorld:
    def __init__(self, boxes: Optional[List[Box]] = None) -> None:
        self.boxes: List[Box] = list(boxes or [])
        self._segments: Optional[np.ndarray] = None

    @classmethod
    def from_sdf(cls, path: str) -> "SimWorld":
        root = ET.parse(path).getroot()
        boxes: List[Box] = []
        for model in root.iter("model"):
            model_pose = _pose(model.find("pose"))
            for link in model.findall("link"):
                link_pose = _pose(link.find("pose"))
                for collision in link.findall("collision"):
                    size_el = collision.find("geometry/box/size")
                    if size_el is None:
                        continue
                    size = [float(v) for v in size_el.text.split()]
                    col_pose = _pose(collision.find("pose"))
                    yaw = model_pose[5] + link_pose[5]
                    lx = link_pose[0] + math.cos(link_pose[5]) * col_pose[0] - math.sin(link_pose[5]) * col_pose[1]
                    ly = link_pose[1] + math.sin(link_pose[5]) * col_pose[0] + math.cos(link_pose[5]) * col_pose[1]
                    cx = model_pose[0] + math.cos(model_pose[5]) * lx - math.sin(model_pose[5]) * ly
                    cy = model_pose[1] + math.sin(model_pose[5]) * lx + math.cos(model_pose[5]) * ly
                    boxes.append(Box(link.get("name", "box"), cx, cy, size[0], size[1], yaw + col_pose[5]))
        return cls(boxes)

    def add_box(self, box: Box) -> None:
        self.boxes.append(box)
        self._segments = None

    def remove(self, name: str) -> None:
        self.boxes = [b for b in self.boxes if b.name != name]
        self._segments = None

    def segments(self) -> np.ndarray:
        if self._segments is None:
            rows = []
            for box in self.boxes:
                corners = box.corners()
                for i in range(4):
                    a, b = corners[i], corners[(i + 1) % 4]
                    rows.append((a[0], a[1], b[0], b[1]))
            self._segments = np.asarray(rows, dtype=float).reshape(-1, 4)
        return self._segments

    def raycast(self, x: float, y: float, angles: Sequence[float], max_range: float) -> np.ndarray:
        angles = np.asarray(angles, dtype=float)
        segs = self.segments()
        result = np.full(angles.size, np.inf)
        if segs.size == 0:
            return result
        dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
        px, py = segs[:, 0][None, :], segs[:, 1][None, :]
        ex, ey = (segs[:, 2] - segs[:, 0])[None, :], (segs[:, 3] - segs[:, 1])[None, :]
        denom = dx * ey - dy * ex
        qx, qy = px - x, py - y
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (qx * ey - qy * ex) / denom
            u = (qx * dy - qy * dx) / denom
        valid = (np.abs(denom) > 1e-12) & (t >= 0.0) & (u >= 0.0) & (u <= 1.0)
        t = np.where(valid, t, np.inf)
        nearest = t.min(axis=1)
        result = np.where(nearest <= max_range, nearest, np.inf)
        return result

    def clearance(self, x: float, y: float) -> float:
        if not self.boxes:
            return math.inf
        return min(box.distance(x, y) for box in self.boxes)
