from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Sequence, Tuple

from fpv_course.core.geometry import Point

MIN_WAYPOINTS = 4


class RouteError(ValueError):
    pass


@dataclass(frozen=True)
class Route:
    code: str
    offsets: Tuple[Tuple[float, float], ...] = field(default_factory=tuple)

    def __post_init__(self) -> None:
        if len(self.offsets) < MIN_WAYPOINTS:
            raise RouteError(
                f"route {self.code} has {len(self.offsets)} waypoints, at least {MIN_WAYPOINTS} required")

    def __len__(self) -> int:
        return len(self.offsets)

    def absolute_targets(self, start: Sequence[float], x_sign: float = -1.0,
                         y_sign: float = -1.0) -> List[Point]:
        x0, y0 = float(start[0]), float(start[1])
        return [(x0 + x_sign * dx, y0 + y_sign * dy) for dx, dy in self.offsets]


def route_from_dict(data: dict) -> Route:
    if not isinstance(data, dict) or "waypoints" not in data:
        raise RouteError("route description must contain 'waypoints'")
    offsets = []
    for item in data["waypoints"]:
        if isinstance(item, dict):
            pair = (item.get("dx"), item.get("dy"))
        else:
            pair = tuple(item)
        if len(pair) != 2 or any(v is None for v in pair):
            raise RouteError(f"invalid waypoint: {item!r}")
        offsets.append((float(pair[0]), float(pair[1])))
    return Route(code=str(data.get("code", "custom")), offsets=tuple(offsets))
