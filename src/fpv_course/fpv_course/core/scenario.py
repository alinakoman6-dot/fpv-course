from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass
class Obstacle:
    name: str
    x: float
    y: float
    size: Tuple[float, float, float] = (0.4, 0.4, 3.0)
    trigger: Dict = field(default_factory=dict)

    @classmethod
    def from_dict(cls, data: Dict) -> "Obstacle":
        size = data.get("size", [0.4, 0.4, 3.0])
        if len(size) != 3 or min(size) <= 0:
            raise ValueError(f"obstacle {data.get('name')}: size must be three positive numbers")
        return cls(str(data["name"]), float(data["x"]), float(data["y"]),
                   (float(size[0]), float(size[1]), float(size[2])), dict(data.get("trigger") or {}))

    def to_sdf(self) -> str:
        sx, sy, sz = self.size
        return (
            '<?xml version="1.0" ?><sdf version="1.9">'
            f'<model name="{self.name}"><static>true</static><link name="link">'
            f'<pose>0 0 {sz / 2.0} 0 0 0</pose>'
            f'<collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
            f'<visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            '<material><diffuse>0.9 0.2 0.1 1</diffuse><ambient>0.9 0.2 0.1 1</ambient></material>'
            '</visual></link></model></sdf>'
        )


class TriggerTracker:
    def __init__(self, obstacles: List[Obstacle]) -> None:
        self.pending = list(obstacles)
        self.armed: List[Tuple[float, Obstacle]] = []

    def on_event(self, now: float, event: str, data: Dict) -> None:
        remaining = []
        for obstacle in self.pending:
            trigger = obstacle.trigger
            matches = trigger.get("event", "navigate_start") == event
            if matches and "index" in trigger:
                matches = int(data.get("index", -1)) == int(trigger["index"])
            if matches:
                self.armed.append((now + float(trigger.get("delay", 0.0)), obstacle))
            else:
                remaining.append(obstacle)
        self.pending = remaining

    def due(self, now: float) -> List[Obstacle]:
        ready = [o for t, o in self.armed if now >= t]
        self.armed = [(t, o) for t, o in self.armed if now < t]
        return ready

    @property
    def done(self) -> bool:
        return not self.pending and not self.armed


def parse_obstacles(items: Optional[List[Dict]]) -> List[Obstacle]:
    return [Obstacle.from_dict(item) for item in (items or [])]
