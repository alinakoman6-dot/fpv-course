from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

OK = "OK"
WARN = "WARN"
CRITICAL = "CRITICAL"

REASON_OBSTACLE = "obstacle_too_close"


@dataclass
class SafetyConfig:
    odom_timeout: float = 1.0
    scan_timeout: float = 1.0
    map_timeout: float = 5.0
    pose_timeout: float = 1.0
    status_timeout: float = 0.0
    critical_distance: float = 0.35
    warn_distance: float = 0.6
    require_map: bool = True


@dataclass
class SafetyVerdict:
    level: str
    reasons: List[str] = field(default_factory=list)
    min_range: Optional[float] = None

    @property
    def data_loss(self) -> bool:
        return any(r != REASON_OBSTACLE for r in self.reasons) and self.level == CRITICAL

    @property
    def obstacle_critical(self) -> bool:
        return REASON_OBSTACLE in self.reasons

    def to_dict(self) -> dict:
        return {"level": self.level, "reasons": list(self.reasons), "min_range": self.min_range}


class SafetyMonitor:
    SOURCES = ("odometry", "scan", "map", "pose", "status")

    def __init__(self, config: SafetyConfig) -> None:
        self.config = config
        self.last_seen: Dict[str, Optional[float]] = {name: None for name in self.SOURCES}
        self.min_range: Optional[float] = None

    def note(self, source: str, now: float) -> None:
        if source not in self.last_seen:
            raise KeyError(source)
        self.last_seen[source] = now

    def note_scan(self, now: float, min_range: Optional[float]) -> None:
        self.note("scan", now)
        self.min_range = min_range

    def timeouts(self) -> Dict[str, float]:
        cfg = self.config
        values = {"odometry": cfg.odom_timeout, "scan": cfg.scan_timeout, "pose": cfg.pose_timeout,
                  "status": cfg.status_timeout}
        if cfg.require_map:
            values["map"] = cfg.map_timeout
        return values

    def evaluate(self, now: float) -> SafetyVerdict:
        reasons = []
        for source, timeout in self.timeouts().items():
            seen = self.last_seen[source]
            if seen is None:
                reasons.append(f"no_{source}")
            elif timeout > 0 and now - seen > timeout:
                reasons.append(f"{source}_timeout")
        level = CRITICAL if reasons else OK
        if self.min_range is not None:
            if self.min_range < self.config.critical_distance:
                reasons.append(REASON_OBSTACLE)
                level = CRITICAL
            elif self.min_range < self.config.warn_distance and level == OK:
                level = WARN
                reasons.append("obstacle_near")
        return SafetyVerdict(level, reasons, self.min_range)
