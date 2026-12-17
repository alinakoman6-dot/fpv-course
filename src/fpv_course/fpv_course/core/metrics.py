from __future__ import annotations

import math
from typing import Dict, List, Optional


class MetricsAccumulator:
    def __init__(self, distance_step: float = 0.02) -> None:
        self.distance_step = distance_step
        self.takeoff_time: Optional[float] = None
        self.end_time: Optional[float] = None
        self.travelled = 0.0
        self._anchor: Optional[tuple] = None
        self.min_range: Optional[float] = None
        self.plans: List[dict] = []
        self.no_path_events = 0
        self.waypoints: List[dict] = []
        self.success: Optional[bool] = None
        self.message = ""
        self.failsafe_reason = ""
        self.invalidations = 0
        self.waypoints_total = 0

    @property
    def in_flight(self) -> bool:
        return self.takeoff_time is not None and self.end_time is None

    def on_event(self, t: float, event: str, data: Dict) -> None:
        if event == "takeoff_start" and self.takeoff_time is None:
            self.takeoff_time = t
        elif event == "mission_start":
            self.waypoints_total = len(data.get("targets", []))
        elif event == "waypoint_result":
            self.waypoints.append(dict(data))
        elif event == "path_invalidated":
            self.invalidations += 1
        elif event == "failsafe":
            self.failsafe_reason = str(data.get("reason", ""))
        elif event == "mission_end":
            self.end_time = t
            self.success = bool(data.get("success"))
            self.message = str(data.get("message", ""))
            self.waypoints_total = int(data.get("waypoints_total", self.waypoints_total))

    def on_position(self, x: float, y: float) -> None:
        if not self.in_flight:
            return
        if self._anchor is None:
            self._anchor = (x, y)
            return
        step = math.hypot(x - self._anchor[0], y - self._anchor[1])
        if step >= self.distance_step:
            self.travelled += step
            self._anchor = (x, y)

    def on_min_range(self, value: Optional[float]) -> None:
        if value is None or not self.in_flight:
            return
        if self.min_range is None or value < self.min_range:
            self.min_range = value

    def on_plan(self, stats: Dict) -> None:
        self.plans.append(dict(stats))

    def on_no_path(self) -> None:
        self.no_path_events += 1

    def summary(self) -> dict:
        initial = [p for p in self.plans if p.get("kind", "initial") == "initial"]
        replans = [p for p in self.plans if p.get("kind") == "replan"]
        times = [float(p.get("planning_ms", 0.0)) for p in self.plans]
        errors = [float(w.get("error", 0.0)) for w in self.waypoints]
        duration = None
        if self.takeoff_time is not None and self.end_time is not None:
            duration = round(self.end_time - self.takeoff_time, 3)
        reached_all = self.waypoints_total > 0 and len(self.waypoints) == self.waypoints_total
        return {
            "success": bool(self.success) and reached_all,
            "message": self.message,
            "failsafe_reason": self.failsafe_reason,
            "waypoints_reached": len(self.waypoints),
            "waypoints_total": self.waypoints_total,
            "planned_length_m": round(sum(float(p.get("length", 0.0)) for p in initial), 3),
            "planned_length_all_m": round(sum(float(p.get("length", 0.0)) for p in self.plans), 3),
            "travelled_m": round(self.travelled, 3),
            "planning_time_ms_mean": round(sum(times) / len(times), 3) if times else None,
            "planning_time_ms_max": round(max(times), 3) if times else None,
            "planning_time_ms_total": round(sum(times), 3),
            "expanded_cells": int(sum(int(p.get("expanded", 0)) for p in initial)),
            "expanded_cells_all": int(sum(int(p.get("expanded", 0)) for p in self.plans)),
            "replans": len(replans),
            "path_invalidations": self.invalidations,
            "no_path_events": self.no_path_events,
            "horizontal_moves": int(sum(int(p.get("horizontal_moves", 0)) for p in initial)),
            "vertical_moves": int(sum(int(p.get("vertical_moves", 0)) for p in initial)),
            "diagonal_moves": int(sum(int(p.get("diagonal_moves", 0)) for p in initial)),
            "turns": int(sum(int(p.get("turns", 0)) for p in initial)),
            "vertices": int(sum(int(p.get("vertices", 0)) for p in initial)),
            "mission_time_s": duration,
            "min_obstacle_distance_m": None if self.min_range is None else round(self.min_range, 3),
            "waypoint_error_mean_m": round(sum(errors) / len(errors), 4) if errors else None,
            "waypoint_error_max_m": round(max(errors), 4) if errors else None,
            "waypoints": self.waypoints,
        }
