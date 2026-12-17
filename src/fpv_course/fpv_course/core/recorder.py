from __future__ import annotations

import csv
import json
import os
from typing import Dict, Iterable, Optional, Sequence

import numpy as np

from fpv_course.core.grid_map import GridMap

TELEMETRY_FIELDS = ("t", "state", "waypoint", "x", "y", "z", "vx_cmd", "vy_cmd", "vz_cmd",
                    "min_range", "follower_state")


class RunRecorder:
    def __init__(self, directory: str) -> None:
        self.directory = directory
        os.makedirs(directory, exist_ok=True)
        self._telemetry_file = open(os.path.join(directory, "telemetry.csv"), "w", newline="")
        self._telemetry = csv.DictWriter(self._telemetry_file, fieldnames=TELEMETRY_FIELDS,
                                         extrasaction="ignore")
        self._telemetry.writeheader()
        self._events = open(os.path.join(directory, "events.jsonl"), "w")
        self._paths = open(os.path.join(directory, "paths.jsonl"), "w")
        self.closed = False

    def telemetry(self, row: Dict) -> None:
        if self.closed:
            return
        clean = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items()}
        self._telemetry.writerow(clean)

    def event(self, t: float, event: str, data: Optional[Dict] = None, source: str = "") -> None:
        if self.closed:
            return
        record = {"t": round(t, 4), "event": event, "source": source}
        record.update(data or {})
        self._events.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
        self._events.flush()

    def path(self, t: float, points: Sequence[Sequence[float]], stats: Optional[Dict] = None) -> None:
        if self.closed:
            return
        record = {"t": round(t, 4), "points": [[round(p[0], 4), round(p[1], 4)] for p in points],
                  "stats": stats or {}}
        self._paths.write(json.dumps(record, default=str) + "\n")
        self._paths.flush()

    def save_map(self, grid: GridMap, name: str = "map.npz") -> None:
        np.savez_compressed(os.path.join(self.directory, name), data=grid.data,
                            resolution=grid.resolution, origin=np.array([grid.origin_x, grid.origin_y]))

    def write_json(self, name: str, payload: Dict) -> None:
        with open(os.path.join(self.directory, name), "w") as handle:
            json.dump(payload, handle, indent=2, ensure_ascii=False, default=str)

    def flush(self) -> None:
        if not self.closed:
            self._telemetry_file.flush()

    def close(self) -> None:
        if self.closed:
            return
        for handle in (self._telemetry_file, self._events, self._paths):
            handle.close()
        self.closed = True


def load_jsonl(path: str) -> Iterable[Dict]:
    with open(path) as handle:
        for line in handle:
            line = line.strip()
            if line:
                yield json.loads(line)


def load_map(path: str) -> GridMap:
    archive = np.load(path)
    origin = archive["origin"]
    return GridMap(float(archive["resolution"]), float(origin[0]), float(origin[1]), archive["data"])
