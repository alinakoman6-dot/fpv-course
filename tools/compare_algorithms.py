from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "fpv_course"))

from fpv_course.core.planners import create_planner
from fpv_course.core.planning import PathPlanningService, PlanningConfig
from fpv_course.core.recorder import load_map

SEGMENTS = [((0.0, 0.0), (-4.6, -0.5)), ((-4.6, -0.5), (-6.4, 1.4)), ((-6.4, 1.4), (-8.2, 0.4)),
            ((-8.2, 0.4), (-7.0, -0.8)), ((-7.0, -0.8), (-4.6, -1.4))]
NAMES = {"A": "A*, Manhattan, 4 neighbours", "B": "A*, octile, 8 neighbours",
         "C": "Weighted A*, octile, 8 neighbours, w=1.5", "D": "Dijkstra, 8 neighbours"}


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare planning algorithms on a recorded map")
    parser.add_argument("map", help="map.npz from a run directory")
    parser.add_argument("--margin", type=float, default=0.8)
    args = parser.parse_args()
    grid = load_map(args.map)
    print("| Code | Algorithm | Raw path length, m | Expanded cells | Planning time, ms |")
    print("|---|---|---|---|---|")
    for code in "ABCD":
        service = PathPlanningService(PlanningConfig(safety_margin=args.margin, smoothing="none"), create_planner(code))
        service.update_map(grid)
        length = expanded = ms = 0.0
        for start, goal in SEGMENTS:
            stats = service.plan(start, goal).stats
            length += stats.get("raw_length", 0.0)
            expanded += stats.get("expanded", 0)
            ms += stats.get("planning_ms", 0.0)
        print(f"| {code} | {NAMES[code]} | {length:.2f} | {int(expanded)} | {ms:.1f} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
