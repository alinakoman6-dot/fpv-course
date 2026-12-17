from __future__ import annotations

import argparse
import json
import os
import sys
from typing import List, Optional

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _share_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("fpv_course")
    except Exception:
        return PACKAGE_ROOT


def resolve_scenario(value: Optional[str], share: str) -> Optional[str]:
    if not value:
        return None
    if os.path.isfile(value):
        return value
    candidate = os.path.join(share, "config", "scenarios", value + ("" if value.endswith(".yaml") else ".yaml"))
    if os.path.isfile(candidate):
        return candidate
    raise FileNotFoundError(f"scenario '{value}' not found")


def main(argv: Optional[List[str]] = None) -> int:
    from fpv_course.sim.offline import run_scenario

    share = _share_dir()
    parser = argparse.ArgumentParser(description="Run the mission stack in the offline kinematic simulator")
    parser.add_argument("--config", default=os.path.join(share, "config", "variant9.yaml"))
    parser.add_argument("--scenario", default="T2_nominal")
    parser.add_argument("--world", default=None)
    parser.add_argument("--out", default=None, help="directory for logs of this run")
    parser.add_argument("--set", dest="overrides", action="append", default=[],
                        help="override, e.g. planner.smoothing=none")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args(argv)

    summary = run_scenario(args.config, resolve_scenario(args.scenario, share), args.world, args.out,
                           args.overrides, args.seed)
    printable = {k: v for k, v in summary.items() if k != "waypoints"}
    print(json.dumps(printable, indent=2, ensure_ascii=False))
    return 0 if summary.get("success") else 1


if __name__ == "__main__":
    sys.exit(main())
