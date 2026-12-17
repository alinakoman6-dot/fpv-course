from __future__ import annotations

from typing import Callable, Dict, Union

from fpv_course.core.planners.base import GridPathPlanner, PlanResult
from fpv_course.core.planners.grid_search import GridSearchPlanner

PlannerFactory = Callable[[dict], GridPathPlanner]

VARIANT_ALGORITHMS: Dict[str, dict] = {
    "A": {"type": "astar", "connectivity": 4, "heuristic": "manhattan", "weight": 1.0},
    "B": {"type": "astar", "connectivity": 8, "heuristic": "octile", "weight": 1.0},
    "C": {"type": "weighted_astar", "connectivity": 8, "heuristic": "octile", "weight": 1.5},
    "D": {"type": "dijkstra", "connectivity": 8, "heuristic": "zero", "weight": 0.0},
}


def _grid_search_factory(name: str) -> PlannerFactory:
    def build(spec: dict) -> GridPathPlanner:
        return GridSearchPlanner(
            name=name,
            connectivity=int(spec.get("connectivity", 8)),
            heuristic=str(spec.get("heuristic", "octile")),
            weight=float(spec.get("weight", 1.0)),
        )
    return build


def _dijkstra_factory(spec: dict) -> GridPathPlanner:
    return GridSearchPlanner(name="dijkstra", connectivity=int(spec.get("connectivity", 8)),
                             heuristic="zero", weight=0.0)


PLANNER_REGISTRY: Dict[str, PlannerFactory] = {
    "astar": _grid_search_factory("astar"),
    "weighted_astar": _grid_search_factory("weighted_astar"),
    "dijkstra": _dijkstra_factory,
}


def register_planner(type_name: str, factory: PlannerFactory) -> None:
    PLANNER_REGISTRY[type_name] = factory


def resolve_planner_spec(spec: Union[str, dict]) -> dict:
    if isinstance(spec, str):
        if spec not in VARIANT_ALGORITHMS:
            raise ValueError(f"unknown algorithm code '{spec}'")
        return dict(VARIANT_ALGORITHMS[spec])
    spec = dict(spec)
    code = spec.pop("code", None)
    if code is not None:
        base = dict(VARIANT_ALGORITHMS[code])
        base.update(spec)
        spec = base
    return spec


def create_planner(spec: Union[str, dict]) -> GridPathPlanner:
    resolved = resolve_planner_spec(spec)
    type_name = resolved.get("type")
    if type_name not in PLANNER_REGISTRY:
        raise ValueError(f"unknown planner type '{type_name}'")
    return PLANNER_REGISTRY[type_name](resolved)


__all__ = ["GridPathPlanner", "PlanResult", "GridSearchPlanner", "create_planner",
           "register_planner", "resolve_planner_spec", "VARIANT_ALGORITHMS"]
