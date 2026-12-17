from __future__ import annotations

import copy
import os
from dataclasses import fields
from typing import Any, Dict, Iterable, Optional, Type, TypeVar

import yaml

from fpv_course.core.follower import FollowerConfig
from fpv_course.core.mission.config import MissionConfig
from fpv_course.core.planner_controller import ControllerConfig
from fpv_course.core.planning import PlanningConfig
from fpv_course.core.route import Route, route_from_dict
from fpv_course.core.safety import SafetyConfig

T = TypeVar("T")


class ConfigError(ValueError):
    pass


def parse_override(text: str) -> tuple:
    if "=" not in text:
        raise ConfigError(f"override '{text}' must look like section.key=value")
    key, raw = text.split("=", 1)
    key = key.strip()
    if not key:
        raise ConfigError(f"override '{text}' has an empty key")
    return key.split("."), yaml.safe_load(raw)


def apply_overrides(config: Dict[str, Any], overrides: Iterable[str]) -> Dict[str, Any]:
    result = copy.deepcopy(config)
    for item in overrides:
        if not item or not str(item).strip():
            continue
        path, value = parse_override(str(item))
        node = result
        for part in path[:-1]:
            node = node.setdefault(part, {})
            if not isinstance(node, dict):
                raise ConfigError(f"cannot override '{item}': '{part}' is not a section")
        node[path[-1]] = value
    return result


def load_yaml(path: str) -> Dict[str, Any]:
    with open(path) as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: top level must be a mapping")
    return data


def load_config(path: str, overrides: Optional[Iterable[str]] = None) -> Dict[str, Any]:
    data = load_yaml(path)
    data = apply_overrides(data, overrides or [])
    data["_base_dir"] = os.path.dirname(os.path.abspath(path))
    return data


def resolve_path(config: Dict[str, Any], value: str) -> str:
    if os.path.isabs(value):
        return value
    return os.path.normpath(os.path.join(config.get("_base_dir", os.getcwd()), value))


def build_dataclass(cls: Type[T], section: Optional[Dict[str, Any]]) -> T:
    section = section or {}
    allowed = {f.name for f in fields(cls)}
    unknown = set(section) - allowed
    if unknown:
        raise ConfigError(f"unknown {cls.__name__} keys: {sorted(unknown)}")
    return cls(**section)


def _section(config: Dict[str, Any], name: str) -> Dict[str, Any]:
    value = config.get(name) or {}
    if not isinstance(value, dict):
        raise ConfigError(f"section '{name}' must be a mapping")
    return dict(value)


def planning_config(config: Dict[str, Any]) -> PlanningConfig:
    section = _section(config, "planner")
    for key in ("algorithm", "algorithms", "controller"):
        section.pop(key, None)
    return build_dataclass(PlanningConfig, section)


def planner_spec(config: Dict[str, Any]):
    section = _section(config, "planner")
    algorithm = section.get("algorithm", "C")
    custom = section.get("algorithms") or {}
    if isinstance(algorithm, str) and algorithm in custom:
        return dict(custom[algorithm])
    return algorithm


def controller_config(config: Dict[str, Any]) -> ControllerConfig:
    return build_dataclass(ControllerConfig, _section(config, "planner").get("controller"))


def follower_config(config: Dict[str, Any]) -> FollowerConfig:
    section = _section(config, "follower")
    for key in ("rate", "sector_half_angle_deg", "sensor_yaw_offset", "min_valid_range"):
        section.pop(key, None)
    return build_dataclass(FollowerConfig, section)


def safety_config(config: Dict[str, Any]) -> SafetyConfig:
    section = _section(config, "safety")
    section.pop("rate", None)
    return build_dataclass(SafetyConfig, section)


def mission_config(config: Dict[str, Any]) -> MissionConfig:
    section = _section(config, "mission")
    route_section = _section(config, "route")
    section.setdefault("x_sign", route_section.get("x_sign", -1.0))
    section.setdefault("y_sign", route_section.get("y_sign", -1.0))
    section.setdefault("max_speed", _section(config, "follower").get("max_speed", 0.7))
    section.pop("rate", None)
    return build_dataclass(MissionConfig, section)


def load_route(config: Dict[str, Any]) -> Route:
    section = _section(config, "route")
    if "waypoints" in section:
        return route_from_dict(section)
    if "file" not in section:
        raise ConfigError("route section needs 'file' or 'waypoints'")
    return route_from_dict(load_yaml(resolve_path(config, section["file"])))


def get(config: Dict[str, Any], dotted: str, default: Any = None) -> Any:
    node: Any = config
    for part in dotted.split("."):
        if not isinstance(node, dict) or part not in node:
            return default
        node = node[part]
    return node


def load_scenario(path: Optional[str]) -> Dict[str, Any]:
    if not path:
        return {"name": "default", "static_obstacles": [], "dynamic_obstacles": [], "overrides": []}
    data = load_yaml(path)
    data.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    data.setdefault("static_obstacles", [])
    data.setdefault("dynamic_obstacles", [])
    data.setdefault("overrides", [])
    return data
