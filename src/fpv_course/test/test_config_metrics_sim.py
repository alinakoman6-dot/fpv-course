import json
import math
import os

import numpy as np
import pytest

from fpv_course.core import config as cfgmod
from fpv_course.core.grid_map import GridMap
from fpv_course.core.mapping import OccupancyMapper
from fpv_course.core.metrics import MetricsAccumulator
from fpv_course.core.recorder import RunRecorder, load_jsonl, load_map
from fpv_course.core.scenario import Obstacle, TriggerTracker, parse_obstacles
from fpv_course.sim.cli import main as cli_main, resolve_scenario
from fpv_course.sim.offline import run_scenario
from fpv_course.sim.world import Box, SimWorld


def test_variant9_config(config_path):
    cfg = cfgmod.load_config(config_path)
    assert cfgmod.planner_spec(cfg) == "C"
    planning = cfgmod.planning_config(cfg)
    assert planning.safety_margin == 0.8 and planning.smoothing == "until_converged"
    assert cfgmod.follower_config(cfg).max_speed == 0.7
    mission = cfgmod.mission_config(cfg)
    assert mission.tolerance == 0.2 and mission.max_speed == 0.7 and mission.x_sign == -1.0
    route = cfgmod.load_route(cfg)
    assert route.code == "R09" and route.offsets[1] == (6.4, -1.4)
    assert cfgmod.controller_config(cfg).replan_delay == 1.0
    assert cfgmod.safety_config(cfg).critical_distance == 0.35


def test_overrides_change_parameters_without_code(config_path):
    cfg = cfgmod.load_config(config_path, ["planner.smoothing=none", "follower.max_speed=0.5",
                                           "new.section.value=3", ""])
    assert cfgmod.planning_config(cfg).smoothing == "none"
    assert cfgmod.follower_config(cfg).max_speed == 0.5
    assert cfgmod.get(cfg, "new.section.value") == 3
    assert cfgmod.get(cfg, "missing.key", "d") == "d"


@pytest.mark.parametrize("bad", ["novalue", "=3", "variant.x=1"])
def test_bad_overrides(config_path, bad):
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.load_config(config_path, [bad])


def test_unknown_keys_rejected(config_path):
    cfg = cfgmod.load_config(config_path, ["planner.foo=1"])
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.planning_config(cfg)


def test_inline_route_and_errors(tmp_path):
    cfg = {"route": {"waypoints": [[1, 0]] * 4}}
    assert len(cfgmod.load_route(cfg)) == 4
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.load_route({"route": {}})
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.planning_config({"planner": [1]})
    path = tmp_path / "list.yaml"
    path.write_text("- 1\n")
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.load_yaml(str(path))
    assert cfgmod.resolve_path({}, "/abs") == "/abs"
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.planning_config({"planner": {"algorithm": "X", "bad": 1}})


def test_custom_algorithm_from_config():
    spec = cfgmod.planner_spec({"planner": {"algorithm": "mine", "algorithms": {"mine": {"type": "astar"}}}})
    assert spec == {"type": "astar"}


def test_scenarios_load(scenario_dir):
    names = sorted(os.listdir(scenario_dir))
    assert len(names) == 6
    for name in names:
        scenario = cfgmod.load_scenario(os.path.join(scenario_dir, name))
        parse_obstacles(scenario["static_obstacles"] + scenario["dynamic_obstacles"])
    assert cfgmod.load_scenario(None)["name"] == "default"


def test_obstacle_and_triggers():
    obstacle = Obstacle.from_dict({"name": "b", "x": 1, "y": 2, "size": [0.4, 0.4, 3],
                                   "trigger": {"event": "navigate_start", "index": 2, "delay": 1.0}})
    assert "<box><size>0.4 0.4 3.0</size></box>" in obstacle.to_sdf()
    with pytest.raises(ValueError):
        Obstacle.from_dict({"name": "b", "x": 0, "y": 0, "size": [1, 1]})
    tracker = TriggerTracker([obstacle])
    tracker.on_event(0.0, "navigate_start", {"index": 1})
    assert tracker.due(10.0) == [] and not tracker.done
    tracker.on_event(5.0, "navigate_start", {"index": 2})
    assert tracker.due(5.5) == []
    assert tracker.due(6.0) == [obstacle] and tracker.done


def test_metrics_accumulator():
    m = MetricsAccumulator(distance_step=0.01)
    m.on_position(0, 0)
    m.on_min_range(0.1)
    m.on_event(0.0, "mission_start", {"targets": [[1, 0], [2, 0]]})
    m.on_event(1.0, "takeoff_start", {})
    for x in np.linspace(0, 3, 31):
        m.on_position(float(x), 0.0)
    m.on_min_range(1.2)
    m.on_min_range(0.9)
    m.on_min_range(None)
    m.on_plan({"kind": "initial", "length": 2.0, "planning_ms": 4.0, "expanded": 10, "turns": 1,
               "horizontal_moves": 5, "vertical_moves": 1, "diagonal_moves": 2, "vertices": 3})
    m.on_plan({"kind": "replan", "length": 1.0, "planning_ms": 2.0, "expanded": 6})
    m.on_no_path()
    m.on_event(2.0, "path_invalidated", {})
    m.on_event(3.0, "waypoint_result", {"index": 1, "error": 0.05})
    m.on_event(4.0, "waypoint_result", {"index": 2, "error": 0.15})
    m.on_event(5.0, "failsafe", {"reason": "x"})
    m.on_event(11.0, "mission_end", {"success": True, "message": "ok", "waypoints_total": 2})
    m.on_position(10, 10)
    s = m.summary()
    assert s["success"] and s["mission_time_s"] == 10.0
    assert s["travelled_m"] == pytest.approx(3.0, abs=0.02)
    assert s["planned_length_m"] == 2.0 and s["planned_length_all_m"] == 3.0
    assert s["replans"] == 1 and s["path_invalidations"] == 1 and s["no_path_events"] == 1
    assert s["min_obstacle_distance_m"] == 0.9
    assert s["waypoint_error_mean_m"] == pytest.approx(0.1) and s["waypoint_error_max_m"] == 0.15
    assert s["planning_time_ms_mean"] == 3.0 and s["expanded_cells"] == 10
    assert MetricsAccumulator().summary()["mission_time_s"] is None


def test_recorder_roundtrip(tmp_path):
    rec = RunRecorder(str(tmp_path / "run"))
    rec.telemetry({"t": 0.123456, "x": 1.0, "state": "A", "unused": 3})
    rec.event(1.0, "e", {"a": 1}, "src")
    rec.path(1.0, [(0, 0), (1, 1)], {"kind": "initial"})
    grid = GridMap(0.1, -1.0, -2.0, np.array([[0, 100], [-1, 0]]))
    rec.save_map(grid)
    rec.write_json("summary.json", {"ok": True})
    rec.flush()
    rec.close()
    rec.close()
    rec.event(2.0, "ignored")
    rec.telemetry({"t": 1})
    rec.path(1.0, [])
    events = list(load_jsonl(str(tmp_path / "run" / "events.jsonl")))
    assert events == [{"t": 1.0, "event": "e", "source": "src", "a": 1}]
    loaded = load_map(str(tmp_path / "run" / "map.npz"))
    assert loaded.origin_x == -1.0 and loaded.data.tolist() == [[0, 100], [-1, 0]]
    assert json.load(open(tmp_path / "run" / "summary.json")) == {"ok": True}


def test_mapper_marks_hits_and_free_space():
    mapper = OccupancyMapper(0.1, -5, 5, -5, 5)
    angles_n = 8
    ranges = [2.0, float("inf"), 0.01, float("nan"), 2.0, 2.0, 20.0, 2.0]
    for _ in range(5):
        mapper.integrate_scan(0.0, 0.0, 0.0, ranges, -math.pi, 2 * math.pi / angles_n, 0.1, 10.0)
    grid = mapper.to_grid_map()
    col, row = grid.world_to_cell(-2.0, 0.0)
    assert grid.value(col, row) >= 65
    col, row = grid.world_to_cell(-1.0, 0.0)
    assert grid.value(col, row) < 50
    col, row = grid.world_to_cell(4.9, 4.9)
    assert grid.value(col, row) == -1
    mapper.integrate_scan(0.0, 0.0, 0.0, [], -math.pi, 1.0, 0.1, 10.0)


def test_world_from_sdf_and_raycast(world_sdf):
    world = SimWorld.from_sdf(world_sdf)
    names = {b.name for b in world.boxes}
    assert {"wall_north", "wall_west", "column_center"} <= names
    ranges = world.raycast(0.0, 0.0, [0.0, math.pi / 2, math.pi], 20.0)
    assert ranges[0] == pytest.approx(1.9, abs=1e-6)
    assert ranges[1] == pytest.approx(3.9, abs=1e-6)
    assert world.clearance(0.0, 0.0) == pytest.approx(1.9)
    world.add_box(Box("x", 1.0, 0.0, 0.2, 0.2))
    assert world.raycast(0.0, 0.0, [0.0], 20.0)[0] == pytest.approx(0.9)
    world.remove("x")
    assert world.raycast(0.0, 0.0, [0.0], 1.0)[0] == math.inf
    assert SimWorld().raycast(0, 0, [0.0], 5.0)[0] == math.inf
    assert SimWorld().clearance(0, 0) == math.inf
    rotated = Box("r", 0, 0, 2.0, 0.2, math.pi / 2)
    assert rotated.distance(0.0, 1.5) == pytest.approx(0.5)


@pytest.mark.parametrize("scenario,replans_min", [("T2_nominal", 0), ("T4_dynamic", 1)])
def test_offline_mission_end_to_end(config_path, scenario_dir, world_sdf, tmp_path, scenario, replans_min):
    summary = run_scenario(config_path, os.path.join(scenario_dir, scenario + ".yaml"), world_sdf,
                           str(tmp_path / scenario))
    assert summary["success"], summary["message"]
    assert summary["waypoints_reached"] == 5
    assert summary["replans"] >= replans_min
    assert not summary["collision"]
    assert summary["min_true_clearance_m"] > 0.35
    assert summary["waypoint_error_max_m"] <= 0.2
    assert summary["commands_after_landing"] == 0
    for name in ("summary.json", "telemetry.csv", "events.jsonl", "paths.jsonl", "map.npz", "mission.log"):
        assert os.path.isfile(tmp_path / scenario / name)


def test_offline_smoothing_reduces_turns(config_path, scenario_dir, world_sdf):
    results = {}
    for mode in ("none", "until_converged"):
        results[mode] = run_scenario(config_path, os.path.join(scenario_dir, "T3_static.yaml"), world_sdf,
                                     None, [f"planner.smoothing={mode}"])
    assert results["until_converged"]["turns"] < results["none"]["turns"]
    assert results["until_converged"]["planned_length_m"] < results["none"]["planned_length_m"]


def test_offline_no_path_failsafe(config_path, world_sdf):
    summary = run_scenario(config_path, None, world_sdf, None,
                           ["planner.safety_margin=5.0", "mission.no_path_timeout=2.0"])
    assert not summary["success"]
    assert "no path" in summary["failsafe_reason"]


def test_cli(config_path, scenario_dir, world_sdf, tmp_path, capsys):
    code = cli_main(["--config", config_path, "--scenario", os.path.join(scenario_dir, "T2_nominal.yaml"),
                     "--world", world_sdf, "--out", str(tmp_path / "cli")])
    assert code == 0
    assert '"success": true' in capsys.readouterr().out
    assert resolve_scenario(None, "/") is None
    with pytest.raises(FileNotFoundError):
        resolve_scenario("nope", "/tmp")
