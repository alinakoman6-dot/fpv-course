# Course project: autonomous UAV mission (variant 9)

Development and study of an autonomous UAV control system in a simulation environment:
Gazebo Sim + ArduPilot SITL + ROS 2.

Author: Alina Koman, IR-33.

| Variant 9 parameter | Value |
|---|---|
| Base route | R09: (4.6; 0.5) → (6.4; −1.4) → (8.2; −0.4) → (7.0; 0.8) → (4.6; 1.4) |
| Planning algorithm | C: Weighted A*, octile heuristic, 8 neighbours, w = 1.5 |
| Base safety margin | 0.8 m |
| Base speed limit | 0.7 m/s |
| Waypoint tolerance | 0.20 m |
| Studied parameter | path smoothing: none / one iteration / until converged (base) |

## Requirements

- Ubuntu 22.04, ROS 2 Humble, Gazebo Sim (Harmonic), Python 3.10
- ArduPilot workspace with `ardupilot_gz`, `ardupilot_sitl`, `ardupilot_msgs`, `micro_ros_agent`
  (found automatically in `/opt/ardu_ws` or `~/ardu_ws`, or set `ARDU_WS`)
- optional SLAM: `ardupilot_ros` (package `ardupilot_cartographer`) and `cartographer_ros`
- Python: `numpy`, `pyyaml`, `matplotlib`, `pytest`, `pytest-cov`

Optional Cartographer install:

```bash
./scripts/install_cartographer.sh
```

Without Cartographer, `start_sim.sh` uses the built-in mapper (`grid_mapper`).
Rendering uses software OpenGL by default; set `FPV_HW_GL=1` to use the GPU.

## Repository layout

```
scripts/                      build, run, stop, check, experiment and test scripts
tools/                        analysis of run logs and algorithm comparison
src/fpv_course/               ROS 2 package (ament_python)
  config/variant9.yaml        all parameters: route, algorithm, margin, speed, tolerances, timeouts, topics
  config/routes/R09.yaml      variant route
  config/scenarios/*.yaml     scenarios T2-T5
  worlds/fpv_arena.sdf        Gazebo world (13 x 8 m arena with columns)
  launch/sim.launch.py        Gazebo + ArduPilot SITL + ROS 2 bridge + SLAM + RViz
  launch/mission.launch.py    project nodes
  fpv_course/core/            ROS-independent logic
    planners/                 Weighted A*, A*, Dijkstra
    grid_map.py               occupancy grid, coordinates, obstacle inflation
    smoothing.py              path pruning and smoothing
    planning.py               planning pipeline and path metrics
    planner_controller.py     replanning logic
    follower.py               path following (velocity commands)
    safety.py                 data and obstacle distance monitoring
    mission/                  mission state machine
    metrics.py, recorder.py   metrics and logs
  fpv_course/nodes/           ROS 2 nodes
  fpv_course/sim/             offline kinematic simulator
  test/                       unit tests (pytest)
```

## Build

```bash
./scripts/build.sh
./scripts/run_tests.sh
```

## Run

Terminal 1, simulation:

```bash
./scripts/start_sim.sh
```

Options: `headless`, `norviz`, `builtin`, `cartographer`.

Readiness check (T1):

```bash
./scripts/check_env.sh
```

Terminal 2, mission:

```bash
./scripts/run_mission.sh T2_nominal
./scripts/run_mission.sh T3_static
./scripts/run_mission.sh T4_dynamic
./scripts/run_mission.sh T5_smoothing_none
./scripts/run_mission.sh T2_nominal planner.smoothing=one_iteration follower.max_speed=0.5
```

Obstacle at any point during the flight:

```bash
./scripts/spawn_obstacle.sh -3.0 -0.3 teacher_box
./scripts/remove_obstacle.sh teacher_box
```

Arguments: `X Y [NAME] [SIZE_X] [SIZE_Y]`. Restart the simulation before each new mission,
because the route is computed from the start pose.

Stop everything: `./scripts/stop_all.sh`.

Each run is logged to `logs/runs/<date>_<scenario>/`:
`telemetry.csv`, `events.jsonl`, `paths.jsonl`, `map.npz`, `summary.json`, `console.log`.

## Experiments

```bash
./scripts/run_experiments.sh
./scripts/analyze.sh
./scripts/run_offline.sh
```

## Configuration

All parameters are in `src/fpv_course/config/variant9.yaml`. Any parameter can be changed without code changes:

- in a scenario file (`overrides:`),
- as an argument of `run_mission.sh` (`section.key=value`),
- as a launch argument `overrides:="planner.smoothing=none;planner.safety_margin=0.9"`.

The algorithm is selected with `planner.algorithm` (A, B, C, D).

## ROS 2 interfaces

| Topic / service | Type | Publisher → subscriber |
|---|---|---|
| `/odometry`, `/scan`, `/tf` | Odometry, LaserScan, TF | Gazebo bridge → all nodes |
| `/map` | OccupancyGrid | Cartographer / grid_mapper → planner, safety, logger |
| `/fpv/mission_state` | String (JSON) | mission_manager → planner, logger |
| `/fpv/goal` | PoseStamped | mission_manager → RViz |
| `/fpv/path` | Path | path_planner → path_follower, RViz |
| `/fpv/planner_status` | String (JSON) | path_planner → mission_manager |
| `/fpv/cmd_vel_nav` | TwistStamped | path_follower → mission_manager |
| `/fpv/follower_status` | String (JSON) | path_follower → path_planner, mission_manager |
| `/fpv/safety` | String (JSON) | safety_monitor → mission_manager |
| `/fpv/events` | String (JSON) | all nodes → mission_logger, scenario_runner |
| `/ap/v1/cmd_vel` | TwistStamped | mission_manager → ArduPilot |
| `/ap/v1/status` | ardupilot_msgs/Status | ArduPilot → mission_manager, safety_monitor |
| `/ap/v1/prearm_check`, `/ap/v1/mode_switch`, `/ap/v1/arm_motors`, `/ap/v1/experimental/takeoff` | services | mission_manager → ArduPilot |

## References

- ArduPilot ROS 2 / DDS: https://ardupilot.org/dev/docs/ros2.html
- ardupilot_gz: https://github.com/ArduPilot/ardupilot_gz
- ardupilot_ros / ardupilot_cartographer: https://github.com/ArduPilot/ardupilot_ros
- The world plugin list follows `maze.sdf` from `ardupilot_gz_gazebo`; the world name `maze`
  is kept for compatibility with the `ardupilot_gz_bringup` bridge configuration.
- Launch, stop and port-wait scripts and the mission state structure grew out of labs 2 and 7.
