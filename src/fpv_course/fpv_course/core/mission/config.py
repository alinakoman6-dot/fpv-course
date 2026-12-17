from __future__ import annotations

from dataclasses import dataclass


@dataclass
class MissionConfig:
    altitude: float = 1.5
    altitude_reached_margin: float = 0.2
    x_sign: float = -1.0
    y_sign: float = -1.0
    tolerance: float = 0.2
    hold_time: float = 0.5
    waypoint_pause: float = 1.0
    stabilize_time: float = 3.0
    ready_timeout: float = 120.0
    prearm_retries: int = 30
    prearm_retry_interval: float = 2.0
    service_timeout: float = 10.0
    takeoff_timeout: float = 40.0
    segment_timeout: float = 120.0
    mission_timeout: float = 900.0
    landing_timeout: float = 60.0
    cmd_timeout: float = 0.5
    no_path_timeout: float = 10.0
    obstacle_hold_timeout: float = 8.0
    max_speed: float = 0.7
    altitude_kp: float = 0.5
    max_vertical_speed: float = 0.3

    def __post_init__(self) -> None:
        if self.tolerance <= 0:
            raise ValueError("tolerance must be positive")
        if self.altitude <= 0:
            raise ValueError("altitude must be positive")
