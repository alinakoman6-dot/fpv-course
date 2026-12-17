from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from fpv_course.core.safety import SafetyVerdict

ResultCallback = Callable[[bool, str], None]

GUIDED_MODE = 4
LAND_MODE = 9


class VehicleInterface(ABC):
    @abstractmethod
    def readiness(self) -> Tuple[bool, List[str]]:
        raise NotImplementedError

    @abstractmethod
    def prearm_check(self, done: ResultCallback) -> None:
        raise NotImplementedError

    @abstractmethod
    def set_mode(self, mode: int, done: ResultCallback) -> None:
        raise NotImplementedError

    @abstractmethod
    def arm(self, done: ResultCallback) -> None:
        raise NotImplementedError

    @abstractmethod
    def takeoff(self, altitude: float, done: ResultCallback) -> None:
        raise NotImplementedError

    @abstractmethod
    def send_velocity(self, vx: float, vy: float, vz: float) -> None:
        raise NotImplementedError

    @abstractmethod
    def position(self) -> Optional[Tuple[float, float, float]]:
        raise NotImplementedError

    @property
    @abstractmethod
    def armed(self) -> bool:
        raise NotImplementedError

    @property
    @abstractmethod
    def flying(self) -> bool:
        raise NotImplementedError


@dataclass
class NavCommand:
    vx: float
    vy: float
    stamp: float
    state: str = ""


@dataclass
class PlannerStatus:
    status: str
    stamp: float
    reason: str = ""
    no_path_for: Optional[float] = None


class MissionIO(ABC):
    @abstractmethod
    def now(self) -> float:
        raise NotImplementedError

    @abstractmethod
    def publish_goal(self, index: int, target: Tuple[float, float]) -> None:
        raise NotImplementedError

    @abstractmethod
    def cancel_goal(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def nav_command(self) -> Optional[NavCommand]:
        raise NotImplementedError

    @abstractmethod
    def planner_status(self) -> Optional[PlannerStatus]:
        raise NotImplementedError

    @abstractmethod
    def safety(self) -> Optional[SafetyVerdict]:
        raise NotImplementedError

    @abstractmethod
    def emit(self, event: str, **data) -> None:
        raise NotImplementedError

    def system_readiness(self) -> List[str]:
        return []

    def log(self, level: str, message: str) -> None:
        pass
