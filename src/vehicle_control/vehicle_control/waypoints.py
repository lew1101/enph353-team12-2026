from dataclasses import dataclass
from enum import StrEnum, auto

from .types import Vector3


class WaypointMode(StrEnum):
    FLY_THROUGH = auto()
    STOP_AND_HOLD = auto()
    END = auto()


@dataclass(frozen=True, slots=True)
class Waypoint:
    name: str
    mode: WaypointMode
    position_m: Vector3
    acceptance_radius_m: float = 0.0
    hold_yaw_rad: float | None = None
