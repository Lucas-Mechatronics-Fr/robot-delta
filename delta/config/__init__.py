"""Configuration : quel robot ?"""

from .derived import Derived, derive
from .loader import ConfigError, load_config
from .schema import (
    IO,
    Assets,
    Axis,
    Geometry,
    Limits,
    Masses,
    Planner,
    RobotConfig,
    Transmission,
    Workspace,
)

__all__ = [
    "IO",
    "Assets",
    "Axis",
    "ConfigError",
    "Derived",
    "Geometry",
    "Limits",
    "Masses",
    "Planner",
    "RobotConfig",
    "Transmission",
    "Workspace",
    "derive",
    "load_config",
]
