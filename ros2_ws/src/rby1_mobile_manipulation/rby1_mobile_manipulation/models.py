"""Transport-independent commands and controller flags."""
from dataclasses import dataclass
from typing import Any, Optional
import numpy as np


@dataclass(frozen=True)
class ControlOptions:
    torso_z: bool = True
    torso_yaw: bool = True
    fixed_base: bool = False


@dataclass(frozen=True)
class ControlCommand:
    right_arm: np.ndarray
    torso: Optional[np.ndarray]
    vx: float
    wz: float
    status: dict[str, Any]
