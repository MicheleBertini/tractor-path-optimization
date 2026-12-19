from enum import Enum
from dataclasses import dataclass
import math


# TRACTOR OPERATING MODES
class OperatingMode(Enum):
    WORKING = "Working"
    MOVING = "Moving"
    TURNING = "Turning"
    REVERSING = "Reversing"
    STOPPED = "Stopped"


# TRACTOR STATE
@dataclass
class TractorState:
    x: float
    y: float
    angle: float
    speed: float
    mode: OperatingMode

    @property
    def plow_active(self):
        return self.mode == OperatingMode.WORKING

    @property
    def position(self):
        return self.x, self.y

    @property
    def angle_degrees(self):
        return math.degrees(self.angle)

    @property
    def is_reversing(self):
        return self.mode == OperatingMode.REVERSING
