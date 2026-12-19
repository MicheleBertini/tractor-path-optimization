from shapely.geometry import box
from shapely.affinity import rotate, translate
from src.state import OperatingMode


class Tractor:
    def __init__(
        self,
        length,
        width,
        working_width,
        turning_radius,
        fuel_working,
        fuel_turning,
        fuel_moving=0.002,
        fuel_reversing=0.004,
        speed_working=2.0,
        speed_turning=1.0,
        speed_moving=3.0,
        speed_reversing=0.8,
    ):
        self.length = length
        self.width = width
        self.working_width = working_width
        self.turning_radius = turning_radius
        self.fuel_working = fuel_working
        self.fuel_turning = fuel_turning
        self.fuel_moving = fuel_moving
        self.fuel_reversing = fuel_reversing
        self.speed_working = speed_working
        self.speed_turning = speed_turning
        self.speed_moving = speed_moving
        self.speed_reversing = speed_reversing

    # FUEL CONSUMPTION
    def working_fuel_consumption(self, distance):
        return distance * self.fuel_working

    def turning_fuel_consumption(self, distance):
        return distance * self.fuel_turning

    def fuel_consumption(self, distance, mode):
        fuel_rates = {
            OperatingMode.WORKING: self.fuel_working,
            OperatingMode.MOVING: self.fuel_moving,
            OperatingMode.TURNING: self.fuel_turning,
            OperatingMode.REVERSING: self.fuel_reversing,
            OperatingMode.STOPPED: 0.0,
        }
        return abs(distance) * fuel_rates[mode]

    # SPEED
    def get_speed(self, mode):
        speeds = {
            OperatingMode.WORKING: self.speed_working,
            OperatingMode.MOVING: self.speed_moving,
            OperatingMode.TURNING: self.speed_turning,
            OperatingMode.REVERSING: -self.speed_reversing,
            OperatingMode.STOPPED: 0.0,
        }
        return speeds[mode]

    # TRACTOR GEOMETRY
    def get_geometry(self, x, y, angle):
        tractor_shape = box(0, -self.width / 2, self.length, self.width / 2)
        tractor_shape = rotate(tractor_shape, angle, origin=(0, 0), use_radians=True)
        tractor_shape = translate(tractor_shape, xoff=x, yoff=y)
        return tractor_shape
