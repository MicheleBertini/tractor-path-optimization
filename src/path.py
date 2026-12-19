import math
import numpy as np
from src.state import TractorState, OperatingMode


def generate_serpentine_path(field, tractor):
    path = []
    w = tractor.working_width
    N = math.ceil(field.width / w)
    for i in range(N):
        x = w / 2 + i * w
        if i % 2 == 0:
            path.append((x, 0))
            path.append((x, field.height))
        else:
            path.append((x, field.height))
            path.append((x, 0))
    path.append(field.entrance)
    return path


def calculate_distances(path):
    working_distance = 0
    turning_distance = 0
    for i in range(len(path) - 1):
        x1, y1 = path[i]
        x2, y2 = path[i + 1]

        distance = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
        if x1 == x2:
            working_distance += distance
        else:
            turning_distance += distance
    return working_distance, turning_distance


def generate_turn(x_start, x_end, y, direction, n_points=100):
    x_center = (x_start + x_end) / 2
    radius = abs(x_end - x_start) / 2
    theta = np.linspace(0, np.pi, n_points)
    x_coords = x_center - (x_end - x_start) / 2 * np.cos(theta)
    y_coords = y + direction * radius * np.sin(theta)
    turn = list(zip(x_coords, y_coords))
    return turn


def generate_curved_path(field, tractor):
    path = []
    w = tractor.working_width
    headland = 13
    y_bottom = headland
    y_top = field.height - headland
    lane_order = [0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 15, 19, 17, 13, 11, 9, 7, 5, 3, 1]
    path.append(field.entrance)
    for i, lane in enumerate(lane_order):
        x = w / 2 + lane * w
        if i % 2 == 0:
            y_start = y_bottom
            y_end = y_top
            direction = 1
        else:
            y_start = y_top
            y_end = y_bottom
            direction = -1
        y_coords = np.linspace(y_start, y_end, 100)
        for y in y_coords:
            path.append((x, y))
        if i < len(lane_order) - 1:
            next_lane = lane_order[i + 1]
            x_next = w / 2 + next_lane * w
            radius = abs(x_next - x) / 2
            if radius < tractor.turning_radius:
                raise ValueError("Turning radius too small")
            turn = generate_turn(
                x_start=x, x_end=x_next, y=y_end, direction=direction, n_points=50
            )
            path.extend(turn[1:])
    return path


# STRAIGHT SEGMENT GENERATION
def generate_straight_segment(tractor, x, y_start, y_end, angle, mode):
    segment = []
    distance = abs(y_end - y_start)
    n_points = max(2, int(distance * 2) + 1)
    y_coords = np.linspace(y_start, y_end, n_points)
    for y in y_coords:
        state = TractorState(
            x=x, y=y, angle=angle, speed=tractor.get_speed(mode), mode=mode
        )
        segment.append(state)
    return segment


# PATH GENERATION WITH REVERSE
def generate_reverse_path(field, tractor, headland=13):
    path = []
    w = tractor.working_width
    y_bottom = headland
    y_top = field.height - headland
    lane_order = [0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 15, 19, 17, 13, 11, 9, 7, 5, 3, 1]
    for i, lane in enumerate(lane_order):
        x = w / 2 + lane * w
        if i % 2 == 0:
            angle = math.pi / 2
            y_start = 0
            y_end = y_top
            reverse_start = y_bottom
            reverse_end = 0
            direction = 1
        else:
            angle = -math.pi / 2
            y_start = field.height
            y_end = y_bottom
            reverse_start = y_top
            reverse_end = field.height
            direction = -1
        # REVERSE
        if i > 0:
            reverse_segment = generate_straight_segment(
                tractor=tractor,
                x=x,
                y_start=reverse_start,
                y_end=reverse_end,
                angle=angle,
                mode=OperatingMode.REVERSING,
            )
            path.extend(reverse_segment)
        # WORKING
        working_segment = generate_straight_segment(
            tractor=tractor,
            x=x,
            y_start=y_start,
            y_end=y_end,
            angle=angle,
            mode=OperatingMode.WORKING,
        )
        path.extend(working_segment)
        # TURNING
        if i < len(lane_order) - 1:
            next_lane = lane_order[i + 1]
            x_next = w / 2 + next_lane * w
            radius = abs(x_next - x) / 2
            if radius < tractor.turning_radius:
                raise ValueError("Turning radius is too small")
            turn = generate_turn(
                x_start=x, x_end=x_next, y=y_end, direction=direction, n_points=100
            )
            for j, (tx, ty) in enumerate(turn):
                theta = np.pi * j / (len(turn) - 1)
                dx = (x_next - x) / 2 * np.sin(theta)
                dy = direction * radius * np.cos(theta)
                turn_angle = math.atan2(dy, dx)
                state = TractorState(
                    x=tx,
                    y=ty,
                    angle=turn_angle,
                    speed=tractor.get_speed(OperatingMode.TURNING),
                    mode=OperatingMode.TURNING,
                )
                path.append(state)
    return path


# PATH STATISTICS
def calculate_path_statistics(path, tractor):
    distances = {mode: 0.0 for mode in OperatingMode}
    total_fuel = 0.0
    total_time = 0.0
    for i in range(len(path) - 1):
        current = path[i]
        following = path[i + 1]
        distance = math.dist(current.position, following.position)
        if distance < 1e-8:
            continue
        mode = current.mode
        distances[mode] += distance
        total_fuel += tractor.fuel_consumption(distance, mode)
        if abs(current.speed) > 0:
            total_time += distance / abs(current.speed)
    return distances, total_fuel, total_time
