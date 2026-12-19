import math
import numpy as np
from src.state import TractorState, OperatingMode
from src.path import generate_straight_segment, generate_turn


# COMPLETION PATH
def generate_completion_path(field, tractor):
    path = []
    w = tractor.working_width
    headland = 13
    lane_order = [5, 0, 2, 7, 9, 11, 13, 16, 18, 15, 19, 17, 14, 12, 10, 8, 6, 3, 1, 4]
    current_lane = 1
    current_y = headland
    direction = -1
    for lane in lane_order:
        x_start = w / 2 + current_lane * w
        x_end = w / 2 + lane * w
        radius = abs(x_end - x_start) / 2
        if radius < tractor.turning_radius:
            raise ValueError("Turning radius is too small")
        turn_depth = 15 if radius > 10 else 13
        if direction == -1:
            turn_y = turn_depth
            angle = -math.pi / 2
        else:
            turn_y = field.height - turn_depth
            angle = math.pi / 2
        # POSITIONING BEFORE TURN
        if abs(current_y - turn_y) > 1e-8:
            displacement = turn_y - current_y
            if displacement * direction > 0:
                positioning_mode = OperatingMode.MOVING
            else:
                positioning_mode = OperatingMode.REVERSING
            positioning = generate_straight_segment(
                tractor=tractor,
                x=x_start,
                y_start=current_y,
                y_end=turn_y,
                angle=angle,
                mode=positioning_mode,
            )
            path.extend(positioning)
        # TURN GENERATION
        turn = generate_turn(
            x_start=x_start, x_end=x_end, y=turn_y, direction=direction, n_points=100
        )
        for j, (tx, ty) in enumerate(turn):
            theta = np.pi * j / (len(turn) - 1)
            dx = (x_end - x_start) / 2 * np.sin(theta)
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
        direction *= -1
        # REVERSE AND WORKING COORDINATES
        if direction == 1:
            angle = math.pi / 2
            border_y = 0
            working_end = headland
        else:
            angle = -math.pi / 2
            border_y = field.height
            working_end = field.height - headland
        # REVERSE
        reverse_segment = generate_straight_segment(
            tractor=tractor,
            x=x_end,
            y_start=turn_y,
            y_end=border_y,
            angle=angle,
            mode=OperatingMode.REVERSING,
        )
        path.extend(reverse_segment)
        # WORKING
        working_segment = generate_straight_segment(
            tractor=tractor,
            x=x_end,
            y_start=border_y,
            y_end=working_end,
            angle=angle,
            mode=OperatingMode.WORKING,
        )
        path.extend(working_segment)
        current_lane = lane
        current_y = working_end
        if lane != lane_order[-1]:
            if direction == 1:
                transfer_end = field.height - headland
            else:
                transfer_end = headland
            transfer_segment = generate_straight_segment(
                tractor=tractor,
                x=x_end,
                y_start=current_y,
                y_end=transfer_end,
                angle=angle,
                mode=OperatingMode.MOVING,
            )
            path.extend(transfer_segment)
            current_y = transfer_end
    return path


# RETURN TO ENTRANCE
from src.forward_exit import generate_return_path


# OPTIMIZED COMPLETION PATH
def generate_optimized_completion_path(field, tractor, headland=13):
    path = []
    w = tractor.working_width
    current_lane = 1
    direction = -1

    bottom_routes = [
        (None, 5),
        (3, 1),
        (4, 2),
        (4, 6),
        (8, 10),
        (12, 14),
        (11, 9),
        (11, 13),
        (15, 18),
        (15, 19),
    ]
    top_routes = [
        (None, 17),
        (14, 12),
        (14, 16),
        (13, 15),
        (13, 11),
        (9, 7),
        (5, 3),
        (5, 8),
        (4, 0),
        (2, 4),
    ]

    # TURN GENERATION
    def add_turn(start_lane, end_lane, y, direction):
        x_start = w / 2 + start_lane * w
        x_end = w / 2 + end_lane * w
        radius = abs(x_end - x_start) / 2
        if radius < tractor.turning_radius:
            raise ValueError("Turning radius too small")
        turn = generate_turn(
            x_start=x_start, x_end=x_end, y=y, direction=direction, n_points=100
        )
        for j, (tx, ty) in enumerate(turn):
            theta = np.pi * j / (len(turn) - 1)
            dx = (x_end - x_start) / 2 * np.sin(theta)
            dy = direction * radius * np.cos(theta)
            angle = math.atan2(dy, dx)
            state = TractorState(
                x=tx,
                y=ty,
                angle=angle,
                speed=tractor.get_speed(OperatingMode.TURNING),
                mode=OperatingMode.TURNING,
            )
            path.append(state)

    # BOTTOM AND TOP COMPLETION
    for side, routes in [("bottom", bottom_routes), ("top", top_routes)]:
        if side == "bottom":
            turn_y = headland
            border_y = 0
        else:
            turn_y = field.height - headland
            border_y = field.height
        for intermediate_lane, target_lane in routes:

            if intermediate_lane is not None:
                add_turn(current_lane, intermediate_lane, turn_y, direction)
                direction *= -1
                current_lane = intermediate_lane

            add_turn(current_lane, target_lane, turn_y, direction)
            direction *= -1
            current_lane = target_lane
            x = w / 2 + current_lane * w
            angle = direction * math.pi / 2

            reverse_segment = generate_straight_segment(
                tractor=tractor,
                x=x,
                y_start=turn_y,
                y_end=border_y,
                angle=angle,
                mode=OperatingMode.REVERSING,
            )
            path.extend(reverse_segment)

            working_segment = generate_straight_segment(
                tractor=tractor,
                x=x,
                y_start=border_y,
                y_end=turn_y,
                angle=angle,
                mode=OperatingMode.WORKING,
            )
            path.extend(working_segment)

        if side == "bottom":
            x = w / 2 + current_lane * w
            transfer = generate_straight_segment(
                tractor=tractor,
                x=x,
                y_start=headland,
                y_end=field.height - headland,
                angle=math.pi / 2,
                mode=OperatingMode.MOVING,
            )
            path.extend(transfer)
    return path
