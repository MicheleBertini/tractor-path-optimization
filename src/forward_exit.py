"""Forward exit for the square-field route. Angles are in radians."""

import math
from shapely.geometry import box
from src.state import TractorState, OperatingMode
from src.path import generate_straight_segment


def generate_return_path(field, tractor, last_state, headland=13):
    """Two tangent quarter circles followed by a straight gate crossing."""
    x, y = last_state.position
    gx, gy = field.entrance
    r = (x - gx) / 2
    end_y = y - 2 * r
    if (
        r < tractor.turning_radius
        or end_y < gy + tractor.length
        or abs(math.sin(last_state.angle) + 1) > 1e-8
    ):
        raise ValueError(
            "Forward exit requires a southbound approach with room for both arcs"
        )
    path = []
    mode = OperatingMode.TURNING
    n = max(50, math.ceil(math.pi * r / 0.4))
    for j in range(2 * n + 1):
        if j <= n:
            t = math.pi * j / (2 * n)
            px, py = x - r + r * math.cos(t), y - r * math.sin(t)
            angle = -math.pi / 2 - t
        else:
            t = math.pi * (j - n) / (2 * n)
            px, py = gx + r - r * math.sin(t), end_y + r * math.cos(t)
            angle = -math.pi + t
        path.append(
            TractorState(
                x=px, y=py, angle=angle, speed=tractor.get_speed(mode), mode=mode
            )
        )
    path.extend(
        generate_straight_segment(
            tractor, gx, end_y, gy, -math.pi / 2, OperatingMode.MOVING
        )
    )
    return path


def exit_start(field, tractor, path):
    """Only the final contiguous forward straight ending at the gate qualifies."""
    gx, gy = field.entrance
    i = len(path)
    if not i or math.dist(path[-1].position, field.entrance) > 1e-7:
        return i
    while i:
        s = path[i - 1]
        if (
            s.mode != OperatingMode.MOVING
            or s.speed <= 0
            or abs(s.x - gx) > 1e-7
            or s.y < gy - 1e-7
            or abs(math.sin(s.angle) + 1) > 1e-8
            or (i < len(path) and s.y < path[i].y)
        ):
            break
        i -= 1
    return i if i < len(path) and path[i].y >= gy + tractor.length else len(path)


def exit_boundary(field, tractor):
    gx, gy = field.entrance
    half = tractor.width / 2
    return field.geometry.union(
        box(gx - half, gy - tractor.length, gx + half, gy)
    ).buffer(1e-7)
