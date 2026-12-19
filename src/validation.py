"""Sampled footprint and heading checks."""

from math import atan2, cos, sin, hypot, asin, degrees, pi, ceil, isfinite


def audit_path(field, tractor, path, min_radius=5.0, step=0.25):
    """Infer heading from signed speed and chord direction.
    The initial state owns each segment. Report original zero-based indices.
    This is a sampled diagnostic, not a continuous curvature proof.
    """
    if not (min_radius > 0 and step > 0):
        raise ValueError("Radius and sample spacing must be positive")
    states = list(path)
    from src.forward_exit import exit_start, exit_boundary

    gate = exit_boundary(field, tractor)
    first_exit = exit_start(field, tractor, states)
    boundary = field.geometry.buffer(1e-7)
    outside, bends, unknown, coarse = [], [], [], []
    previous = None
    samples = segments = 0
    for i, (a, b) in enumerate(zip(states, states[1:])):
        dx, dy = b.x - a.x, b.y - a.y
        d = hypot(dx, dy)
        if not all(map(isfinite, (d, a.speed))):
            raise ValueError(f"Non-finite value on segment {i}")
        if d <= 1e-8:
            continue
        segments += 1
        if a.speed == 0:
            unknown.append(i)
            previous = None
            continue
        angle = atan2(dy, dx) + (pi if a.speed < 0 else 0)
        angle = atan2(sin(angle), cos(angle))
        # A circular chord differs from its tangent by asin(d / (2R)).
        if d >= 2 * min_radius:
            coarse.append(i)
        limit = asin(min(1.0, d / (2 * min_radius)))
        if previous is not None:
            old, old_limit = previous
            delta = abs(atan2(sin(angle - old), cos(angle - old)))
            if delta > old_limit + limit + 1e-6:
                bends.append(
                    (i, round(degrees(delta), 3), round(degrees(old_limit + limit), 3))
                )
        previous = angle, limit
        n = ceil(d / step)
        for k in range(n + 1):
            x, y = a.x + dx * k / n, a.y + dy * k / n
            shape = tractor.get_geometry(x, y, angle)
            samples += 1
            if not (gate if i >= first_exit else boundary).covers(shape):
                outside.append((i, round(float(x), 3), round(float(y), 3)))
    if not segments:
        raise ValueError("Route contains no motion")
    result = dict(
        samples=samples,
        outside=outside,
        suspect_turns=bends,
        zero_speed=unknown,
        long_chords=coarse,
    )
    return result


def passed(report):
    return not any(
        report[key] for key in ("outside", "suspect_turns", "zero_speed", "long_chords")
    )
