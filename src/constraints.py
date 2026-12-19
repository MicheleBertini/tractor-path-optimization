import math


def check_field_boundary(field, tractor, path):
    violations = []
    for i in range(len(path) - 1):
        x1, y1 = path[i]
        x2, y2 = path[i + 1]
        if math.dist((x1, y1), (x2, y2)) < 1e-9:
            continue
        angle = math.atan2(y2 - y1, x2 - x1)
        tractor_shape = tractor.get_geometry(x1, y1, angle)
        if not field.geometry.covers(tractor_shape):
            violations.append((x1, y1, angle))
    if len(path) >= 2 and "angle" in locals():
        x, y = path[-1]
        tractor_shape = tractor.get_geometry(x, y, angle)
        if not field.geometry.covers(tractor_shape):
            violations.append((x, y, angle))
    return violations
