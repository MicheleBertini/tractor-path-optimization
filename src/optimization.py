import math
import numpy as np
from src.path import generate_reverse_path
from src.completion import generate_optimized_completion_path, generate_return_path
from src.validation import audit_path, passed
from shapely.geometry import box
from shapely.ops import unary_union
from src.path import calculate_path_statistics
from src.state import OperatingMode


# COVERAGE CALCULATION
def calculate_coverage(path, field, tractor):
    worked_areas = []
    half_width = tractor.working_width / 2
    for current, following in zip(path, path[1:]):
        if not current.plow_active:
            continue
        x1, y1 = current.position
        x2, y2 = following.position
        distance = math.dist(current.position, following.position)
        if distance < 1e-8:
            continue
        if abs(x2 - x1) < 1e-8:
            area = box(x1 - half_width, min(y1, y2), x1 + half_width, max(y1, y2))
        elif abs(y2 - y1) < 1e-8:
            area = box(min(x1, x2), y1 - half_width, max(x1, x2), y1 + half_width)
        else:
            raise ValueError("Diagonal working segments not supported yet")
        worked_areas.append(area)
    covered = unary_union(worked_areas)
    covered = covered.intersection(field.geometry)
    return covered.area


# SOLUTION EVALUATION
def evaluate_solution(path, field, tractor):
    if len(path) < 2:
        raise ValueError("Invalid path")
    distances, fuel, time = calculate_path_statistics(path, tractor)
    total_distance = sum(distances.values())
    covered_area = calculate_coverage(path, field, tractor)
    coverage = (covered_area / field.area()) * 100
    violations = 0
    from src.forward_exit import exit_start, exit_boundary

    gate = exit_boundary(field, tractor)
    first_exit = exit_start(field, tractor, path)
    for idx, state in enumerate(path):
        shape = tractor.get_geometry(state.x, state.y, state.angle)
        if not (gate if idx >= first_exit else field.geometry).covers(shape):
            violations += 1
    start_error = math.dist(path[0].position, field.entrance)
    closure_error = math.dist(path[-1].position, field.entrance)
    distance_efficiency = (distances[OperatingMode.WORKING] / total_distance) * 100
    minimum_fuel = field.area() / tractor.working_width * tractor.fuel_working
    fuel_efficiency = (minimum_fuel / fuel) * 100
    feasible = (
        violations == 0
        and start_error < 1e-6
        and closure_error < 1e-6
        and coverage >= 99.999999
    )
    return {
        "distance": total_distance,
        "fuel": fuel,
        "time": time / 60,
        "coverage": coverage,
        "violations": violations,
        "closure_error": closure_error,
        "distance_efficiency": distance_efficiency,
        "fuel_efficiency": fuel_efficiency,
        "feasible": feasible,
    }


# OBJECTIVE FUNCTION
def objective_function(path, field, tractor):
    results = evaluate_solution(path, field, tractor)
    if not results["feasible"]:
        return math.inf
    return results["fuel"]


# OPTIMIZED PATH GENERATION
def build_optimized_path(field, tractor, headland):
    reverse = generate_reverse_path(field, tractor, headland=headland)
    completion = generate_optimized_completion_path(field, tractor, headland=headland)
    return_path = generate_return_path(
        field, tractor, completion[-1], headland=headland
    )
    return reverse + completion + return_path


# HEADLAND GRID SEARCH
def optimize_headland(field, tractor):
    """Audit only candidates that can improve the incumbent."""
    best = None
    for h in np.arange(10, 15.1, 0.5):
        path = build_optimized_path(field, tractor, h)
        fuel = objective_function(path, field, tractor)
        if not math.isfinite(fuel) or (best and fuel >= best[1]):
            continue
        if passed(audit_path(field, tractor, path, tractor.turning_radius)):
            best = (h, fuel, path)
    if best is None:
        raise ValueError("No feasible solution found")
    return best
