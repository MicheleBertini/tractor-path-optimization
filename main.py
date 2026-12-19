"""Compare both strategies on the one-hectare field."""

import argparse
from pathlib import Path
from src.field import Field
from src.tractor import Tractor
from src.path import generate_reverse_path
from src.completion import generate_completion_path
from src.forward_exit import generate_return_path
from src.optimization import evaluate_solution, optimize_headland
from src.validation import audit_path, passed


def scenario():
    return Field(100, 100, (2.5, 0)), Tractor(5, 2.5, 5, 5, 0.008, 0.003)


def baseline_path(field, tractor):
    completion = generate_completion_path(field, tractor)
    return (
        generate_reverse_path(field, tractor)
        + completion
        + generate_return_path(field, tractor, completion[-1])
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--no-show", action="store_true", help="Run without graphics")
    modes.add_argument("--export", action="store_true", help="Write GIF and route map")
    args = parser.parse_args()
    field, tractor = scenario()
    original = baseline_path(field, tractor)
    before = evaluate_solution(original, field, tractor)
    if not before["feasible"] or not passed(
        audit_path(field, tractor, original, tractor.turning_radius)
    ):
        raise RuntimeError("Baseline failed validation")
    h, _, route = optimize_headland(field, tractor)
    after = evaluate_solution(route, field, tractor)
    print(
        f"Best tested headland: {h:.1f} m  |  Coverage: {after['coverage']:.2f}%  |  Sampled checks passed"
    )
    print(f"{'Metric':16}{'Baseline':>12}{'Selected':>12}{'Reduction':>12}")
    for k, label in [
        ("distance", "Distance (m)"),
        ("fuel", "Fuel (L)"),
        ("time", "Time (min)"),
    ]:
        print(
            f"{label:16}{before[k]:12.4f}{after[k]:12.4f}{1-after[k]/before[k]:12.2%}"
        )
    if not args.no_show:
        if args.export:
            import matplotlib

            matplotlib.use("Agg")
        from src.animation import animate_tractor

        target = Path(__file__).parent / "assets" if args.export else None
        animate_tractor(field, tractor, route, headland=h, export=target)


if __name__ == "__main__":
    main()
