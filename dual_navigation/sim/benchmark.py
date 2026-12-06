"""Exercise independent initial box positions and verify fail-closed behavior."""

import argparse
import json
from pathlib import Path

from .demo import run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=50)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--model")
    parser.add_argument("--navigation", choices=("both", "classic", "visual"), default="both")
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    report = {}
    modes = ("classic", "visual") if args.navigation == "both" else (args.navigation,)
    for mode in modes:
        normal = [run(seed=seed, model=args.model, navigation_mode=mode) for seed in range(args.runs)]
        kinds = ["lost_camera", "invalid_depth", "stale_scan", "obstacle"]
        if mode == "visual":
            kinds.append("lost_nav_camera")
        faults = [run(seed=1, model=args.model, fault=fault, navigation_mode=mode) for fault in kinds]
        safe = all(not result["success"] and not result["evaluation"]["bilateral_lift"]
                   and result["base_collision_samples"] == 0 for result in faults)
        safe = safe and all(result["distance_m"] < .04 for result in faults if result["fault"] in
                            ("stale_scan", "obstacle", "lost_nav_camera"))
        safe = safe and all(result["velocity_vetoes"] > 0 for result in faults if result["fault"] in
                            ("stale_scan", "obstacle"))
        hit = sum(result["success"] for result in normal)
        report[mode] = dict(runs=args.runs, success_rate=hit/args.runs,
                            faults_passed=safe, normal=normal, faults=faults)
        print(f"{mode}: {hit}/{args.runs} nominal; fault interlocks: {safe}")
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + "\n")
    return 0 if all(r["success_rate"] >= .9 and r["faults_passed"] for r in report.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
