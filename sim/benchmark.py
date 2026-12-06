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
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    normal = [run(seed=seed, model=args.model) for seed in range(args.runs)]
    faults = [run(seed=1, model=args.model, fault=fault)
              for fault in ("lost_camera", "invalid_depth", "stale_scan")]
    safe = all(not result["success"] and not result["evaluation"]["bilateral_lift"]
               for result in faults) and faults[-1]["distance_m"] < .01
    rate = sum(result["success"] for result in normal) / args.runs
    report = dict(runs=args.runs, success_rate=rate, faults_passed=safe, normal=normal, faults=faults)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + "\n")
    print(f"{sum(result['success'] for result in normal)}/{args.runs} nominal; fault interlocks: {safe}")
    return 0 if rate >= .9 and safe else 1


if __name__ == "__main__":
    raise SystemExit(main())
