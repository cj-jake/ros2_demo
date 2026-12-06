"""Evaluate one request against feedback. A denial requires stop/cancel by the driver."""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class Feedback:
    drivers_connected: bool
    estop_clear: bool
    camera_stamp: float
    scan_stamp: float
    state_stamp: float  # oldest contributing joint, odometry and interlock sample
    front_clearance_m: float
    arm_stowed: bool
    base_stopped: bool  # measured translation AND rotation within calibrated tolerances
    depth_valid: bool = True


def denial(command: str, feedback: Feedback, now: float, *, max_age_s: float,
           stop_distance_m: float) -> str | None:
    """None means these preconditions hold; it never means execution succeeded.

    All stamps are source measurement times in the same clock domain as `now`.
    This gate only models forward base motion and arm motion on a stopped base.
    """
    if command not in ("base_forward", "arm_move"):
        return "unsupported_command"
    if not all(isfinite(x) and x > 0 for x in (max_age_s, stop_distance_m)):
        return "invalid_limits"
    if feedback.drivers_connected is not True:
        return "driver_disconnected"
    if feedback.estop_clear is not True:
        return "estop"
    for name, stamp in (("camera", feedback.camera_stamp), ("scan", feedback.scan_stamp),
                        ("state", feedback.state_stamp)):
        if not 0 <= now - stamp <= max_age_s:
            return f"stale_{name}"
    if not isfinite(feedback.front_clearance_m) or feedback.front_clearance_m <= stop_distance_m:
        return "obstacle"
    if command == "base_forward" and feedback.arm_stowed is not True:
        return "arm_not_stowed"
    if command == "arm_move" and feedback.base_stopped is not True:
        return "base_moving"
    if command == "arm_move" and feedback.depth_valid is not True:
        return "invalid_depth"
    return None


def main():
    import argparse
    from .calibration import read_calibration

    parser = argparse.ArgumentParser(description="Check an offline calibration manifest.")
    parser.add_argument("--calibration", required=True)
    args = parser.parse_args()
    try:
        read_calibration(args.calibration)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.exit(2, f"calibration rejected: {exc}\n")
    parser.exit(2, "driver interlock: offline verifier has no hardware drivers; use ROS bringup\n")


if __name__ == "__main__":
    main()
