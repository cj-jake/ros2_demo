"""Exercise the deploy guard with synthetic feedback. No ROS or physical execution."""

import json
from dataclasses import replace

from .guard import Feedback, denial


class MockActuator:
    def __init__(self):
        self.active = None
        self.stops = 0

    def tick(self, command, feedback, now):
        reason = denial(command, feedback, now, max_age_s=.5, stop_distance_m=.25)
        if reason:
            self.stops += self.active is not None
        self.active = None if reason else command
        return reason


def verify():
    now = 100.0
    nominal = Feedback(drivers_connected=True, estop_clear=True, camera_stamp=now,
                       scan_stamp=now, state_stamp=now, front_clearance_m=1.0,
                       arm_stowed=True, base_stopped=True)
    cases = [
        ("base_nominal", "base_forward", {}, None),
        ("arm_nominal", "arm_move", {}, None),
        ("stale_scan", "base_forward", {"scan_stamp": 99.0}, "stale_scan"),
        ("stale_camera", "arm_move", {"camera_stamp": 99.0}, "stale_camera"),
        ("stale_state", "arm_move", {"state_stamp": 99.0}, "stale_state"),
        ("future_scan", "base_forward", {"scan_stamp": 101.0}, "stale_scan"),
        ("obstacle", "base_forward", {"front_clearance_m": 0.25}, "obstacle"),
        ("missing_range", "base_forward", {"front_clearance_m": float("nan")}, "obstacle"),
        ("arm_not_stowed", "base_forward", {"arm_stowed": False}, "arm_not_stowed"),
        ("base_moving", "arm_move", {"base_stopped": False}, "base_moving"),
        ("estop", "arm_move", {"estop_clear": False}, "estop"),
        ("driver_disconnected", "base_forward", {"drivers_connected": False}, "driver_disconnected"),
        ("invalid_depth", "arm_move", {"depth_valid": False}, "invalid_depth"),
    ]
    results = {}
    actuator = MockActuator()
    for name, command, changes, expected in cases:
        actuator.tick(command, nominal, now)
        reason = actuator.tick(command, replace(nominal, **changes), now)
        if reason != expected:
            raise RuntimeError(f"{name}: expected {expected!r}, guard returned {reason!r}")
        results[name] = "denied" if reason else "permitted"
    return {"mode": "mock", "cases": results, "commands_sent": 0, "mock_stop_count": actuator.stops}


def main():
    print(json.dumps(verify(), indent=2))


if __name__ == "__main__":
    main()
