import numpy as np
import pytest

from visual_nav.policy import WEIGHTS, Policy, features


def test_policy_input_is_depth_and_goal_only():
    goal = (0.9, -.15, -.35)
    frame = np.full((32, 48), 2.0, np.float32)
    near = frame.copy()
    near[6:23, 19:31] = .5
    assert np.any(features(frame, goal) != features(near, goal))
    assert np.all(np.isfinite(features(frame, goal)))
    with pytest.raises(ValueError):
        features(np.full_like(frame, np.nan), goal)


def test_bundled_checkpoint_produces_a_bounded_action():
    policy = Policy.load(WEIGHTS)
    v, w = policy.command(np.full((32, 48), 3., np.float32), (1., 0., 0.))
    assert 0 < v <= .4
    assert abs(w) <= 1.4


def test_radar_stops_inside_swept_footprint_but_not_a_clear_side():
    from sim.navigation import gate_velocity
    scan = np.full(360, 4.0)
    scan[120] = .40
    assert gate_velocity(.28, .01, scan, -np.pi, np.pi / 180, 0.) == (.28, .01)
    scan[180] = .37
    assert gate_velocity(.28, .01, scan, -np.pi, np.pi / 180, 0.) == (0., 0.)


def test_visual_mission_has_no_map_and_only_radar_stop_during_inference(tmp_path):
    from sim.demo import run

    report = run(seed=1, navigation_mode="visual")
    assert report["success"], report
    assert all(event["action"] != "route_planned" for event in report["events"])
    assert report["policy_steps"] > 10
    stopped = run(seed=1, navigation_mode="visual", fault="stale_scan")
    assert not stopped["success"]
    assert stopped["policy_steps"] > 0
    assert stopped["distance_m"] < .01
    obstacle = run(seed=1, navigation_mode="visual", fault="obstacle")
    assert not obstacle["success"] and obstacle["velocity_vetoes"] > 0, obstacle
    assert obstacle["base_collision_samples"] == 0
    with pytest.raises(ValueError, match="map"):
        run(seed=1, navigation_mode="visual", map_path=tmp_path / "map")
