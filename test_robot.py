"""Tests. Run with: python test_robot.py

Each test uses assert: if a check is wrong, Python stops with an error.
"""

import numpy as np

from config import GOAL, GOAL_TOLERANCE, SEED
from controller import GoalController
from formulas import (
    distance_and_heading_error,
    forward_kinematics,
    integrate_pose,
    inverse_kinematics,
)
from main import run_simulation


def assert_close(result, expected, tolerance=1e-6):
    """Check that all numbers in result are within tolerance of expected."""
    assert np.allclose(result, expected, rtol=0, atol=tolerance), (
        f"got {result}, expected {expected}"
    )


def test_1_forward_kinematics_curve():
    """Wheels 12 and 8 rad/s give v = 0.5 m/s, omega = 1.0 rad/s."""
    assert_close(forward_kinematics(12, 8), (0.5, 1.0))


def test_2_forward_kinematics_turn_on_the_spot():
    """Opposite wheel speeds give v = 0 and only turning."""
    assert_close(forward_kinematics(4, -4), (0.0, 2.0))


def test_3_inverse_kinematics():
    """v = 0.5 m/s, omega = 1.0 rad/s need wheels 12 and 8 rad/s."""
    assert_close(inverse_kinematics(0.5, 1.0), (12, 8))


def test_4_inverse_then_forward():
    """Inverse, then forward kinematics gives back the original motion."""
    for v, omega in [(0.5, 1.0), (0.3, -0.7), (0.0, 1.5), (-0.2, 0.4)]:
        w_right, w_left = inverse_kinematics(v, omega)
        assert_close(forward_kinematics(w_right, w_left), (v, omega))


def test_5_integrate_pose():
    """10 steps on a left curve end at about (0.421, 0.230, 1.0)."""
    pose = (0.0, 0.0, 0.0)
    for _ in range(10):
        pose = integrate_pose(pose, 0.5, 1.0)
    assert_close(pose, (0.421, 0.230, 1.0), tolerance=0.001)


def test_6_controller():
    """Goal ahead: drive straight. Goal at the left: turn on the spot."""
    controller = GoalController()
    start = (0.0, 0.0, 0.0)

    v, omega, goal_reached = controller.compute_command(start, (2.0, 0.0))
    assert_close((v, omega), (0.5, 0.0))
    assert not goal_reached

    v, omega, goal_reached = controller.compute_command(start, (0.0, 2.0))
    assert_close((v, omega), (0.0, 1.5))
    assert not goal_reached


def test_7_reaches_goals_without_noise():
    """Without noise the TRUE robot ends within 0.06 m of every goal."""
    for goal in [(3.0, 2.0), (-2.0, 1.0), (0.0, -2.0), (-3.0, 0.0)]:
        history, goal_reached = run_simulation(goal, noise_std=0.0, seed=SEED)
        distance, _ = distance_and_heading_error(history["true_pose"][-1], goal)
        print(f"    goal {goal}: true distance {distance:.4f} m")
        assert goal_reached
        assert distance < 0.06


def test_8_noise_estimated_distance():
    """With noise the ESTIMATED distance is within the tolerance.

    The true distance is only printed. It may be larger: this is expected.
    """
    history, goal_reached = run_simulation(GOAL, noise_std=2.0, seed=SEED)
    estimated, _ = distance_and_heading_error(history["estimated_pose"][-1], GOAL)
    true, _ = distance_and_heading_error(history["true_pose"][-1], GOAL)
    print(f"    estimated distance {estimated:.4f} m, true distance {true:.4f} m")
    assert goal_reached
    assert estimated < GOAL_TOLERANCE


if __name__ == "__main__":
    tests = [
        test_1_forward_kinematics_curve,
        test_2_forward_kinematics_turn_on_the_spot,
        test_3_inverse_kinematics,
        test_4_inverse_then_forward,
        test_5_integrate_pose,
        test_6_controller,
        test_7_reaches_goals_without_noise,
        test_8_noise_estimated_distance,
    ]
    for test in tests:
        test()
        print("PASS", test.__name__)
    print(f"All {len(tests)} tests passed.")
