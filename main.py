"""Connects all parts: simulation loop, printed results and plots.

Run with: python main.py
"""

import matplotlib.pyplot as plt
import numpy as np

from config import DT, GOAL, GOAL_TOLERANCE, MAX_TIME, NOISE_STD, SEED
from controller import GoalController
from formulas import distance_and_heading_error, wrap_angle
from odometry import Encoder, Odometry
from robot import Robot

TRUE_COLOR = "#257de0"       # blue
ESTIMATED_COLOR = "#f47230"  # orange
RIGHT_COLOR = "#008a17"      # green
LEFT_COLOR = "#6a4ce2"       # violet


def save_state(history, time, robot, odometry, ticks_right, ticks_left):
    """Add the values of one moment to the history.

    Inputs: history (dictionary of lists), time [s], robot, odometry,
            ticks_right, ticks_left [ticks]
    Output: none (changes history)
    """
    history["time"].append(time)
    history["true_pose"].append(robot.pose)
    history["estimated_pose"].append(odometry.pose)
    history["true_w_right"].append(robot.w_right)
    history["true_w_left"].append(robot.w_left)
    history["estimated_w_right"].append(odometry.w_right)
    history["estimated_w_left"].append(odometry.w_left)
    history["ticks_right"].append(ticks_right)
    history["ticks_left"].append(ticks_left)


def run_simulation(goal, noise_std, seed):
    """Drive the robot to the goal. Opens no plots.

    Inputs:  goal (x, y) [m, m], noise_std [ticks per step],
             seed (start value of the random generator)
    Outputs: history (dictionary of lists, the first entry is the start),
             goal_reached (True or False, what the ROBOT believes)
    """
    random_generator = np.random.default_rng(seed)
    robot = Robot()
    encoder_right = Encoder(noise_std, random_generator)
    encoder_left = Encoder(noise_std, random_generator)
    odometry = Odometry()
    controller = GoalController()

    history = {
        "time": [],
        "true_pose": [],
        "estimated_pose": [],
        "true_w_right": [],
        "true_w_left": [],
        "estimated_w_right": [],
        "estimated_w_left": [],
        "ticks_right": [],
        "ticks_left": [],
    }
    save_state(history, 0.0, robot, odometry, 0, 0)

    step = 0
    while True:
        # 1. Decide, using only the estimated pose
        v, omega, goal_reached = controller.compute_command(odometry.pose, goal)

        # 2. Stop at the goal or when the time is over
        if goal_reached:
            break
        if step * DT >= MAX_TIME:
            print(f"WARNING: stopped after {MAX_TIME} s, goal not reached.")
            break

        # 3. Move the real robot
        robot.set_motion(v, omega)
        robot.step()

        # 4. Measure the wheels
        ticks_right = encoder_right.read(robot.w_right)
        ticks_left = encoder_left.read(robot.w_left)

        # 5. Update the estimated pose
        odometry.update(ticks_right, ticks_left)

        # 6. Save everything
        step += 1
        save_state(history, step * DT, robot, odometry, ticks_right, ticks_left)

    return history, goal_reached


def print_results(history, goal, goal_reached):
    """Print the result of one run.

    Inputs: history, goal (x, y) [m, m], goal_reached (True or False)
    Output: none (prints text; the headings are shown in degrees)
    """
    true_pose = history["true_pose"][-1]
    estimated_pose = history["estimated_pose"][-1]
    true_distance, _ = distance_and_heading_error(true_pose, goal)
    estimated_distance, _ = distance_and_heading_error(estimated_pose, goal)

    print("Goal reached (robot's belief):", "yes" if goal_reached else "no")
    print(f"Travel time:                {history['time'][-1]:.1f} s")
    for name, pose in [("true", true_pose), ("estimated", estimated_pose)]:
        x, y, theta = pose
        label = f"Final {name} pose:"
        print(f"{label:<27} x = {x:.3f} m, y = {y:.3f} m, "
              f"theta = {np.degrees(theta):.1f} deg")
    print(f"True distance to goal:      {true_distance:.3f} m")
    print(f"Estimated distance to goal: {estimated_distance:.3f} m")


def plot_paths(history, goal):
    """Figure 1: true and estimated path in the x-y plane.

    Inputs: history, goal (x, y) [m, m]
    Output: none (creates a figure)
    """
    # One row per time step, columns: x, y, theta
    true_poses = np.array(history["true_pose"])
    estimated_poses = np.array(history["estimated_pose"])

    _, axis = plt.subplots(figsize=(9, 7))
    for poses, name, color, line_style in [
        (true_poses, "True", TRUE_COLOR, "-"),
        (estimated_poses, "Estimated", ESTIMATED_COLOR, "--"),
    ]:
        axis.plot(poses[:, 0], poses[:, 1], line_style, color=color,
                  linewidth=2, label=f"{name} path")
        axis.plot(poses[-1, 0], poses[-1, 1], "o", color=color,
                  markersize=5, label=f"{name} end point")

        # Heading arrows: at every 10th time step
        arrows = poses[::10]
        axis.quiver(arrows[:, 0], arrows[:, 1],
                    np.cos(arrows[:, 2]), np.sin(arrows[:, 2]),
                    color=color, angles="xy", width=0.005, scale=16)

    axis.plot(0, 0, "ks", markersize=8, label="Start")
    axis.plot(goal[0], goal[1], "k+", markersize=8, label="Goal")
    circle_angles = np.linspace(0, 2 * np.pi, 100)
    axis.plot(goal[0] + GOAL_TOLERANCE * np.cos(circle_angles),
              goal[1] + GOAL_TOLERANCE * np.sin(circle_angles),
              "k-", linewidth=1, label="Goal tolerance")

    axis.set_aspect("equal", adjustable="datalim")
    axis.set_title("True path and estimated path (arrows = heading)")
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.grid(alpha=0.3)
    axis.legend()


def plot_over_time(history):
    """Figure 2: wheel speeds, position error and heading error over time.

    Input:  history
    Output: none (creates a figure)
    """
    time = history["time"]

    # Compare the two poses at every moment
    position_errors = []
    heading_errors = []
    for true_pose, estimated_pose in zip(history["true_pose"],
                                         history["estimated_pose"]):
        # The estimated position is used as the "goal" to get the distance
        distance, _ = distance_and_heading_error(true_pose, estimated_pose[:2])
        position_errors.append(distance)
        heading_error = wrap_angle(estimated_pose[2] - true_pose[2])
        heading_errors.append(np.degrees(heading_error))

    _, (axis_a, axis_b, axis_c) = plt.subplots(
        3, 1, sharex=True, figsize=(9, 9), layout="constrained")

    # The first entry is the start, before the first command: skip it here
    axis_a.plot(time[1:], history["estimated_w_right"][1:], "--",
                color=RIGHT_COLOR, linewidth=1, label="Right, estimated")
    axis_a.plot(time[1:], history["estimated_w_left"][1:], "--",
                color=LEFT_COLOR, linewidth=1, label="Left, estimated")
    axis_a.plot(time[1:], history["true_w_right"][1:], "-",
                color=RIGHT_COLOR, linewidth=2, label="Right, true")
    axis_a.plot(time[1:], history["true_w_left"][1:], "-",
                color=LEFT_COLOR, linewidth=2, label="Left, true")
    axis_a.set_title("a) Wheel speeds")
    axis_a.set_ylabel("Wheel speed [rad/s]")

    axis_b.plot(time, position_errors, color="black", linewidth=2,
                label="Position error")
    axis_b.set_title("b) Distance between true and estimated position")
    axis_b.set_ylabel("Position error [m]")

    axis_c.plot(time, heading_errors, color="black", linewidth=2,
                label="Heading error")
    axis_c.set_title("c) Heading error (estimated minus true)")
    axis_c.set_ylabel("Heading error [deg]")
    axis_c.set_xlabel("Time [s]")

    for axis in (axis_a, axis_b, axis_c):
        axis.grid(alpha=0.3)
        axis.legend()


if __name__ == "__main__":
    result_history, result_goal_reached = run_simulation(GOAL, NOISE_STD, SEED)
    print_results(result_history, GOAL, result_goal_reached)
    plot_paths(result_history, GOAL)
    plot_over_time(result_history)
    plt.show()
