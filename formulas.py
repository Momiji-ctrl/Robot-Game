"""All formulas of the project. Pure functions: inputs in, result out.

Pose = (x, y, theta) in [m, m, rad]. Positive omega = turning left.
"""

import numpy as np

from config import DT, L, N, R


def inverse_kinematics(v, omega):
    """Robot motion -> wheel speeds.

    Formula: w_right = (v + omega*L) / R
             w_left  = (v - omega*L) / R
    Inputs:  v [m/s], omega [rad/s]
    Outputs: w_right, w_left [rad/s]
    """
    w_right = (v + omega * L) / R
    w_left = (v - omega * L) / R
    return w_right, w_left


def forward_kinematics(w_right, w_left):
    """Wheel speeds -> robot motion.

    Formula: v     = (R*w_right + R*w_left) / 2
             omega = (R*w_right - R*w_left) / (2*L)
    Inputs:  w_right, w_left [rad/s]
    Outputs: v [m/s], omega [rad/s]
    """
    v = (R * w_right + R * w_left) / 2
    omega = (R * w_right - R * w_left) / (2 * L)
    return v, omega


def integrate_pose(pose, v, omega):
    """Move a pose forward by one time step DT.

    Formula: x     = x + v*DT*cos(theta + omega*DT/2)
             y     = y + v*DT*sin(theta + omega*DT/2)
             theta = theta + omega*DT
    The heading in the MIDDLE of the step is used for x and y.
    Inputs:  pose (x, y, theta) [m, m, rad], v [m/s], omega [rad/s]
    Output:  new pose (x, y, theta) [m, m, rad]
    """
    x, y, theta = pose
    middle_heading = theta + omega * DT / 2  # uses the OLD theta
    x = x + v * DT * np.cos(middle_heading)
    y = y + v * DT * np.sin(middle_heading)
    theta = theta + omega * DT
    return x, y, theta


def wheel_speed_to_ticks(w):
    """Wheel speed -> exact encoder ticks in one time step (not rounded).

    Formula: ticks = N*w*DT / (2*pi)
    Input:   w [rad/s]
    Output:  ticks in one step [ticks], a decimal number
    """
    return N * w * DT / (2 * np.pi)


def ticks_to_wheel_speed(n):
    """Encoder ticks in one time step -> wheel speed.

    Formula: w = 2*pi*n / (N*DT)
    Input:   n [ticks]
    Output:  w [rad/s]
    """
    return 2 * np.pi * n / (N * DT)


def wrap_angle(angle):
    """Give the same angle within -pi..pi.

    Formula: atan2(sin(angle), cos(angle))
    Input:   angle [rad]
    Output:  same direction, within -pi..pi [rad]
    """
    return np.arctan2(np.sin(angle), np.cos(angle))


def distance_and_heading_error(pose, goal):
    """How far away the goal is, and how far the robot must turn to face it.

    Formula: dx = goal_x - x,  dy = goal_y - y
             distance      = sqrt(dx^2 + dy^2)
             heading_error = wrap_angle(atan2(dy, dx) - theta)
    Inputs:  pose (x, y, theta) [m, m, rad], goal (x, y) [m, m]
    Outputs: distance [m], heading_error [rad] (positive = goal is to the left)
    """
    x, y, theta = pose
    goal_x, goal_y = goal
    dx = goal_x - x
    dy = goal_y - y
    distance = np.sqrt(dx**2 + dy**2)
    heading_error = wrap_angle(np.arctan2(dy, dx) - theta)
    return distance, heading_error
