"""Decides how to drive to the goal, using only the ESTIMATED pose."""

import numpy as np

from config import GOAL_TOLERANCE, K_OMEGA, K_V, OMEGA_MAX, V_MAX
from formulas import distance_and_heading_error


class GoalController:
    """Drives to a goal position. The final heading does not matter."""

    def compute_command(self, estimated_pose, goal, range_readings=None):
        """Calculate the motion command for the next time step.

        Formula: omega = K_OMEGA*heading_error, limited to +-OMEGA_MAX
                 v = min(K_V*distance, V_MAX) * max(0, cos(heading_error))
        So the robot slows down near the goal, and turns on the spot
        (v = 0) if the goal is behind it.
        Inputs:  estimated_pose (x, y, theta) [m, m, rad], goal (x, y) [m, m]
                 range_readings: reserved for obstacle avoidance, not used yet
        Outputs: v [m/s], omega [rad/s], goal_reached (True or False)
        """
        distance, heading_error = distance_and_heading_error(estimated_pose, goal)

        if distance < GOAL_TOLERANCE:
            return 0.0, 0.0, True

        omega = np.clip(K_OMEGA * heading_error, -OMEGA_MAX, OMEGA_MAX)
        v = min(K_V * distance, V_MAX) * max(0.0, np.cos(heading_error))
        return v, omega, False
