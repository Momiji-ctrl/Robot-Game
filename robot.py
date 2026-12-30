"""The REAL robot: where it truly is and how fast its wheels truly turn."""

from formulas import forward_kinematics, integrate_pose, inverse_kinematics


class Robot:
    """Stores the true pose and the true wheel speeds."""

    def __init__(self):
        """Start at pose (0, 0, 0) [m, m, rad] with both wheels at 0 rad/s."""
        self.pose = (0.0, 0.0, 0.0)
        self.w_right = 0.0
        self.w_left = 0.0

    def set_motion(self, v, omega):
        """Set the wheel speeds that produce the wanted motion.

        Formula: inverse_kinematics
        Inputs:  v [m/s], omega [rad/s]
        Output:  none (changes w_right and w_left [rad/s])
        """
        self.w_right, self.w_left = inverse_kinematics(v, omega)

    def step(self):
        """Drive for one time step DT with the current wheel speeds.

        Formula: forward_kinematics, then integrate_pose
        Inputs:  none (uses w_right and w_left [rad/s])
        Output:  none (changes the true pose [m, m, rad])
        """
        v, omega = forward_kinematics(self.w_right, self.w_left)
        self.pose = integrate_pose(self.pose, v, omega)
