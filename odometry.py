"""Wheel encoders, and the pose the robot BELIEVES it has."""

from formulas import (
    forward_kinematics,
    integrate_pose,
    ticks_to_wheel_speed,
    wheel_speed_to_ticks,
)


class Encoder:
    """Counts the ticks of ONE wheel, with random noise."""

    def __init__(self, noise_std, random_generator):
        """Start counting at zero.

        Inputs: noise_std [ticks per step], random_generator (from NumPy)
        """
        self.noise_std = noise_std
        self.random_generator = random_generator
        self.total = 0.0             # running total, decimal [ticks]
        self.last_rounded_total = 0  # rounded total of the last read [ticks]

    def read(self, w):
        """Return the whole ticks counted in this time step.

        Formula: total = total + wheel_speed_to_ticks(w) + Gaussian noise
                 ticks = round(total) - last rounded total
        The TOTAL is rounded, never a single step, so the small rounding
        errors cannot add up. A standing wheel (w == 0) gets no noise.
        Input:   w, true wheel speed [rad/s]
        Output:  ticks in this step [ticks], a whole number
        """
        self.total += wheel_speed_to_ticks(w)
        if w != 0:
            self.total += self.random_generator.normal(0.0, self.noise_std)

        rounded_total = round(self.total)
        ticks = rounded_total - self.last_rounded_total
        self.last_rounded_total = rounded_total
        return ticks


class Odometry:
    """Estimates the pose from encoder ticks only. Never sees the true pose."""

    def __init__(self):
        """Start at estimated pose (0, 0, 0) [m, m, rad], wheels at 0 rad/s."""
        self.pose = (0.0, 0.0, 0.0)
        self.w_right = 0.0
        self.w_left = 0.0

    def update(self, ticks_right, ticks_left):
        """Update the estimate with the ticks of one time step.

        Formula: ticks_to_wheel_speed, forward_kinematics, integrate_pose
        Inputs:  ticks_right, ticks_left [ticks]
        Output:  none (changes the estimated wheel speeds [rad/s] and the
                 estimated pose [m, m, rad])
        """
        self.w_right = ticks_to_wheel_speed(ticks_right)
        self.w_left = ticks_to_wheel_speed(ticks_left)
        v, omega = forward_kinematics(self.w_right, self.w_left)
        self.pose = integrate_pose(self.pose, v, omega)
