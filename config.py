"""All constants of the simulation. Units: metres, seconds, radians."""

# Robot
R = 0.05         # wheel radius [m]
L = 0.10         # HALF the distance between the wheels [m]

# Encoders
N = 1000         # encoder ticks per wheel turn
NOISE_STD = 2.0  # encoder noise [ticks per step]
SEED = 42        # start value of the random generator (same seed = same run)

# Simulation
DT = 0.1         # time step [s]
MAX_TIME = 60.0  # safety stop [s]

# Goal and controller
GOAL = (3.0, 2.0)      # goal position [m]
K_V = 1.0              # speed gain [1/s]
K_OMEGA = 2.0          # turning gain [1/s]
V_MAX = 0.5            # maximum forward speed [m/s]
OMEGA_MAX = 1.5        # maximum turning speed [rad/s]
GOAL_TOLERANCE = 0.05  # the goal counts as reached below this distance [m]
