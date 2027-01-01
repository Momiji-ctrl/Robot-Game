#Draft since no config.py available
WIDTH, HEIGHT = 20.0, 14.0
RES = 0.2
COLS, ROWS = round(WIDTH / RES), round(HEIGHT / RES)

ROBOT_RADIUS = 0.25
SAFETY_MARGIN = 0.10
V_MAX, W_MAX = 1.5, 3.0

N_RAYS, MAX_RANGE = 180, 5.0
RANGE_NOISE = 0.01

DT = 1 / 30
SCAN_EVERY = 3

START, GOAL = (1.5, 1.5), (18.5, 12.5)