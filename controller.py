#Movement
import math
import config as C

def follow(pose, path):
    x, y, theta = pose
    while len(path) > 1 and math.dist((x, y), path[1]) < 0.08:
        path.pop(0)
    if len(path) < 2:
        return 0.0, 0.0
    tx, ty = path[1]
    err = math.atan2(ty - y, tx - x) - theta
    err = math.atan2(math.sin(err), math.cos(err))
    w = max(-C.W_MAX, min(C.W_MAX, 5.0 * err))
    if abs(err) > 0.25:
        return 0.0, w
    return min(C.V_MAX, 3.0 * math.dist((x, y), (tx, ty))) * math.cos(err), w