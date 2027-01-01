#A*, blocked path, smoothing
import heapq
import math
import numpy as np
import config as C

ESCAPE = 0.8

def to_cell(p):
    return (min(max(int(p[1] / C.RES), 0), C.ROWS - 1),
            min(max(int(p[0] / C.RES), 0), C.COLS - 1))

def to_point(cell):
    return ((cell[1] + 0.5) * C.RES, (cell[0] + 0.5) * C.RES)

def inflate(occ):
    reach = C.ROBOT_RADIUS + C.SAFETY_MARGIN
    n = math.ceil(reach / C.RES)
    padded = np.pad(occ, n)
    out = np.zeros_like(occ)
    for dr in range(-n, n + 1):
        for dc in range(-n, n + 1):
            if math.hypot(dr, dc) * C.RES <= reach + 0.05:
                out |= padded[n + dr:n + dr + C.ROWS, n + dc:n + dc + C.COLS]
    return out

def astar(occ, inflated, start, goal): #A* search algorithm to find the shortest path from start to goal
    s, g = to_cell(start), to_cell(goal)
    if inflated[g]:
        return None

    def h(c):
        a, b = abs(c[0] - g[0]), abs(c[1] - g[1])
        return max(a, b) + (math.sqrt(2) - 1) * min(a, b)

    def penalty(c):
        if not inflated[c]:
            return 1.0
        near = math.hypot(c[0] - s[0], c[1] - s[1]) * C.RES <= ESCAPE
        return 10.0 if near and not occ[c] else None

    frontier = [(h(s), 0.0, s)]
    cost, parent = {s: 0.0}, {s: None}
    while frontier:
        _, current_cost, cur = heapq.heappop(frontier)
        if current_cost > cost[cur]:
            continue
        if cur == g:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nxt = (cur[0] + dr, cur[1] + dc)
            if not (0 <= nxt[0] < C.ROWS and 0 <= nxt[1] < C.COLS):
                continue
            p = penalty(nxt)
            if p is None:
                continue
            if dr and dc and (penalty((cur[0] + dr, cur[1])) is None or
                              penalty((cur[0], cur[1] + dc)) is None):
                continue
            new = current_cost + math.hypot(dr, dc) * p
            if new < cost.get(nxt, math.inf):
                cost[nxt], parent[nxt] = new, cur
                heapq.heappush(frontier, (new + h(nxt), new, nxt))
    return None

def path_blocked(occ, inflated, points):
    escaping, travelled = True, 0.0
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        n = max(1, math.ceil(length / (C.RES / 4)))
        for i in range(n + 1):
            t = i / n
            cell = to_cell((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
            if occ[cell]:
                return True
            if not inflated[cell]:
                escaping = False
            elif not escaping or travelled + t * length > ESCAPE:
                return True
        travelled += length
    return False

def smooth(occ, inflated, points):
    out, i = [points[0]], 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and path_blocked(occ, inflated, [points[i], points[j]]):
            j -= 1
        out.append(points[j])
        i = j
    return out

def plan(occ, inflated, start, goal, smoothing=True):
    cells = astar(occ, inflated, start, goal)
    if cells is None:
        return None
    points = [start] + [to_point(c) for c in cells[1:-1]] + [goal]
     
    if smoothing:
        return smooth(occ, inflated, points)
    else:
        return points