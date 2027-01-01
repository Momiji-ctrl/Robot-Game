#Loop
import argparse
import math
import random
import config as C
import main
import pygame as pg
from controller import follow

class Simulation:
    def __init__(self, seed, goal=C.GOAL):
        self.seed, self.goal = seed, goal
        self.smoothing = True
        self.path, self.trail = None, []
        self.inflated = main.inflate(self.grid.occupied())
        self.ticks = self.replans = self.collisions = 0
        self.retry_at, self.cmd = 0.0, (0.0, 0.0)
        self.status = "PLANNING"

    @property
    def time(self):
        return self.ticks * C.DT

    def set_goal(self, goal):
        self.goal, self.path, self.retry_at = goal, None, 0.0
        self.status = "PLANNING"

    def step(self):
        pose = self.world.pose
        pos = pose[:2]
        if self.ticks % C.SCAN_EVERY == 0:
            self.grid.update(pose, *self.world.scan())
            self.inflated = main.inflate(self.grid.occupied())
        self.ticks += 1
        occ = self.grid.occupied()

        if math.dist(pos, self.goal) < 0.12:
            self.status, self.path, self.cmd = "ARRIVED", None, (0.0, 0.0)
            return

        if self.path and main.path_blocked(occ, self.inflated, [pos] + self.path[1:]):
            self.path, self.status = None, "BLOCKED"
            self.replans += 1

        if self.path is None and self.time >= self.retry_at:
            self.path = main.plan(occ, self.inflated, pos, self.goal, self.smoothing)
            if self.path:
                self.status = "MOVING"
            else:
                self.status, self.retry_at = "NO PATH", self.time + 1.0

        self.cmd = follow(pose, self.path) if self.path else (0.0, 0.0)
        if not self.world.move(*self.cmd, C.DT):
            self.collisions += 1
            self.path = ModuleNotFoundError
        self.trail.append(self.world.pose[:2])

PX, HUD = 48, 56

def draw(pg, screen, font, sim, truth):
    px = lambda p: (round(p[0] * PX), round(p[1] * PX) + HUD)
    screen.fill((25, 25, 30))
    occ, size = sim.grid.occupied(), math.ceil(C.RES * PX)
    for r in range(C.ROWS):
        for c in range(C.COLS):
            if occ[r, c]:
                color = (20, 20, 20)
            elif sim.inflated[r, c]:
                color = (235, 190, 150)
            elif sim.grid.log[r, c] < 0:
                color = (240, 240, 240)
            else:
                color = (125, 125, 135)
            screen.fill(color, (*px((c * C.RES, r * C.RES)), size, size))
    if truth:
        for x0, y0, x1, y1 in sim.world.rects:
            pg.draw.rect(screen, (200, 40, 40),
                         (*px((x0, y0)), (x1 - x0) * PX, (y1 - y0) * PX), 2)
    if len(sim.trail) > 1:
        pg.draw.lines(screen, (80, 150, 230), False, [px(p) for p in sim.trail], 2)
    if sim.path:
        pts = [px(sim.world.pose[:2])] + [px(p) for p in sim.path[1:]]
        pg.draw.lines(screen, (20, 170, 70), False, pts, 3)
    pg.draw.circle(screen, (220, 50, 60), px(sim.goal), 10)
    x, y, th = sim.world.pose
    pg.draw.circle(screen, (30, 90, 210), px((x, y)), round(C.ROBOT_RADIUS * PX))
    tip = (x + C.ROBOT_RADIUS * math.cos(th), y + C.ROBOT_RADIUS * math.sin(th))
    pg.draw.line(screen, (255, 255, 255), px((x, y)), px(tip), 3)
    lines = [f"seed {sim.seed}   t={sim.time:.1f}s   {sim.status}   "
             f"v={sim.cmd[0]:.2f} m/s  w={sim.cmd[1]:.2f} rad/s   "
             f"replans={sim.replans}   smoothing={'on' if sim.smoothing else 'off'}",
             "Click: goal | Right click: obstacle | SPACE pause | R restart | "
             "N new seed | T truth | S smoothing"]
    for i, text in enumerate(lines):
        screen.blit(font.render(text, True, (255, 255, 255)), (10, 7 + i * 24))

def run_gui(seed):
    pg.init()
    screen = pg.display.set_mode((round(C.WIDTH * PX), round(C.HEIGHT * PX) + HUD))
    pg.display.set_caption("A* navigation")
    font, clock = pg.font.Font(None, 24), pg.time.Clock()
    sim, paused, truth = Simulation(seed), False, False
    while True:
        for e in pg.event.get():
            if e.type == pg.QUIT:
                pg.quit()
                return
            if e.type == pg.KEYDOWN:
                if e.key == pg.K_SPACE:
                    paused = not paused
                elif e.key == pg.K_t:
                    truth = not truth
                elif e.key == pg.K_s:
                    sim.smoothing, sim.path = not sim.smoothing, None
                elif e.key in (pg.K_r, pg.K_n):
                    sim = Simulation(sim.seed if e.key == pg.K_r else random.randrange(10000))
            if e.type == pg.MOUSEBUTTONDOWN and e.pos[1] > HUD:
                point = (e.pos[0] / PX, (e.pos[1] - HUD) / PX)
                if e.button == 1:
                    sim.set_goal(point)
                elif e.button == 3:
                    sim.world.add_obstacle(*point)
        if not paused:
            sim.step()
        draw(pg, screen, font, sim, truth)
        pg.display.flip()
        clock.tick(round(1 / C.DT))

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()
    if args.headless:
        sim = Simulation(args.seed)
        while sim.status != "ARRIVED" and sim.time < 90:
            sim.step()
        print(f"seed={args.seed} {sim.status} t={sim.time:.1f}s "
              f"replans={sim.replans} collisions={sim.collisions}")
    else:
        run_gui(args.seed)