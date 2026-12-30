
import random

WORLD_WIDTH = 20.0
WORLD_HEIGHT = 15.0

START_POSITION = (2.0, 2.0)
GOAL_POSITION = (18.0, 13.0)

OBSTACLE_COUNT = 15
SAFE_DISTANCE = 0.8


class World:
    def __init__(self, seed=42, obstacle_count=OBSTACLE_COUNT):
        self.seed = seed
        self.obstacles = []

        self.rng = random.Random(seed)

        self.generate_obstacles(obstacle_count)

    def overlaps_position(self, obstacle, position):
        ox, oy, width, height = obstacle
        px, py = position

        return (
            ox - SAFE_DISTANCE <= px <= ox + width + SAFE_DISTANCE
            and oy - SAFE_DISTANCE <= py <= oy + height + SAFE_DISTANCE
        )

    def generate_obstacles(self, count):
        attempts = 0
        max_attempts = count * 100

        while len(self.obstacles) < count and attempts < max_attempts:
            attempts += 1

            width = self.rng.uniform(0.5, 1.5)
            height = self.rng.uniform(0.5, 1.5)

            x = self.rng.uniform(1, WORLD_WIDTH - width - 1)
            y = self.rng.uniform(1, WORLD_HEIGHT - height - 1)

            obstacle = (x, y, width, height)

            if self.overlaps_position(obstacle, START_POSITION):
                continue

            if self.overlaps_position(obstacle, GOAL_POSITION):
                continue

            if any(
                self.rectangles_overlap(obstacle, existing)
                for existing in self.obstacles
            ):
                continue

            self.obstacles.append(obstacle)

    def rectangles_overlap(self, a, b):
        ax, ay, aw, ah = a
        bx, by, bw, bh = b

        return (
            ax < bx + bw
            and ax + aw > bx
            and ay < by + bh
            and ay + ah > by
        )

    def is_occupied(self, x, y):
        if x < 0 or x >= WORLD_WIDTH:
            return True

        if y < 0 or y >= WORLD_HEIGHT:
            return True

        for ox, oy, width, height in self.obstacles:
            if ox <= x <= ox + width:
                if oy <= y <= oy + height:
                    return True

        return False
