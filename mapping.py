
import math
import numpy as np

from world import WORLD_WIDTH, WORLD_HEIGHT


UNKNOWN = -1
FREE = 0
OCCUPIED = 1


class OccupancyGrid:
    def __init__(self, cell_size=0.25):
        self.cell_size = cell_size

        self.width = int(WORLD_WIDTH / cell_size)
        self.height = int(WORLD_HEIGHT / cell_size)

        self.grid = np.full(
            (self.height, self.width),
            UNKNOWN,
            dtype=int
        )

        self.initialize_walls()

    def initialize_walls(self):
        self.grid[0, :] = OCCUPIED
        self.grid[-1, :] = OCCUPIED
        self.grid[:, 0] = OCCUPIED
        self.grid[:, -1] = OCCUPIED

    def world_to_grid(self, x, y):
        col = int(x / self.cell_size)
        row = int(y / self.cell_size)

        return row, col

    def update_cell(self, x, y, state):
        row, col = self.world_to_grid(x, y)

        if 0 <= row < self.height and 0 <= col < self.width:
            self.grid[row, col] = state

    def update(self, pose, readings):
        x, y, theta = pose

        for relative_angle, distance, hit in readings:
            angle = theta + relative_angle

            steps = int(distance / (self.cell_size / 2))

            for i in range(steps):
                d = i * (self.cell_size / 2)

                check_x = x + d * math.cos(angle)
                check_y = y + d * math.sin(angle)

                self.update_cell(check_x, check_y, FREE)

            if hit:
                end_x = x + distance * math.cos(angle)
                end_y = y + distance * math.sin(angle)

                self.update_cell(end_x, end_y, OCCUPIED)

    def get_cell(self, x, y):
        row, col = self.world_to_grid(x, y)

        if 0 <= row < self.height and 0 <= col < self.width:
            return self.grid[row, col]

        return OCCUPIED
