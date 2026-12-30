
import math


class RangeSensor:
    def __init__(self, ray_count=36, max_range=5.0, step=0.05):
        self.ray_count = ray_count
        self.max_range = max_range
        self.step = step

    def scan(self, pose, world):
        x, y, theta = pose

        readings = []

        for i in range(self.ray_count):
            relative_angle = (2 * math.pi * i) / self.ray_count
            absolute_angle = theta + relative_angle

            distance = 0.0
            hit = False

            while distance < self.max_range:
                check_x = x + distance * math.cos(absolute_angle)
                check_y = y + distance * math.sin(absolute_angle)

                if world.is_occupied(check_x, check_y):
                    hit = True
                    break

                distance += self.step

            distance = min(distance, self.max_range)

            readings.append((relative_angle, distance, hit))

        return readings
