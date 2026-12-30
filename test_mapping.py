
from world import World
from sensors import RangeSensor
from mapping import OccupancyGrid

world = World(seed=42)

sensor = RangeSensor(
    ray_count=36,
    max_range=5.0
)

robot_pose = (2.0, 2.0, 0.0)

readings = sensor.scan(robot_pose, world)

grid = OccupancyGrid(cell_size=0.25)

grid.update(robot_pose, readings)

print("Grid dimensions:", grid.grid.shape)

print("Unknown cells:", (grid.grid == -1).sum())
print("Free cells:", (grid.grid == 0).sum())
print("Occupied cells:", (grid.grid == 1).sum())

print("Robot position:", grid.get_cell(2.0, 2.0))
print("Wall position:", grid.get_cell(0.0, 0.0))
