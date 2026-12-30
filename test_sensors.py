
from world import World
from sensors import RangeSensor

world = World(seed=42)

sensor = RangeSensor(
    ray_count=36,
    max_range=5.0
)

robot_pose = (2.0, 2.0, 0.0)

readings = sensor.scan(robot_pose, world)

print("Number of rays:", len(readings))

for i, reading in enumerate(readings):
    angle, distance, hit = reading

    print(
        f"Ray {i}: "
        f"Angle={angle:.2f}, "
        f"Distance={distance:.2f}m, "
        f"Hit={hit}"
    )
