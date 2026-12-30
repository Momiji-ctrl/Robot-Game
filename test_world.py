
from world import World

world = World(seed=42, obstacle_count=15)

print("Seed:", world.seed)
print("Obstacle count:", len(world.obstacles))

for i, obstacle in enumerate(world.obstacles):
    print(f"Obstacle {i + 1}: {obstacle}")

print("Position (2, 2):", world.is_occupied(2, 2))
