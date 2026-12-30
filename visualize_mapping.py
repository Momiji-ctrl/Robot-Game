import pygame
import math

from world import (
    World,
    WORLD_WIDTH,
    WORLD_HEIGHT,
    START_POSITION,
    GOAL_POSITION
)
from sensors import RangeSensor
from mapping import OccupancyGrid, UNKNOWN, FREE, OCCUPIED

pygame.init()

# Window settings
SCALE = 30
PANEL_WIDTH = int(WORLD_WIDTH * SCALE)
PANEL_HEIGHT = int(WORLD_HEIGHT * SCALE)

WIDTH = PANEL_WIDTH * 2 + 100
HEIGHT = PANEL_HEIGHT + 100

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Robot World and Occupancy Grid")

font = pygame.font.SysFont("Arial", 22)
clock = pygame.time.Clock()

# Create simulation
world = World(seed=30, obstacle_count=15)

sensor = RangeSensor(
    ray_count=36,
    max_range=5.0
)

grid = OccupancyGrid(cell_size=0.25)

# Robot's true pose
robot_pose = (*START_POSITION, 0.0)

# Scan and update map
readings = sensor.scan(robot_pose, world)
grid.update(robot_pose, readings)


def draw_robot(surface, pose, offset_x):
    x, y, theta = pose

    px = offset_x + x * SCALE
    py = 50 + (WORLD_HEIGHT - y) * SCALE

    pygame.draw.circle(surface, (30, 120, 255), (int(px), int(py)), 10)

    end_x = px + 18 * math.cos(theta)
    end_y = py - 18 * math.sin(theta)

    pygame.draw.line(
        surface,
        (255, 255, 0),
        (px, py),
        (end_x, end_y),
        3
    )


def draw_world(surface):
    offset_x = 25

    pygame.draw.rect(
        surface,
        (245, 245, 245),
        (offset_x, 50, PANEL_WIDTH, PANEL_HEIGHT)
    )

    # Draw obstacles
    for x, y, w, h in world.obstacles:
        rect = pygame.Rect(
            offset_x + int(x * SCALE),
            50 + int((WORLD_HEIGHT - y - h) * SCALE),
            int(w * SCALE),
            int(h * SCALE)
        )

        pygame.draw.rect(surface, (30, 30, 30), rect)

    goal_x = offset_x + int(GOAL_POSITION[0] * SCALE)
    goal_y = 50 + int((WORLD_HEIGHT - GOAL_POSITION[1]) * SCALE)

    pygame.draw.circle(
        surface,
     (0, 200, 0),
        (goal_x, goal_y),
     12
    )
    # Draw boundary
    pygame.draw.rect(
        surface,
        (200, 50, 50),
        (offset_x, 50, PANEL_WIDTH, PANEL_HEIGHT),
        3
    )

    # Draw sensor rays
    rx = offset_x + robot_pose[0] * SCALE
    ry = 50 + (WORLD_HEIGHT - robot_pose[1]) * SCALE

    for angle, distance, hit in readings:
        absolute_angle = robot_pose[2] + angle

        end_x = rx + distance * SCALE * math.cos(absolute_angle)
        end_y = ry - distance * SCALE * math.sin(absolute_angle)

        color = (255, 150, 0) if hit else (0, 180, 0)

        pygame.draw.line(
            surface,
            color,
            (int(rx), int(ry)),
            (int(end_x), int(end_y)),
            1
        )

    draw_robot(surface, robot_pose, offset_x)


def draw_map(surface):
    offset_x = PANEL_WIDTH + 75

    cell_pixels = SCALE * grid.cell_size

    for row in range(grid.height):
        for col in range(grid.width):

            state = grid.grid[row, col]

            if state == UNKNOWN:
                color = (130, 130, 130)
            elif state == FREE:
                color = (245, 245, 245)
            else:
                color = (25, 25, 25)

            px = offset_x + int(col * cell_pixels)
            py = 50 + int((grid.height - 1 - row) * cell_pixels)

            pygame.draw.rect(
                surface,
                color,
                (px, py, math.ceil(cell_pixels), math.ceil(cell_pixels))
            )

    pygame.draw.rect(
        surface,
        (200, 50, 50),
        (offset_x, 50, PANEL_WIDTH, PANEL_HEIGHT),
        3
    )
    goal_x = offset_x + int(GOAL_POSITION[0] * SCALE)
    goal_y = 50 + int((WORLD_HEIGHT - GOAL_POSITION[1]) * SCALE)

    pygame.draw.circle(
        surface,
        (0, 200, 0),
        (goal_x, goal_y),
        12
    )
    draw_robot(surface, robot_pose, offset_x)


# Main display loop
running = True

while running:

    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    screen.fill((45, 45, 45))

    # Titles
    title1 = font.render("TRUE WORLD", True, (255, 255, 255))
    title2 = font.render("ROBOT MAP", True, (255, 255, 255))
    seed_text = font.render(f"SEED: {world.seed}", True, (255, 255, 255))


    screen.blit(title1, (25, 15))
    screen.blit(title2, (PANEL_WIDTH + 75, 15))
    screen.blit(seed_text, (WIDTH // 2 - 50, HEIGHT - 35))
    
    draw_world(screen)
    draw_map(screen)

    pygame.display.flip()
    clock.tick(60)

pygame.quit()
