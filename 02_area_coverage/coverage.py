
import pygame
import sys
import random
from collections import deque

# ==========================================
# COVERAGE ALGORITHM
# ==========================================

DIRECTIONS = [(-1,0),(1,0),(0,-1),(0,1)]

def is_valid(grid, row, col):
    return 0 <= row < len(grid) and 0 <= col < len(grid[0]) and grid[row][col] == 0

def run_coverage(grid, start):
    visited = set()
    route = []

    def dfs(row, col):
        # Mark the current cell as visited
        visited.add((row, col))
        route.append((row, col))

        # Four-connected movement
        for dr, dc in DIRECTIONS:
            r_new = row + dr
            c_new = col + dc
            neighbor = (r_new, c_new)

            # Check whether the neighbor is valid and unvisited
            if is_valid(grid, r_new, c_new):
                if neighbor not in visited:
                    # Explore the neighboring cell
                    dfs(r_new, c_new)

                    # Backtrack to the previous cell
                    route.append((row, col))

    dfs(start[0], start[1])

    return route, visited


# ==========================================
# REACHABILITY CHECK (BFS)
# ==========================================
def reachable_cells(grid, start):
    visited = {start}
    queue = deque([start])

    while len(queue) > 0:
        row, col = queue.popleft()

        for dr, dc in DIRECTIONS:
            r_new = row + dr
            c_new = col + dc
            neighbor = (r_new, c_new)

            if is_valid(grid, r_new, c_new):
                if neighbor not in visited:
                    visited.add(neighbor)
                    queue.append(neighbor)

    return visited


# ==========================================
# OCCUPANCY GRID
# 0 = Free cell
# 1 = Obstacle
# ==========================================

default_grid = [
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [1, 0, 1, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 1, 0, 0, 0, 1],
    [1, 0, 0, 1, 0, 0, 0, 1, 0, 1],
    [1, 1, 0, 0, 1, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 1, 0, 1, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 1, 1, 0, 0, 1, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1]
]

grid_map = [row.copy() for row in default_grid]

start_pos = (8, 1)

ROWS = len(grid_map)
COLS = len(grid_map[0])


# ==========================================
# RANDOM MAP GENERATION
# ==========================================
def random_grid():
    grid = [[0 for col in range(COLS)] for row in range(ROWS)]

    # Create boundary obstacles
    for row in range(ROWS):
        for col in range(COLS):
            if row == 0 or row == ROWS - 1 or col == 0 or col == COLS - 1:
                grid[row][col] = 1

    # Collect available positions for obstacles
    available_cells = []

    for row in range(1, ROWS - 1):
        for col in range(1, COLS - 1):
            if (row, col) != start_pos:
                available_cells.append((row, col))

    # Randomly select 11 internal obstacles
    obstacles = random.sample(available_cells, 11)

    for row, col in obstacles:
        grid[row][col] = 1

    return grid


# ==========================================
# PYGAME SETUP
# ==========================================

pygame.init()

WIDTH = 650
HEIGHT = 760

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Single-Agent Area Coverage")

font = pygame.font.SysFont("arial", 18)
small_font = pygame.font.SysFont("arial", 15)
bold_font = pygame.font.SysFont("arial", 18, bold=True)

# Colors
BACKGROUND = (245, 245, 245)
WHITE = (255, 255, 255)
BLACK = (40, 40, 40)

GRID_LINE = (90, 140, 220)
OBSTACLE = (210, 225, 245)
ROBOT = (245, 235, 170)
VISITED = (180, 240, 200)
BUTTON = (65, 120, 200)
SUCCESS = (30, 130, 60)

# Grid settings
CELL_SIZE = 50
GRID_X = 75
GRID_Y = 120

# Movement animation interval in milliseconds
MOVE_INTERVAL = 100

play_button = pygame.Rect(75, 35, 140, 40)
random_button = pygame.Rect(235, 35, 160, 40)
reset_button = pygame.Rect(415, 35, 160, 40)


# ==========================================
# DRAWING FUNCTIONS
# ==========================================

def draw_text(text, x, y, color=BLACK):
    surface = font.render(str(text), True, color)
    screen.blit(surface, (x, y))


def draw_centered_text(text, center, text_font=font):
    surface = text_font.render(str(text), True, BLACK)
    rect = surface.get_rect(center=center)
    screen.blit(surface, rect)


def draw_button(rect, label):
    # Button hover effect
    if rect.collidepoint(pygame.mouse.get_pos()):
        color = (45, 100, 180)
    else:
        color = BUTTON

    pygame.draw.rect(screen, color, rect, border_radius=5)
    surface = bold_font.render(label, True, WHITE)
    screen.blit(surface, surface.get_rect(center=rect.center))


def draw_grid(robot_pos, visited):
    # Draw column indices
    for col in range(COLS):
        x = GRID_X + col * CELL_SIZE + CELL_SIZE // 2
        y = GRID_Y - 18
        draw_centered_text(col, (x, y), small_font)

    # Draw row indices
    for row in range(ROWS):
        x = GRID_X - 18
        y = GRID_Y + row * CELL_SIZE + CELL_SIZE // 2
        draw_centered_text(row, (x, y), small_font)

    # Draw grid cells
    for row in range(ROWS):
        for col in range(COLS):
            node = (row, col)
            x = GRID_X + col * CELL_SIZE
            y = GRID_Y + row * CELL_SIZE
            rect = pygame.Rect(x, y, CELL_SIZE, CELL_SIZE)

            # Determine cell color
            if grid_map[row][col] == 1:
                color = OBSTACLE
            elif node in visited:
                color = VISITED
            else:
                color = WHITE

            # Robot position
            if node == robot_pos:
                color = ROBOT

            pygame.draw.rect(screen, color, rect)
            pygame.draw.rect(screen, GRID_LINE, rect, 1)

            # Determine cell label
            if node == robot_pos:
                label = "R"
            else:
                label = grid_map[row][col]

            draw_centered_text(label, rect.center)


def draw_controls():
    draw_button(play_button, "Play")
    draw_button(random_button, "Random Map")
    draw_button(reset_button, "Reset Map")


# ==========================================
# MAIN LOOP
# ==========================================

def main():
    global grid_map

    clock = pygame.time.Clock()

    robot_pos = start_pos
    route = []
    visited = {start_pos}
    total_reachable = len(reachable_cells(grid_map, start_pos))

    route_index = 0
    running = False
    last_update = 0

    status = "Press Play to start coverage."

    while True:

        # ----------------------------------
        # Handle user input
        # ----------------------------------
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()

            if event.type == pygame.MOUSEBUTTONDOWN:

                # Execute coverage algorithm
                if play_button.collidepoint(event.pos):
                    route, planned_visited = run_coverage(grid_map, start_pos)
                    total_reachable = len(reachable_cells(grid_map, start_pos))

                    # Reset visualization
                    robot_pos = start_pos
                    visited = {start_pos}
                    route_index = 0
                    running = True
                    last_update = pygame.time.get_ticks()

                    status = "Coverage in progress..."

                # Generate random map
                elif random_button.collidepoint(event.pos):
                    grid_map = random_grid()
                    robot_pos = start_pos
                    visited = {start_pos}
                    route = []
                    route_index = 0
                    running = False
                    total_reachable = len(reachable_cells(grid_map, start_pos))

                    status = "Random map generated."

                # Restore original map
                elif reset_button.collidepoint(event.pos):
                    grid_map = [row.copy() for row in default_grid]
                    robot_pos = start_pos
                    visited = {start_pos}
                    route = []
                    route_index = 0
                    running = False
                    total_reachable = len(reachable_cells(grid_map, start_pos))

                    status = "Original map restored."

        # ----------------------------------
        # Animate robot movement
        # ----------------------------------
        if running:
            current_time = pygame.time.get_ticks()

            if current_time - last_update >= MOVE_INTERVAL:
                last_update = current_time

                if route_index < len(route) - 1:
                    route_index += 1
                    robot_pos = route[route_index]
                    visited.add(robot_pos)

                # Coverage animation completed
                if route_index >= len(route) - 1:
                    running = False
                    status = "Coverage completed!"

                    print("\nCoverage Result")
                    print("Start:", start_pos)
                    print("Reachable cells:", total_reachable)
                    print("Covered cells:", len(visited))
                    print("Total movements:", route_index)
                    print("Coverage:", len(visited) / total_reachable * 100, "%")

        # Calculate coverage percentage
        coverage = len(visited) / total_reachable * 100

        # ----------------------------------
        # Render interface
        # ----------------------------------
        screen.fill(BACKGROUND)
        draw_controls()
        draw_grid(robot_pos, visited)

        # Display coverage results
        draw_text(f"Covered cells: {len(visited)}/{total_reachable}", 75, 640)
        draw_text(f"Coverage: {coverage:.1f}%", 75, 670)
        draw_text(f"Total movements: {route_index}", 340, 640)

        status_color = SUCCESS if coverage == 100 else BLACK
        draw_text(status, 75, 710, status_color)

        pygame.display.flip()
        clock.tick(60)


if __name__ == "__main__":
    main()
