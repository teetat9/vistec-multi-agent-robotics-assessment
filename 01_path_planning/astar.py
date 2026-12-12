import pygame
import sys
import heapq

# ==========================================
# A* ALGORITHM
# ==========================================
DIRECTIONS = [(-1,0),(1,0),(0,-1),(0,1)]

def heuristic(node, goal):
    # Manhattan distance
    r1, c1 = node
    r2, c2 = goal
    return abs(r1 - r2) + abs(c1 - c2)


def run_astar(grid, start, goal):
    num_rows = len(grid)
    num_cols = len(grid[0])
    # Priority queue stores (f_score, node)
    open_list = [(heuristic(start, goal), start)]
    g_score = {start: 0}
    came_from = {}
    closed_set = set()
    explored = []
    while len(open_list) > 0:
        # Extract the node with the lowest f_score
        current_f, current = heapq.heappop(open_list)
        if current in closed_set:
            continue
        closed_set.add(current)
        explored.append(current)
        # Goal reached: reconstruct the path
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            path.reverse()
            return path, explored
        row, col = current
        # Four-connected movement
        for dr, dc in DIRECTIONS:
            r_new = row + dr
            c_new = col + dc
            neighbor = (r_new, c_new)
            # Check grid boundaries
            if 0 <= r_new < num_rows and 0 <= c_new < num_cols:
                # Check whether the cell is free
                if grid[r_new][c_new] == 0:
                    if neighbor in closed_set:
                        continue
                    # Each movement has a unit cost
                    tentative_g = g_score[current] + 1
                    # Update if a better path is found
                    if (neighbor not in g_score or tentative_g < g_score[neighbor]):
                        came_from[neighbor] = current
                        g_score[neighbor] = tentative_g
                        h_score = heuristic(neighbor, goal)
                        f_score = tentative_g + h_score
                        # Insert into the priority queue
                        heapq.heappush(open_list, (f_score, neighbor))
    return None, explored


# ==========================================
# OCCUPANCY GRID
# 0 = Free cell
# 1 = Obstacle
# ==========================================

grid_map = [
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

start_pos = (8, 1)
goal_pos = (1, 8)

ROWS = len(grid_map)
COLS = len(grid_map[0])

# ==========================================
# PYGAME SETUP
# ==========================================

pygame.init()

WIDTH = 650
HEIGHT = 720

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("A* Path Planning")

font = pygame.font.SysFont("arial", 18)
small_font = pygame.font.SysFont("arial", 15)
bold_font = pygame.font.SysFont("arial", 22, bold=True)

# Colors
BACKGROUND = (245, 245, 245)
WHITE = (255, 255, 255)
BLACK = (40, 40, 40)
GRAY = (140, 140, 140)

GRID_LINE = (90, 140, 220)
OBSTACLE = (210, 225, 245)
START = (245, 235, 170)
GOAL = (180, 240, 200)
EXPLORED = (220, 220, 220)
PATH = (255, 100, 100)
BUTTON = (65, 120, 200)

SUCCESS = (30, 130, 60)
ERROR = (200, 40, 40)

# Grid settings
CELL_SIZE = 50
GRID_X = 75
GRID_Y = 155

# Search animation interval in milliseconds
SEARCH_INTERVAL = 60


# ==========================================
# INPUT BOX
# ==========================================

class InputBox:

    def __init__(self, x, y, width, height, text=""):
        self.rect = pygame.Rect(x, y, width, height)
        self.text = text
        self.active = False
    def handle_event(self, event):
        if event.type == pygame.MOUSEBUTTONDOWN:
            self.active = self.rect.collidepoint(event.pos)
        if event.type == pygame.KEYDOWN and self.active:
            if event.key == pygame.K_BACKSPACE:
                self.text = self.text[:-1]
            elif event.key == pygame.K_RETURN:
                self.active = False
            elif (event.key == pygame.K_a and event.mod & pygame.KMOD_CTRL):
                self.text = ""
            elif event.unicode in "0123456789, ()-":
                self.text += event.unicode
    def draw(self):
        pygame.draw.rect(screen, WHITE, self.rect)
        border_color = BUTTON if self.active else GRAY
        pygame.draw.rect(screen, border_color, self.rect, 2)
        text_surface = font.render(self.text, True, BLACK)
        old_clip = screen.get_clip()
        screen.set_clip(self.rect.inflate(-10, -4))
        screen.blit(text_surface, (self.rect.x + 10, self.rect.y + 8))
        screen.set_clip(old_clip)


start_input = InputBox(75, 65, 150, 38, "8, 1")

goal_input = InputBox(250, 65, 150, 38, "1, 8")

play_button = pygame.Rect(450, 65, 125, 38)


# ==========================================
# INPUT VALIDATION
# ==========================================

def parse_position(text):

    text = text.strip().strip("()")
    try:
        row, col = map(int, text.split(","))
    except ValueError:
        raise ValueError("Use row, column format.")
    # Check grid boundaries
    if not (0 <= row < ROWS and 0 <= col < COLS):
        raise ValueError("Position is outside the grid.")
    # Check occupancy
    if grid_map[row][col] == 1:
        raise ValueError("Position cannot be an obstacle.")
    return row, col


# ==========================================
# DRAWING FUNCTIONS
# ==========================================

def draw_text(text, x, y, color=BLACK, text_font=None):

    if text_font is None:
        text_font = font
    surface = text_font.render(str(text), True, color)
    screen.blit(surface, (x, y))


def draw_centered_text(text, center, text_font=font):

    surface = text_font.render(str(text), True, BLACK)
    rect = surface.get_rect(center=center)
    screen.blit(surface, rect)


def cell_center(node):

    row, col = node
    x = GRID_X + col * CELL_SIZE + CELL_SIZE // 2
    y = GRID_Y + row * CELL_SIZE + CELL_SIZE // 2
    return x, y


def draw_grid(start, goal, explored):

    explored_set = set(explored)
    # Draw column indices
    for col in range(COLS):
        draw_centered_text(col, (GRID_X + col * CELL_SIZE + CELL_SIZE // 2, GRID_Y - 18), small_font)
    # Draw row indices
    for row in range(ROWS):
        draw_centered_text(row, (GRID_X - 18, GRID_Y + row * CELL_SIZE + CELL_SIZE // 2), small_font)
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
            elif node in explored_set:
                color = EXPLORED
            else:
                color = WHITE
            # Start and goal colors
            if node == start:
                color = START
            elif node == goal:
                color = GOAL
            pygame.draw.rect(screen, color, rect)
            pygame.draw.rect(screen, GRID_LINE, rect, 1)
            # Determine cell label
            if node == start and node == goal:
                label = "A/B"
            elif node == start:
                label = "A"
            elif node == goal:
                label = "B"
            else:
                label = grid_map[row][col]
            draw_centered_text(label, rect.center)


def draw_path(path):

    if not path:
        return
    # Draw path segments
    for i in range(len(path) - 1):
        pygame.draw.line(screen, PATH, cell_center(path[i]), cell_center(path[i + 1]), 4)
    # Draw intermediate path nodes
    for node in path[1:-1]:
        pygame.draw.circle(screen, PATH, cell_center(node), 6)


def draw_controls():

    draw_text("Start (row, col)", 75, 35)
    draw_text("Goal (row, col)", 250, 35)
    start_input.draw()
    goal_input.draw()
    # Button hover effect
    mouse_pos = pygame.mouse.get_pos()
    if play_button.collidepoint(mouse_pos):
        button_color = (45, 100, 180)
    else:
        button_color = BUTTON
    pygame.draw.rect(screen, button_color, play_button, border_radius=5)
    text = bold_font.render("Play", True, WHITE)
    screen.blit(text, text.get_rect(center=play_button.center))


# ==========================================
# MAIN LOOP
# ==========================================

def main():

    clock = pygame.time.Clock()
    start = start_pos
    goal = goal_pos
    path = None
    explored = []
    visible_explored = []
    search_index = 0
    searching = False
    last_update = 0
    status = "Enter positions and press Play."
    status_color = BLACK
    while True:
        # ----------------------------------
        # Handle user input
        # ----------------------------------
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            start_input.handle_event(event)
            goal_input.handle_event(event)
            if event.type == pygame.MOUSEBUTTONDOWN:
                if play_button.collidepoint(event.pos):
                    try:
                        new_start = parse_position(start_input.text)
                        new_goal = parse_position(goal_input.text)
                        start = new_start
                        goal = new_goal
                        # Execute A* algorithm
                        path, explored = run_astar(grid_map, start, goal)
                        # Reset visualization
                        visible_explored = []
                        search_index = 0
                        searching = True
                        last_update = (pygame.time.get_ticks())
                        status = "Searching..."
                        status_color = BLACK
                    except ValueError as error:
                        path = None
                        explored = []
                        visible_explored = []
                        searching = False
                        status = str(error)
                        status_color = ERROR
        # ----------------------------------
        # Animate explored nodes
        # ----------------------------------
        if searching:
            current_time = pygame.time.get_ticks()
            if current_time - last_update >= SEARCH_INTERVAL:
                last_update = current_time
                if search_index < len(explored):
                    visible_explored.append(explored[search_index])
                    search_index += 1
                # Search animation completed
                if search_index >= len(explored):
                    searching = False
                    if path is not None:
                        status = (f"Path length: {len(path) - 1} | Explored nodes: {len(explored)}")
                        status_color = SUCCESS
                        print("\nA* Search Result")
                        print("Start:", start)
                        print("Goal:", goal)
                        print("Path:", path)
                        print("Path length:", len(path) - 1)
                        print("Explored nodes:", len(explored))
                    else:
                        status = "No valid path found."
                        status_color = ERROR
        # ----------------------------------
        # Render interface
        # ----------------------------------
        screen.fill(BACKGROUND)
        draw_controls()
        draw_grid(start, goal, visible_explored)
        # Display final path after search animation
        if not searching:
            draw_path(path)
            # Keep start and goal labels visible
            if start == goal:
                draw_centered_text("A/B", cell_center(start))
            else:
                draw_centered_text("A", cell_center(start))
                draw_centered_text("B", cell_center(goal))
        # Display search result
        draw_text(status, 75, 675, status_color)
        pygame.display.flip()
        clock.tick(60)


if __name__ == "__main__":
    main()
