import random
import math
import heapq
from collections import deque

# ==========================================
# ENVIRONMENT
# 0 = Free cell, 1 = Obstacle
# ==========================================
DIRECTIONS = [(-1,0),(1,0),(0,-1),(0,1)]
COMM_RANGE = 3
DEFAULT_GRID = [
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
ROWS = len(DEFAULT_GRID)
COLS = len(DEFAULT_GRID[0])


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def is_valid(grid, node):
    row, col = node
    return 0 <= row < ROWS and 0 <= col < COLS and grid[row][col] == 0


def free_cells(grid):
    return [(r,c) for r in range(ROWS) for c in range(COLS) if grid[r][c] == 0]


def random_grid():
    # Keep generating until all free cells belong to one connected region.
    while True:
        grid = [[int(r == 0 or r == ROWS-1 or c == 0 or c == COLS-1) for c in range(COLS)] for r in range(ROWS)]
        cells = free_cells(grid)
        for r, c in random.sample(cells, 11):
            grid[r][c] = 1
        cells = free_cells(grid)
        visited = {cells[0]}
        queue = deque([cells[0]])
        while queue:
            row, col = queue.popleft()
            for dr, dc in DIRECTIONS:
                neighbor = (row+dr, col+dc)
                if is_valid(grid, neighbor) and neighbor not in visited:
                    visited.add(neighbor)
                    queue.append(neighbor)
        if len(visited) == len(cells):
            return grid


# ==========================================
# A* PATH PLANNING
# ==========================================
def heuristic(node, goal):
    return abs(node[0]-goal[0]) + abs(node[1]-goal[1])


def run_astar(grid, start, goal, blocked=()):
    if not is_valid(grid, start) or not is_valid(grid, goal) or goal in blocked:
        return None, math.inf
    open_list = [(heuristic(start, goal), start)]
    g_score = {start: 0}
    came_from = {}
    closed_set = set()
    while len(open_list) > 0:
        current_f, current = heapq.heappop(open_list)
        if current in closed_set:
            continue
        closed_set.add(current)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path, g_score[goal]
        row, col = current
        for dr, dc in DIRECTIONS:
            neighbor = (row+dr, col+dc)
            if not is_valid(grid, neighbor) or neighbor in blocked or neighbor in closed_set:
                continue
            tentative_g = g_score[current] + 1
            if neighbor not in g_score or tentative_g < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                heapq.heappush(open_list, (tentative_g + heuristic(neighbor, goal), neighbor))
    return None, math.inf


# ==========================================
# INDIVIDUAL AGENT
# ==========================================
class Agent:
    def __init__(self, name, pos, grid, interval):
        self.name = name
        self.pos = pos
        self.grid = [row.copy() for row in grid]
        self.interval = interval
        self.next_move = 0
        self.peer = None
        self.goal = None
        self.bid = math.inf
        self.winner = None
        self.path = []
        self.moves = 0

    def message(self):
        return {'name': self.name, 'position': self.pos, 'goal': self.goal, 'bid': self.bid}

    def receive(self, message):
        self.peer = message

    def calculate_bid(self):
        # The other robot stays on standby, so its current cell is blocked.
        blocked = {self.peer['position']} if self.peer else set()
        self.path, self.bid = run_astar(self.grid, self.pos, self.goal, blocked)

    def award(self):
        bids = [(self.bid, self.name)]
        if self.peer and self.peer['goal'] == self.goal:
            bids.append((self.peer['bid'], self.peer['name']))
        cost, name = min(bids)
        self.winner = name if math.isfinite(cost) else None

    def move(self):
        if self.path and len(self.path) > 1:
            self.path.pop(0)
            self.pos = self.path[0]
            self.moves += 1


def connected(agents):
    return distance(agents[0].pos, agents[1].pos) <= COMM_RANGE


def exchange(agents):
    if not connected(agents):
        return False
    a, b = agents
    a_message, b_message = a.message(), b.message()
    a.receive(b_message)
    b.receive(a_message)
    return True


def new_agents(grid, random_spawn=False):
    if random_spawn:
        cells = free_cells(grid)
        # Start within communication range to demonstrate a two-agent auction.
        pairs = [(a,b) for a in cells for b in cells if a != b and distance(a,b) <= COMM_RANGE]
        starts = random.choice(pairs)
    else:
        starts = [(8,1),(6,2)]
    return [Agent('A', starts[0], grid, 250), Agent('B', starts[1], grid, 430)]


# ==========================================
# MARKET-BASED TASK ALLOCATION
# ==========================================
def announce_task(agents, goal, now):
    for agent in agents:
        agent.goal = goal
        agent.bid = math.inf
        agent.winner = None
        agent.peer = None
        agent.path = []
        agent.moves = 0
        agent.next_move = now + agent.interval
    # Exchange task and position information before calculating bids.
    if not exchange(agents):
        return 'idle', 'Out of range: randomize positions to start a joint auction.'
    for agent in agents:
        agent.calculate_bid()
    # Exchange bids; each robot independently determines the winner.
    exchange(agents)
    for agent in agents:
        agent.award()
    winner = agents[0].winner
    if winner is None:
        return 'idle', 'No feasible path to the goal.'
    return 'running', f'Agent {winner} won the auction.'


def update_agents(agents, now):
    for agent in agents:
        if agent.winner != agent.name:
            continue
        if agent.pos == agent.goal:
            return 'done', f'Agent {agent.name} reached the goal.'
        if now >= agent.next_move:
            agent.next_move = now + agent.interval
            agent.move()
            if agent.pos == agent.goal:
                return 'done', f'Agent {agent.name} reached the goal in {agent.moves} moves.'
    return 'running', None


# ==========================================
# PYGAME INTERFACE
# ==========================================
def main():
    import pygame
    pygame.init()
    WIDTH, HEIGHT = 780, 810
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption('1.4 Multi-Agent Cooperation - Market-Based Auction')
    font = pygame.font.SysFont('arial', 18)
    small_font = pygame.font.SysFont('arial', 15)
    clock = pygame.time.Clock()
    BACKGROUND = (245,245,245)
    WHITE = (255,255,255)
    BLACK = (40,40,40)
    BUTTON = (65,120,200)
    OBSTACLE = (210,225,245)
    GRID_LINE = (90,140,220)
    robot_colors = [(240,190,65),(85,190,130)]
    CELL_SIZE = 50
    GRID_X, GRID_Y = 140, 135
    goal_input = pygame.Rect(25,38,120,36)
    play_button = pygame.Rect(155,38,145,36)
    random_button = pygame.Rect(310,38,145,36)
    spawn_button = pygame.Rect(465,38,155,36)
    reset_button = pygame.Rect(630,38,125,36)
    input_text = '2, 4'
    active = False
    grid = [row.copy() for row in DEFAULT_GRID]
    agents = new_agents(grid)
    goal = None
    state = 'idle'
    status = 'Enter a goal and start the auction.'

    def draw_text(text, x, y, text_font=font, color=BLACK):
        screen.blit(text_font.render(str(text), True, color), (x,y))

    def draw_centered_text(text, center, text_font=font, color=BLACK):
        surface = text_font.render(str(text), True, color)
        screen.blit(surface, surface.get_rect(center=center))

    def draw_button(rect, label):
        color = (45,100,180) if rect.collidepoint(pygame.mouse.get_pos()) else BUTTON
        pygame.draw.rect(screen, color, rect, border_radius=5)
        draw_centered_text(label, rect.center, small_font, WHITE)

    def cell_center(node):
        return (GRID_X+node[1]*CELL_SIZE+CELL_SIZE//2, GRID_Y+node[0]*CELL_SIZE+CELL_SIZE//2)

    def draw_grid():
        for i in range(COLS):
            draw_centered_text(i, (GRID_X+i*CELL_SIZE+CELL_SIZE//2, GRID_Y-18), small_font)
        for i in range(ROWS):
            draw_centered_text(i, (GRID_X-18, GRID_Y+i*CELL_SIZE+CELL_SIZE//2), small_font)
        for r in range(ROWS):
            for c in range(COLS):
                rect = pygame.Rect(GRID_X+c*CELL_SIZE, GRID_Y+r*CELL_SIZE, CELL_SIZE, CELL_SIZE)
                pygame.draw.rect(screen, OBSTACLE if grid[r][c] == 1 else WHITE, rect)
                pygame.draw.rect(screen, GRID_LINE, rect, 1)
                draw_centered_text(grid[r][c], rect.center, small_font)
        if goal is not None:
            r, c = goal
            rect = pygame.Rect(GRID_X+c*CELL_SIZE+2, GRID_Y+r*CELL_SIZE+2, CELL_SIZE-4, CELL_SIZE-4)
            pygame.draw.rect(screen, (200,50,50), rect, 3)
            draw_centered_text('G', rect.center, font, (200,50,50))
        for i, agent in enumerate(agents):
            if agent.winner == agent.name and agent.path and len(agent.path) > 1:
                pygame.draw.lines(screen, robot_colors[i], False, [cell_center(node) for node in agent.path], 4)
        for i, agent in enumerate(agents):
            center = cell_center(agent.pos)
            pygame.draw.circle(screen, robot_colors[i], center, 18)
            draw_centered_text(agent.name, center)

    while True:
        now = pygame.time.get_ticks()
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                return
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                active = goal_input.collidepoint(event.pos)
                if play_button.collidepoint(event.pos) and state != 'running':
                    try:
                        target = tuple(map(int, input_text.strip().strip('()').split(',')))
                        if len(target) != 2 or not is_valid(grid, target):
                            raise ValueError
                        goal = target
                        state, status = announce_task(agents, goal, now)
                    except ValueError:
                        status = 'Enter a valid free cell in row, column format.'
                elif random_button.collidepoint(event.pos) or spawn_button.collidepoint(event.pos) or reset_button.collidepoint(event.pos):
                    if reset_button.collidepoint(event.pos):
                        grid = [row.copy() for row in DEFAULT_GRID]
                        agents = new_agents(grid)
                    else:
                        if random_button.collidepoint(event.pos):
                            grid = random_grid()
                        agents = new_agents(grid, True)
                    goal = None
                    state = 'idle'
                    status = 'Enter a goal and start the auction.'
            if event.type == pygame.KEYDOWN and active:
                if event.key == pygame.K_BACKSPACE:
                    input_text = input_text[:-1]
                elif event.key == pygame.K_a and event.mod & pygame.KMOD_CTRL:
                    input_text = ''
                elif event.key == pygame.K_RETURN:
                    active = False
                elif event.unicode in '0123456789, ()-' and len(input_text) < 12:
                    input_text += event.unicode
        if state == 'running':
            state, result = update_agents(agents, now)
            if result is not None:
                status = result
        screen.fill(BACKGROUND)
        draw_text('Goal (row, col)', 25, 12, small_font)
        pygame.draw.rect(screen, WHITE, goal_input)
        pygame.draw.rect(screen, BUTTON if active else BLACK, goal_input, 2)
        draw_text(input_text, goal_input.x+8, goal_input.y+7)
        draw_button(play_button, 'Start Auction')
        draw_button(random_button, 'Random Map')
        draw_button(spawn_button, 'Random Spawn')
        draw_button(reset_button, 'Reset')
        draw_text('Known map | Communication range: 3 cells', GRID_X, 87, small_font)
        draw_grid()
        for i, agent in enumerate(agents):
            x = 25+i*375
            role = 'Winner' if agent.winner == agent.name else 'Standby' if agent.winner else 'No award'
            bid = str(agent.bid) if math.isfinite(agent.bid) else 'N/A'
            draw_text(f'Agent {agent.name} | {role}', x, 650, font, (140,100,20) if i == 0 else (30,120,65))
            draw_text(f'Position: {agent.pos} | Bid: {bid} | Moves: {agent.moves}', x, 678, small_font)
        link = 'Connected' if connected(agents) else 'Out of range'
        draw_text(f'Communication: {link} | Distance: {distance(agents[0].pos, agents[1].pos):.1f} cells', 25, 715, small_font)
        draw_text(status, 25, 744, font, (30,130,60) if state == 'done' else BLACK)
        draw_text('Blue: obstacle | Red outline: goal | Colored line: winning path', 25, 780, small_font)
        pygame.display.flip()
        clock.tick(60)


if __name__ == '__main__':
    main()
