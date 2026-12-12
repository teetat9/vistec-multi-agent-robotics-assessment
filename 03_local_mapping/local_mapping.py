import random
import math

# ==========================================
# ENVIRONMENT
# ==========================================
DIRECTIONS = [(-1,0),(1,0),(0,-1),(0,1)]
UNKNOWN = -1
ROWS = COLS = 10
SENSOR_RANGE = 2
COMM_RANGE = 3
STARTS = [(8, 1), (1, 8)]


def random_grid():
    grid = [[int(r == 0 or r == ROWS-1 or c == 0 or c == COLS-1) for c in range(COLS)] for r in range(ROWS)]
    cells = [(r,c) for r in range(1,ROWS-1) for c in range(1,COLS-1) if (r,c) not in STARTS]
    for r,c in random.sample(cells,11):
        grid[r][c] = 1
    return grid


def distance(a,b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


# ==========================================
# INDIVIDUAL AGENT
# ==========================================
class Agent:
    def __init__(self, name, pos, interval, delay):
        self.name = name
        self.pos = pos
        self.heading = None
        self.local_map = [[UNKNOWN for c in range(COLS)] for r in range(ROWS)]
        self.timestamps = [[-1 for c in range(COLS)] for r in range(ROWS)]
        self.interval = interval
        self.next_move = delay
        self.moves = 0
        self.next_position = None
        self.peers = {}

    def observe(self, grid, now):
        # Idealized local sensor: visible cells along four rays.
        row,col = self.pos
        self.local_map[row][col] = 0
        self.timestamps[row][col] = now
        for dr,dc in DIRECTIONS:
            for step in range(1,SENSOR_RANGE+1):
                r,c = row+dr*step,col+dc*step
                if not (0 <= r < ROWS and 0 <= c < COLS):
                    break
                self.local_map[r][c] = grid[r][c]
                self.timestamps[r][c] = now
                if grid[r][c] == 1:
                    break

    def plan_move(self, sensed_positions, now):
        # Dynamic obstacles are separate from the static occupancy map.
        occupied = set(sensed_positions)
        for peer in self.peers.values():
            if now - peer["timestamp"] <= 500:
                occupied.add(peer["position"])
                if peer["next_position"] is not None:
                    occupied.add(peer["next_position"])
        row,col = self.pos
        neighbors = []
        for dr,dc in DIRECTIONS:
            r_new,c_new = row+dr,col+dc
            if 0 <= r_new < ROWS and 0 <= c_new < COLS:
                if self.local_map[r_new][c_new] == 0 and (r_new,c_new) not in occupied:
                    neighbors.append((r_new,c_new))
        self.next_position = random.choice(neighbors) if neighbors else None

    def move(self, sensed_positions):
        if self.next_position is not None and self.next_position not in sensed_positions:
            r,c = self.next_position
            row,col = self.pos
            self.heading = (r-row,c-col)
            self.pos = (r,c)
            self.moves += 1
        self.next_position = None

    def message(self, now):
        return {"agent_id": self.name, "position": self.pos, "heading": self.heading,
                "next_position": self.next_position, "timestamp": now,
                "local_map": [row.copy() for row in self.local_map],
                "map_timestamps": [row.copy() for row in self.timestamps]}

    def receive_message(self, message):
        self.peers[message["agent_id"]] = {key: message[key] for key in ("position", "heading", "next_position", "timestamp")}
        return self.receive(message["local_map"], message["map_timestamps"])

    def receive(self, other_map, other_times):
        updated = 0
        for r in range(ROWS):
            for c in range(COLS):
                if other_map[r][c] == UNKNOWN:
                    continue
                if self.local_map[r][c] == UNKNOWN or other_times[r][c] > self.timestamps[r][c]:
                    if self.local_map[r][c] != other_map[r][c]:
                        updated += 1
                    self.local_map[r][c] = other_map[r][c]
                    self.timestamps[r][c] = other_times[r][c]
        return updated

    def known(self):
        return sum(cell != UNKNOWN for row in self.local_map for cell in row)


def exchange(a,b,now):
    # Snapshot both messages before either receiver modifies its map.
    a_message = a.message(now)
    b_message = b.message(now)
    return a.receive_message(b_message), b.receive_message(a_message)


def sense_agents(agent, agents):
    # Simulated proximity sensor: only adjacent robots are observable.
    return {other.pos for other in agents if other is not agent and distance(agent.pos,other.pos) == 1}


def update_agents(agents, grid, now):
    learned = [0,0]
    exchanges = 0

    def communicate():
        nonlocal exchanges
        if distance(agents[0].pos,agents[1].pos) <= COMM_RANGE:
            counts = exchange(*agents,now)
            for i in range(2):
                learned[i] += counts[i]
            exchanges += 1

    # Logical asynchronous updates are executed sequentially in this simulation.
    for agent in agents:
        if now >= agent.next_move:
            agent.observe(grid,now)
            communicate()
            agent.plan_move(sense_agents(agent,agents),now)
            communicate()
            agent.move(sense_agents(agent,agents))
            agent.observe(grid,now)
            communicate()
            agent.next_move = now + agent.interval
    return learned, exchanges


def new_agents(grid):
    agents = [Agent('A',STARTS[0],250,0), Agent('B',STARTS[1],430,700)]
    for agent in agents:
        agent.observe(grid,0)
    return agents


# ==========================================
# PYGAME INTERFACE
# ==========================================
def main():
    import pygame
    pygame.init()
    screen = pygame.display.set_mode((1080,545))
    pygame.display.set_caption('1.3 Local Environment Representation and Information Sharing')
    font = pygame.font.SysFont('arial',18)
    small = pygame.font.SysFont('arial',14)
    clock = pygame.time.Clock()
    cell_size = 30
    colors = {-1:(145,145,145),0:(255,255,255),1:(210,225,245)}
    robot_colors = [(240,190,65),(85,190,130)]
    play_button = pygame.Rect(25,20,130,36)
    random_button = pygame.Rect(170,20,160,36)
    grid = random_grid()
    agents = new_agents(grid)
    running = False
    now = 0
    packets = 0
    learned = [0,0]
    in_range = False

    def text(value,x,y,f=font,color=(35,35,35)):
        screen.blit(f.render(str(value),True,color),(x,y))

    def draw_map(data,x,y,title,shown,owner=None):
        text(title,x,y-30)
        for r in range(ROWS):
            for c in range(COLS):
                rect = pygame.Rect(x+c*cell_size,y+r*cell_size,cell_size,cell_size)
                pygame.draw.rect(screen,colors[data[r][c]],rect)
                pygame.draw.rect(screen,(90,140,220),rect,1)
                label = '?' if data[r][c] == UNKNOWN else str(data[r][c])
                surf = small.render(label,True,(40,40,40))
                screen.blit(surf,surf.get_rect(center=rect.center))
        if owner is not None:
            for name,peer in owner.peers.items():
                if now - peer["timestamp"] <= 500:
                    r,c = peer["position"]
                    center = (x+c*cell_size+15,y+r*cell_size+15)
                    pygame.draw.circle(screen,(170,70,160),center,11,2)
                    surf = small.render(name,True,(170,70,160))
                    screen.blit(surf,surf.get_rect(center=center))
        for i in shown:
            agent = agents[i]
            r,c = agent.pos
            center = (x+c*cell_size+cell_size//2,y+r*cell_size+cell_size//2)
            pygame.draw.circle(screen,robot_colors[i],center,12)
            surf = font.render(agent.name,True,(30,30,30))
            screen.blit(surf,surf.get_rect(center=center))
            if agent.heading is not None:
                dr,dc = agent.heading
                pygame.draw.line(screen,(30,30,30),center,(center[0]+dc*13,center[1]+dr*13),2)

    while True:
        dt = clock.tick(60)
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                return
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if play_button.collidepoint(event.pos):
                    running = not running
                elif random_button.collidepoint(event.pos):
                    grid = random_grid()
                    agents = new_agents(grid)
                    now = packets = 0
                    learned = [0,0]
                    in_range = False
                    running = False

        if running:
            now += dt
            counts, exchanges = update_agents(agents,grid,now)
            learned = [learned[i]+counts[i] for i in range(2)]
            packets += exchanges
            in_range = distance(agents[0].pos,agents[1].pos) <= COMM_RANGE

        screen.fill((245,245,245))
        for rect,label in [(play_button,'Pause' if running else 'Play'),(random_button,'Random Map')]:
            pygame.draw.rect(screen,(65,120,200),rect,border_radius=5)
            surf = font.render(label,True,(255,255,255))
            screen.blit(surf,surf.get_rect(center=rect.center))
        text('Sensor: 2 cells | Communication: 3 cells',355,28)
        draw_map(grid,25,110,'Ground truth (observer only)',[0,1])
        draw_map(agents[0].local_map,390,110,'Agent A local map',[0],agents[0])
        draw_map(agents[1].local_map,755,110,'Agent B local map',[1],agents[1])
        if in_range:
            points = [(25+a.pos[1]*cell_size+15,110+a.pos[0]*cell_size+15) for a in agents]
            pygame.draw.line(screen,(190,70,160),points[0],points[1],2)
        text(f'Distance: {distance(agents[0].pos,agents[1].pos):.1f} cells',25,423)
        text('Connected' if in_range else 'Out of range',25,447,color=(30,130,60) if in_range else (100,100,100))
        for i,a in enumerate(agents):
            x = 390+i*365
            text(f'Known cells: {a.known()}/100 | Moves: {a.moves}',x,423)
            text(f'Cells learned from peer: {learned[i]}',x,447)
            peer = next(iter(a.peers.values()),None)
            label = str(peer["position"]) if peer and now-peer["timestamp"] <= 500 else "Unknown / stale"
            text(f'Peer position: {label}',x,470,small)
        text(f'Map exchanges: {packets} | Gray = unknown | Blue = obstacle | White = free',25,510,small)
        pygame.display.flip()


if __name__ == '__main__':
    main()
