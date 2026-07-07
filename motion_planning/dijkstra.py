import heapq
import matplotlib.pyplot as plt
import numpy as np

# ── GRID WORLD ──────────────────────────────────────
# 0 = free space
# 1 = obstacle
# S = start (0,0)
# E = end (9,9)

grid = [
    [0, 0, 0, 1, 0, 0, 0, 0, 0, 0],
    [0, 1, 0, 1, 0, 1, 1, 1, 0, 0],
    [0, 1, 0, 0, 0, 0, 0, 1, 0, 0],
    [0, 1, 1, 1, 1, 1, 0, 1, 0, 0],
    [0, 0, 0, 0, 0, 1, 0, 1, 0, 0],
    [1, 1, 1, 1, 0, 1, 0, 0, 0, 0],
    [0, 0, 0, 1, 0, 1, 1, 1, 1, 0],
    [0, 1, 0, 1, 0, 0, 0, 0, 1, 0],
    [0, 1, 0, 0, 0, 1, 1, 0, 1, 0],
    [0, 0, 0, 1, 0, 0, 0, 0, 0, 0],
]

START = (0, 0)
END = (9, 9)
ROWS = 10
COLS = 10

def dijkstra(grid, start, end):
    # Priority queue: (cost, row, col)
    queue = [(0, start[0], start[1])]
    
    # Cost to reach each cell
    costs = {start: 0}
    
    # Remember where we came from
    came_from = {start: None}
    
    # Track visited cells for visualization
    visited_order = []
    
    while queue:
        cost, row, col = heapq.heappop(queue)
        current = (row, col)
        
        visited_order.append(current)
        
        # Reached the end!
        if current == end:
            break
            
        # Explore 4 neighbors (up, down, left, right)
        neighbors = [
            (row-1, col), # up
            (row+1, col), # down
            (row, col-1), # left
            (row, col+1), # right
        ]
        
        for next_row, next_col in neighbors:
            # Check bounds
            if not (0 <= next_row < ROWS and 0 <= next_col < COLS):
                continue
            # Check obstacle
            if grid[next_row][next_col] == 1:
                continue
                
            neighbor = (next_row, next_col)
            new_cost = cost + 1  # each step costs 1
            
            # Only update if we found cheaper path
            if neighbor not in costs or new_cost < costs[neighbor]:
                costs[neighbor] = new_cost
                came_from[neighbor] = current
                heapq.heappush(queue, (new_cost, next_row, next_col))
    
    # Reconstruct path
    path = []
    current = end
    while current is not None:
        path.append(current)
        current = came_from.get(current)
    path.reverse()
    
    return path, visited_order, costs

def visualize(grid, path, visited_order):
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))
    
    # ── LEFT: exploration order ──
    vis_grid = np.array(grid, dtype=float)
    
    # Mark obstacles
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == 1:
                vis_grid[r][c] = -1
    
    ax1 = axes[0]
    ax1.set_title('Dijkstra — Exploration Order', fontsize=14, fontweight='bold')
    
    # Draw grid
    display = np.zeros((ROWS, COLS, 3))
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == 1:
                display[r][c] = [0.2, 0.2, 0.2]  # dark grey obstacle
            else:
                display[r][c] = [0.95, 0.95, 0.95]  # light grey free
    
    # Color visited cells by order
    for i, (r, c) in enumerate(visited_order):
        ratio = i / len(visited_order)
        display[r][c] = [ratio, 0.5, 1-ratio]  # blue to red gradient
    
    # Color path
    for r, c in path:
        display[r][c] = [0, 0.8, 0]  # green path
    
    # Mark start and end
    display[START[0]][START[1]] = [1, 0.8, 0]   # yellow start
    display[END[0]][END[1]] = [1, 0, 0]          # red end
    
    ax1.imshow(display)
    ax1.text(START[1], START[0], 'S', ha='center', va='center',
             fontsize=12, fontweight='bold', color='black')
    ax1.text(END[1], END[0], 'E', ha='center', va='center',
             fontsize=12, fontweight='bold', color='white')
    
    # Draw grid lines
    for i in range(ROWS+1):
        ax1.axhline(i-0.5, color='white', linewidth=0.5)
    for j in range(COLS+1):
        ax1.axvline(j-0.5, color='white', linewidth=0.5)
    
    ax1.set_xlabel('Blue→Red = exploration order | Green = final path')
    
    # ── RIGHT: final path only ──
    ax2 = axes[1]
    ax2.set_title('Dijkstra — Final Shortest Path', fontsize=14, fontweight='bold')
    
    display2 = np.zeros((ROWS, COLS, 3))
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == 1:
                display2[r][c] = [0.2, 0.2, 0.2]
            else:
                display2[r][c] = [0.95, 0.95, 0.95]
    
    for r, c in path:
        display2[r][c] = [0, 0.8, 0]
    
    display2[START[0]][START[1]] = [1, 0.8, 0]
    display2[END[0]][END[1]] = [1, 0, 0]
    
    ax2.imshow(display2)
    ax2.text(START[1], START[0], 'S', ha='center', va='center',
             fontsize=12, fontweight='bold', color='black')
    ax2.text(END[1], END[0], 'E', ha='center', va='center',
             fontsize=12, fontweight='bold', color='white')
    
    for i in range(ROWS+1):
        ax2.axhline(i-0.5, color='white', linewidth=0.5)
    for j in range(COLS+1):
        ax2.axvline(j-0.5, color='white', linewidth=0.5)
    
    ax2.set_xlabel(f'Path length: {len(path)-1} steps')
    
    plt.tight_layout()
    plt.savefig('dijkstra_result.png', dpi=150, bbox_inches='tight')
    plt.show()
    print(f"Path found! Length: {len(path)-1} steps")
    print(f"Cells explored: {len(visited_order)}")
    print(f"Path: {path}")

# ── RUN ─────────────────────────────────────────────
path, visited_order, costs = dijkstra(grid, START, END)
visualize(grid, path, visited_order)