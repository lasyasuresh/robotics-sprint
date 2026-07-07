import heapq
import matplotlib.pyplot as plt
import numpy as np
import math

# Same grid as Dijkstra — so we can compare!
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

# ── THE KEY DIFFERENCE FROM DIJKSTRA ──
def heuristic(a, b):
    # Manhattan distance — how many steps in straight line
    # ignoring obstacles
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def astar(grid, start, end):
    # Priority queue: (f_score, row, col)
    # f_score = g_score + heuristic
    # g_score = actual cost from start
    # heuristic = estimated cost to end
    
    queue = [(0 + heuristic(start, end), 0, start[0], start[1])]
    # (f_score, g_score, row, col)
    
    g_scores = {start: 0}
    came_from = {start: None}
    visited_order = []
    
    while queue:
        f, g, row, col = heapq.heappop(queue)
        current = (row, col)
        
        if current in visited_order:
            continue
            
        visited_order.append(current)
        
        if current == end:
            break
        
        neighbors = [
            (row-1, col),
            (row+1, col),
            (row, col-1),
            (row, col+1),
        ]
        
        for next_row, next_col in neighbors:
            if not (0 <= next_row < ROWS and 0 <= next_col < COLS):
                continue
            if grid[next_row][next_col] == 1:
                continue
                
            neighbor = (next_row, next_col)
            new_g = g + 1  # cost to reach neighbor
            
            if neighbor not in g_scores or new_g < g_scores[neighbor]:
                g_scores[neighbor] = new_g
                # f = actual cost + estimated remaining cost
                f_score = new_g + heuristic(neighbor, end)
                came_from[neighbor] = current
                heapq.heappush(queue, (f_score, new_g, next_row, next_col))
    
    # Reconstruct path
    path = []
    current = end
    while current is not None:
        path.append(current)
        current = came_from.get(current)
    path.reverse()
    
    return path, visited_order

def visualize_comparison(grid, dijkstra_visited, astar_visited, astar_path):
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))
    
    def draw_grid(ax, visited, path, title):
        display = np.zeros((ROWS, COLS, 3))
        
        # Draw base grid
        for r in range(ROWS):
            for c in range(COLS):
                if grid[r][c] == 1:
                    display[r][c] = [0.2, 0.2, 0.2]  # obstacle
                else:
                    display[r][c] = [0.95, 0.95, 0.95]  # free
        
        # Color visited
        for i, (r, c) in enumerate(visited):
            ratio = i / len(visited)
            display[r][c] = [ratio, 0.5, 1-ratio]
        
        # Color path
        for r, c in path:
            display[r][c] = [0, 0.8, 0]
        
        display[START[0]][START[1]] = [1, 0.8, 0]
        display[END[0]][END[1]] = [1, 0, 0]
        
        ax.imshow(display)
        ax.set_title(title, fontsize=13, fontweight='bold')
        ax.text(START[1], START[0], 'S', ha='center',
                va='center', fontsize=12, fontweight='bold')
        ax.text(END[1], END[0], 'E', ha='center',
                va='center', fontsize=12, fontweight='bold', color='white')
        
        for i in range(ROWS+1):
            ax.axhline(i-0.5, color='white', linewidth=0.5)
        for j in range(COLS+1):
            ax.axvline(j-0.5, color='white', linewidth=0.5)
        
        ax.set_xlabel(f'Cells explored: {len(visited)} | Path: {len(path)-1} steps')
    
    # Run Dijkstra for comparison
    import heapq as hq
    def run_dijkstra():
        q = [(0, START[0], START[1])]
        costs = {START: 0}
        cf = {START: None}
        vo = []
        while q:
            cost, r, c = hq.heappop(q)
            cur = (r, c)
            vo.append(cur)
            if cur == END:
                break
            for nr, nc in [(r-1,c),(r+1,c),(r,c-1),(r,c+1)]:
                if 0<=nr<ROWS and 0<=nc<COLS and grid[nr][nc]!=1:
                    nb = (nr, nc)
                    nc2 = cost + 1
                    if nb not in costs or nc2 < costs[nb]:
                        costs[nb] = nc2
                        cf[nb] = cur
                        hq.heappush(q, (nc2, nr, nc))
        path = []
        cur = END
        while cur:
            path.append(cur)
            cur = cf.get(cur)
        path.reverse()
        return path, vo
    
    d_path, d_visited = run_dijkstra()
    
    draw_grid(axes[0], d_visited, d_path,
              f'Dijkstra — explores {len(d_visited)} cells')
    draw_grid(axes[1], astar_visited, astar_path,
              f'A* — explores only {len(astar_visited)} cells')
    
    plt.suptitle('Dijkstra vs A* — Same Grid, Same Path, Different Efficiency',
                 fontsize=13, fontweight='bold')
    plt.tight_layout()
    plt.savefig('astar_vs_dijkstra.png', dpi=150, bbox_inches='tight')
    plt.show()
    
    print(f"\nDijkstra explored: {len(d_visited)} cells")
    print(f"A* explored:       {len(astar_visited)} cells")
    print(f"A* is {len(d_visited)/len(astar_visited):.1f}x more efficient!")
    print(f"Both found path of length: {len(astar_path)-1} steps")

# ── RUN ──
path, visited = astar(grid, START, END)
visualize_comparison(grid, None, visited, path)