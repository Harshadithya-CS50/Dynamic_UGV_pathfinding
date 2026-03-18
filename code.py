import numpy as np
import heapq
import math
import matplotlib.pyplot as plt
import time

INF = float('inf')

# -----------------------------
# Heuristic (Euclidean)
# -----------------------------
def heuristic(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

# -----------------------------
# Grid generation (unknown obstacles hidden)
# -----------------------------
def generate_grid(size=70, density=0.2):
    grid = np.zeros((size, size))
    for i in range(size):
        for j in range(size):
            if np.random.rand() < density:
                grid[i][j] = 1
    return grid

# -----------------------------
# D* Lite Class
# -----------------------------
class DStarLite:
    def __init__(self, grid, start, goal):
        self.grid = grid
        self.start = start
        self.goal = goal
        self.rows, self.cols = grid.shape

        self.g = {}
        self.rhs = {}
        self.U = []
        self.km = 0

        for i in range(self.rows):
            for j in range(self.cols):
                self.g[(i,j)] = INF
                self.rhs[(i,j)] = INF

        self.rhs[self.goal] = 0
        heapq.heappush(self.U, (self.calculate_key(self.goal), self.goal))

    def calculate_key(self, s):
        return (min(self.g[s], self.rhs[s]) + heuristic(self.start, s) + self.km,
                min(self.g[s], self.rhs[s]))

    def get_neighbors(self, s):
        directions = [(-1,0),(1,0),(0,-1),(0,1),
                      (-1,-1),(1,1),(-1,1),(1,-1)]
        neighbors = []
        for d in directions:
            n = (s[0]+d[0], s[1]+d[1])
            if 0 <= n[0] < self.rows and 0 <= n[1] < self.cols:
                if self.grid[n] == 0:
                    neighbors.append(n)
        return neighbors

    def update_vertex(self, u):
        if u != self.goal:
            self.rhs[u] = min(
                [self.g[s] + heuristic(u, s) for s in self.get_neighbors(u)] or [INF]
            )

        # Remove u from queue
        self.U = [(k, s) for (k, s) in self.U if s != u]
        heapq.heapify(self.U)

        if self.g[u] != self.rhs[u]:
            heapq.heappush(self.U, (self.calculate_key(u), u))

    def compute_shortest_path(self):
        while self.U:
            k_old, u = heapq.heappop(self.U)
            k_new = self.calculate_key(u)

            if k_old < k_new:
                heapq.heappush(self.U, (k_new, u))
            elif self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                for s in self.get_neighbors(u):
                    self.update_vertex(s)
            else:
                self.g[u] = INF
                self.update_vertex(u)
                for s in self.get_neighbors(u):
                    self.update_vertex(s)

    def get_path(self):
        path = [self.start]
        current = self.start

        while current != self.goal:
            neighbors = self.get_neighbors(current)
            if not neighbors:
                return None

            current = min(neighbors, key=lambda s: self.g[s])
            path.append(current)

        return path

# -----------------------------
# Simulate dynamic obstacles
# -----------------------------
def add_dynamic_obstacles(grid, probability=0.05):
    new_grid = grid.copy()
    for i in range(grid.shape[0]):
        for j in range(grid.shape[1]):
            if np.random.rand() < probability:
                new_grid[i][j] = 1
    return new_grid

# -----------------------------
# Visualization
# -----------------------------
def plot(grid, path, start, goal):
    plt.imshow(grid, cmap='gray_r')
    if path:
        x, y = zip(*path)
        plt.plot(y, x, linewidth=2)
    plt.scatter(start[1], start[0])
    plt.scatter(goal[1], goal[0])
    plt.title("D* Lite Path Planning")
    plt.show()

# -----------------------------
# Main simulation
# -----------------------------
def run_dstar(size=70, density=0.2):
    grid = generate_grid(size, density)
    start = (0, 0)
    goal = (size-1, size-1)

    grid[start] = 0
    grid[goal] = 0

    dstar = DStarLite(grid, start, goal)

    start_time = time.time()

    dstar.compute_shortest_path()
    path = dstar.get_path()

    # Simulate dynamic update
    grid = add_dynamic_obstacles(grid, 0.02)
    dstar.grid = grid
    dstar.km += heuristic(start, start)

    dstar.compute_shortest_path()
    new_path = dstar.get_path()

    end_time = time.time()

    print("\n--- Dynamic Environment Results ---")
    print(f"Initial Path Found: {'Yes' if path else 'No'}")
    print(f"Replanned Path Found: {'Yes' if new_path else 'No'}")
    print(f"Execution Time: {end_time - start_time:.4f} sec")

    plot(grid, new_path, start, goal)

# -----------------------------
# Run
# -----------------------------
if __name__ == "__main__":
    run_dstar()
