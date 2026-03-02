# assignment1.py

from collections import deque

# ==============================
# READ INPUT
# ==============================

def read_input(filename):
    with open(filename, 'r') as f:
        lines = [line.strip() for line in f.readlines()]

    index = 0
    N, M = map(int, lines[index].split())
    index += 1

    grid = []
    for _ in range(N):
        grid.append(lines[index])
        index += 1

    R = int(lines[index])
    index += 1

    robots = []

    for _ in range(R):
        robot_id, priority, energy = map(int, lines[index].split())
        index += 1

        startX, startY = map(int, lines[index].split())
        index += 1

        goalX, goalY = map(int, lines[index].split())
        index += 1

        K = int(lines[index])
        index += 1

        checkpoints = []
        for _ in range(K):
            cpX, cpY = map(int, lines[index].split())
            index += 1
            checkpoints.append((cpX, cpY))

        robots.append({
            "id": robot_id,
            "priority": priority,
            "energy": energy,
            "start": (startX, startY),
            "goal": (goalX, goalY),
            "checkpoints": checkpoints
        })

    return N, M, grid, robots


# ==============================
# HELPER FUNCTIONS
# ==============================

def in_bounds(x, y, M, N):
    return 0 <= x < M and 0 <= y < N


def get_cell(grid, x, y, N):
    # Convert (x,y) to correct row index
    # grid[0] is top row (y = N-1)
    return grid[N - 1 - y][x]


def get_neighbors(x, y, grid, M, N):
    cell = get_cell(grid, x, y, N)

    directions = []

    if cell == '^':
        directions = [(0, 1)]
    elif cell == 'v':
        directions = [(0, -1)]
    elif cell == '<':
        directions = [(-1, 0)]
    elif cell == '>':
        directions = [(1, 0)]
    else:
        directions = [(0,1), (0,-1), (1,0), (-1,0), (0,0)]  # include wait

    neighbors = []

    for dx, dy in directions:
        nx, ny = x + dx, y + dy
        if in_bounds(nx, ny, M, N):
            if get_cell(grid, nx, ny, N) != 'X':
                neighbors.append((nx, ny))

    return neighbors


# ==============================
# BFS PLANNER
# ==============================

def bfs_plan(robot, grid, N, M, reservations):

    start = robot["start"]
    goal = robot["goal"]
    checkpoints = robot["checkpoints"]
    energy_limit = robot["energy"]

    queue = deque()
    visited = set()

    # state: (x, y, checkpoint_index, time)
    queue.append((start[0], start[1], 0, 0, []))

    while queue:
        x, y, cp_index, time, path = queue.popleft()

        if time > energy_limit:
            continue

        state_key = (x, y, cp_index, time)
        if state_key in visited:
            continue
        visited.add(state_key)

        current_path = path + [(x, y)]

        # Check if reached checkpoint
        if cp_index < len(checkpoints):
            if (x, y) == checkpoints[cp_index]:
                cp_index += 1

        # Check goal condition
        if cp_index == len(checkpoints) and (x, y) == goal:
            return current_path

        for nx, ny in get_neighbors(x, y, grid, M, N):

            next_time = time + 1

            if next_time > energy_limit:
                continue

            # Collision check
            if (nx, ny, next_time) in reservations:
                continue

            queue.append((nx, ny, cp_index, next_time, current_path))

    return None


# ==============================
# MAIN LOGIC
# ==============================

def main():
    N, M, grid, robots = read_input("input.txt")

    # Sort by descending priority
    robots.sort(key=lambda r: -r["priority"])

    reservations = set()
    results = {}

    for robot in robots:
        path = bfs_plan(robot, grid, N, M, reservations)

        if path is None:
            results[robot["id"]] = None
        else:
            results[robot["id"]] = path

            for t, (x, y) in enumerate(path):
                reservations.add((x, y, t))

            # Reserve goal position for future times
            goal_x, goal_y = path[-1]
            for future_t in range(len(path), robot["energy"] + 1):
                reservations.add((goal_x, goal_y, future_t))

    # Write output
    with open("output.txt", "w") as f:
        for robot_id in sorted(results.keys()):

            path = results[robot_id]

            if path is None:
                f.write(f"Error: No valid path found for Robot {robot_id}\n\n")
            else:
                f.write(f"Robot {robot_id}:\n")

                path_str = " -> ".join(f"({x},{y})" for x, y in path)
                f.write(f"Path: {path_str}\n")

                T = len(path) - 1
                f.write(f"Total Time: {T}\n")
                f.write(f"Total Energy: {T}\n\n")


if __name__ == "__main__":
    main()