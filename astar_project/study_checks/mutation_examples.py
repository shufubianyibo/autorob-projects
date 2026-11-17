"""复现复习表的启发函数反例；不改动或运行项目生产代码。"""
from collections import deque

ROWS = ('....#.', '.#..#.', 'S.#.#G', '.##...', '......')
WIDTH, HEIGHT = len(ROWS[0]), len(ROWS)
START, GOAL = (0, 2), (5, 2)


def neighbors(cell):
    x, y = cell
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        nx, ny = x + dx, y + dy
        if 0 <= nx < WIDTH and 0 <= ny < HEIGHT and ROWS[ny][nx] != '#':
            yield nx, ny


def bfs_distance():
    queue = deque([(START, 0)])
    seen = {START}
    while queue:
        cell, distance = queue.popleft()
        if cell == GOAL:
            return distance
        for neighbor in neighbors(cell):
            if neighbor not in seen:
                seen.add(neighbor)
                queue.append((neighbor, distance + 1))
    return None


def plan(squared):
    # 对照 PDF Candidate 实现：允许重复候选，按 f 升序、g 降序选取。
    # 已修复边界和回溯方向，只隔离 heuristic 的影响。
    def heuristic(cell):
        dx, dy = abs(cell[0] - GOAL[0]), abs(cell[1] - GOAL[1])
        return dx * dx + dy * dy if squared else dx + dy

    cost, parent = {START: 0}, {}
    frontier = [(heuristic(START), 0, START)]
    while frontier:
        selected = min(range(len(frontier)), key=lambda i: (frontier[i][0], -frontier[i][1]))
        _, g, current = frontier.pop(selected)
        if current == GOAL:
            path = [current]
            while current != START:
                current = parent[current]
                path.append(current)
            return path[::-1]
        for neighbor in neighbors(current):
            if g + 1 >= cost.get(neighbor, float('inf')):
                continue
            cost[neighbor] = g + 1
            parent[neighbor] = current
            frontier.append((g + 1 + heuristic(neighbor), g + 1, neighbor))
    return None


def main():
    optimal = bfs_distance()
    assert optimal == 9
    for squared, expected in ((False, 9), (True, 11)):
        path = plan(squared)
        assert path[0] == START and path[-1] == GOAL
        assert all(b in tuple(neighbors(a)) for a, b in zip(path, path[1:]))
        assert len(path) - 1 == expected
        print(f'{"squared" if squared else "Manhattan"}: {len(path)-1} moves; BFS: {optimal}')
        print(path)
    print('PASS: squared-distance mutation returns a valid but non-shortest path.')


if __name__ == '__main__':
    main()
