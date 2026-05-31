import random
from typing import List, Optional

from node import Cell


class GridMap:
    """Карта-сетка.

    grid[y][x] = 0 — свободная клетка
    grid[y][x] = 1 — препятствие
    """

    def __init__(self, cols: int, rows: int):
        self.cols = cols
        self.rows = rows
        self.grid = [[0 for _ in range(cols)] for _ in range(rows)]

    def copy(self) -> "GridMap":
        new_map = GridMap(self.cols, self.rows)
        new_map.grid = [row[:] for row in self.grid]
        return new_map

    def clear(self) -> None:
        for y in range(self.rows):
            for x in range(self.cols):
                self.grid[y][x] = 0

    def in_bounds(self, x: int, y: int) -> bool:
        return 0 <= x < self.cols and 0 <= y < self.rows

    def is_free(self, x: int, y: int) -> bool:
        return self.in_bounds(x, y) and self.grid[y][x] == 0

    def set_obstacle(self, x: int, y: int, value: int) -> None:
        if self.in_bounds(x, y):
            self.grid[y][x] = value

    def toggle_obstacle(self, x: int, y: int, start: Cell, goal: Cell) -> None:
        if not self.in_bounds(x, y):
            return
        if (x, y) == start or (x, y) == goal:
            return
        self.grid[y][x] = 1 - self.grid[y][x]

    def manhattan_route(self, start: Cell, target: Cell, max_steps: Optional[int] = None) -> List[Cell]:

        x, y = start
        tx, ty = target
        route = [(x, y)]
        steps_done = 0

        while (x, y) != (tx, ty):
            if max_steps is not None and steps_done >= max_steps:
                break

            dx = tx - x
            dy = ty - y

            if abs(dx) >= abs(dy) and dx != 0:
                x += 1 if dx > 0 else -1
            elif dy != 0:
                y += 1 if dy > 0 else -1

            route.append((x, y))
            steps_done += 1

        return route

    def route_is_free(self, route: List[Cell]) -> bool:
        for x, y in route:
            if not self.is_free(x, y):
                return False
        return True

    def generate_demo_obstacles(self, start: Cell, goal: Cell) -> None:

        self.clear()

        # Вертикальные стены с проходами
        for y in range(2, self.rows - 2):
            if y not in (5, 6, 14):
                self.set_obstacle(8, y, 1)

        for y in range(1, self.rows - 3):
            if y not in (3, 12, 13):
                self.set_obstacle(16, y, 1)

        for y in range(4, self.rows - 1):
            if y not in (8, 9, 17):
                self.set_obstacle(23, y, 1)

        # Горизонтальные блоки
        for x in range(3, 12):
            if x not in (6, 7):
                self.set_obstacle(x, 15, 1)

        for x in range(17, 27):
            if x not in (21, 22):
                self.set_obstacle(x, 4, 1)

        # Немного случайных одиночных препятстви
        for _ in range(25):
            x = random.randint(1, self.cols - 2)
            y = random.randint(1, self.rows - 2)
            self.set_obstacle(x, y, 1)

        # Очищаем старт и цель с небольшим радиусом
        for cx, cy in (start, goal):
            for dx in range(-1, 2):
                for dy in range(-1, 2):
                    self.set_obstacle(cx + dx, cy + dy, 0)
