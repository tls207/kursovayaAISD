import random
from typing import List

from node import Cell
from planner_base import PlannerBase


class FastRRT(PlannerBase):

    name = "Fast-RRT"

    def __init__(
        self,
        *args,
        explored_radius: float = 4.0,
        random_steer_attempts: int = 10,
        smoothing_iterations: int = 100,
        **kwargs,
    ):
        super().__init__(*args, **kwargs)
        self.explored_radius = explored_radius
        self.random_steer_attempts = random_steer_attempts
        self.smoothing_iterations = smoothing_iterations
        self.raw_path: List[Cell] = []

    def is_in_explored_area(self, cell: Cell) -> bool:
        for node in self.nodes:
            if self.distance(node.cell(), cell) <= self.explored_radius:
                return True
        return False

    def fast_sample_free_cell(self) -> Cell:
        if random.random() < self.goal_bias:
            return self.goal

        for _ in range(60):
            x = random.randint(0, self.map.cols - 1)
            y = random.randint(0, self.map.rows - 1)
            cell = (x, y)
            if self.map.is_free(x, y) and not self.is_in_explored_area(cell):
                return cell

        return self.sample_free_cell()

    def random_steer_route(self, from_cell: Cell) -> List[Cell]:
        """Случайный ход на несколько клеток, только 4 направления."""

        x, y = from_cell
        route = [(x, y)]

        for _ in range(self.step_cells):
            dx, dy = random.choice([(1, 0), (-1, 0), (0, 1), (0, -1)])
            nx = x + dx
            ny = y + dy

            if not self.map.in_bounds(nx, ny):
                break

            x, y = nx, ny
            route.append((x, y))

        return route

    def smooth_path(self, path: List[Cell]) -> List[Cell]:
        if len(path) <= 2:
            return path[:]

        result = path[:]

        for _ in range(self.smoothing_iterations):
            if len(result) <= 2:
                break

            i = random.randint(0, len(result) - 2)
            j = random.randint(i + 1, len(result) - 1)

            if j <= i + 1:
                continue

            route = self.map.manhattan_route(result[i], result[j])
            old_length = j - i
            new_length = len(route) - 1

            if self.map.route_is_free(route) and new_length < old_length:
                result = result[:i] + route + result[j + 1:]

        return result

    def try_connect_goal(self, node_index: int) -> bool:
        connected = super().try_connect_goal(node_index)
        if connected:
            self.raw_path = self.path[:]
            self.path = self.smooth_path(self.path)
        return connected

    def iterate(self) -> None:
        if self.finished:
            return

        self.iterations += 1

        random_cell = self.fast_sample_free_cell()
        nearest_index = self.nearest_node_index(random_cell)
        nearest_cell = self.nodes[nearest_index].cell()

        route = self.steer_route(nearest_cell, random_cell)
        new_cell = route[-1]

        can_add = new_cell != nearest_cell and self.map.route_is_free(route)

        if not can_add:
            for _ in range(self.random_steer_attempts):
                candidate_route = self.random_steer_route(nearest_cell)
                candidate_cell = candidate_route[-1]

                if candidate_cell != nearest_cell and self.map.route_is_free(candidate_route):
                    route = candidate_route
                    new_cell = candidate_cell
                    can_add = True
                    break

        if can_add:
            new_index = self.add_node(new_cell, nearest_index, route_from_parent=route)
            self.try_connect_goal(new_index)

        self.finish_without_success_if_needed()
