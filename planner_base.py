import random
import time
from typing import Dict, List, Optional

from config import GOAL_RADIUS_CELLS, MAX_ITERATIONS, STEP_CELLS
from grid_map import GridMap
from node import Cell, Node


class PlannerBase:

    name = "Base"

    def __init__(
        self,
        grid_map: GridMap,
        start: Cell,
        goal: Cell,
        step_cells: int = STEP_CELLS,
        goal_radius: float = GOAL_RADIUS_CELLS,
        max_iterations: int = MAX_ITERATIONS,
        goal_bias: float = 0.05,
    ):
        self.map = grid_map
        self.start = start
        self.goal = goal
        self.step_cells = step_cells
        self.goal_radius = goal_radius
        self.max_iterations = max_iterations
        self.goal_bias = goal_bias

        self.nodes: List[Node] = [Node(start[0], start[1], parent=-1, cost=0.0)]
        self.iterations = 0
        self.finished = False
        self.success = False
        self.path: List[Cell] = []
        self.final_node_index: Optional[int] = None

        self.start_time = time.perf_counter()
        self.finish_time: Optional[float] = None

    def elapsed_ms(self) -> float:
        end = self.finish_time if self.finish_time is not None else time.perf_counter()
        return (end - self.start_time) * 1000

    def distance(self, a: Cell, b: Cell) -> int:
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def sample_free_cell(self) -> Cell:
        if random.random() < self.goal_bias:
            return self.goal

        while True:
            x = random.randint(0, self.map.cols - 1)
            y = random.randint(0, self.map.rows - 1)
            if self.map.is_free(x, y):
                return x, y

    def nearest_node_index(self, target: Cell) -> int:
        best_index = 0
        best_distance = self.distance(self.nodes[0].cell(), target)

        for i in range(1, len(self.nodes)):
            current_distance = self.distance(self.nodes[i].cell(), target)
            if current_distance < best_distance:
                best_distance = current_distance
                best_index = i

        return best_index

    def steer_route(self, from_cell: Cell, to_cell: Cell) -> List[Cell]:
        return self.map.manhattan_route(from_cell, to_cell, max_steps=self.step_cells)

    def add_node(
        self,
        cell: Cell,
        parent_index: int,
        cost: Optional[float] = None,
        route_from_parent: Optional[List[Cell]] = None,
    ) -> int:
        parent = self.nodes[parent_index]

        if route_from_parent is None:
            route_from_parent = self.map.manhattan_route(parent.cell(), cell)

        if cost is None:
            cost = parent.cost + len(route_from_parent) - 1

        self.nodes.append(
            Node(
                cell[0],
                cell[1],
                parent=parent_index,
                cost=cost,
                route_from_parent=route_from_parent,
            )
        )
        return len(self.nodes) - 1

    def try_connect_goal(self, node_index: int) -> bool:
        node = self.nodes[node_index]
        node_cell = node.cell()

        if self.distance(node_cell, self.goal) > self.goal_radius:
            return False

        route_to_goal = self.map.manhattan_route(node_cell, self.goal)
        if not self.map.route_is_free(route_to_goal):
            return False

        goal_cost = node.cost + len(route_to_goal) - 1
        goal_index = self.add_node(
            self.goal,
            node_index,
            cost=goal_cost,
            route_from_parent=route_to_goal,
        )
        self.final_node_index = goal_index
        self.path = self.reconstruct_full_cell_path(goal_index)
        self.success = True
        self.finished = True
        self.finish_time = time.perf_counter()
        return True

    def reconstruct_full_cell_path(self, node_index: int) -> List[Cell]:

        chain = []
        current = node_index
        while current != -1:
            chain.append(current)
            current = self.nodes[current].parent

        chain.reverse()
        if not chain:
            return []

        full_path = [self.nodes[chain[0]].cell()]
        for index in chain[1:]:
            route = self.nodes[index].route_from_parent
            if route is None:
                parent = self.nodes[self.nodes[index].parent]
                route = self.map.manhattan_route(parent.cell(), self.nodes[index].cell())
            full_path.extend(route[1:])

        return full_path

    def path_length(self, path: Optional[List[Cell]] = None) -> int:
        if path is None:
            path = self.path
        if len(path) < 2:
            return 0
        return len(path) - 1

    def finish_without_success_if_needed(self) -> None:
        if self.iterations >= self.max_iterations and not self.finished:
            self.finished = True
            self.finish_time = time.perf_counter()

    def iterate(self) -> None:
        raise NotImplementedError

    def run_until_finished(self) -> Dict[str, float]:
        while not self.finished:
            self.iterate()

        return {
            "name": self.name,
            "success": 1 if self.success else 0,
            "time_ms": self.elapsed_ms(),
            "iterations": self.iterations,
            "nodes": len(self.nodes),
            "path_length": self.path_length() if self.success else 0,
        }
