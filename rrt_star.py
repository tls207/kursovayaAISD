import time
from typing import List, Optional

from config import RRTSTAR_EXTRA_ITERATIONS_AFTER_FIRST_PATH
from node import Cell
from planner_base import PlannerBase


class RRTStar(PlannerBase):

    name = "RRT*"

    def __init__(
        self,
        *args,
        neighbor_radius: float = 6.0,
        extra_iterations_after_first_path: int = RRTSTAR_EXTRA_ITERATIONS_AFTER_FIRST_PATH,
        **kwargs,
    ):
        super().__init__(*args, **kwargs)
        self.neighbor_radius = neighbor_radius
        self.extra_iterations_after_first_path = extra_iterations_after_first_path
        self.first_solution_iteration: Optional[int] = None

    def near_node_indices(self, cell: Cell) -> List[int]:
        result = []
        for i, node in enumerate(self.nodes):
            if self.distance(node.cell(), cell) <= self.neighbor_radius:
                result.append(i)
        return result

    def update_descendant_costs(self, parent_index: int) -> None:
        for i, node in enumerate(self.nodes):
            if node.parent == parent_index:
                parent = self.nodes[parent_index]
                if node.route_from_parent is not None:
                    node.cost = parent.cost + len(node.route_from_parent) - 1
                else:
                    node.cost = parent.cost + self.distance(parent.cell(), node.cell())
                self.update_descendant_costs(i)

    def try_connect_goal(self, node_index: int) -> bool:
        """RRT* запоминает лучший путь, но не останавливается сразу."""

        node = self.nodes[node_index]
        node_cell = node.cell()

        if self.distance(node_cell, self.goal) > self.goal_radius:
            return False

        route_to_goal = self.map.manhattan_route(node_cell, self.goal)
        if not self.map.route_is_free(route_to_goal):
            return False

        candidate_path = self.reconstruct_full_cell_path(node_index) + route_to_goal[1:]
        candidate_length = self.path_length(candidate_path)
        first_solution = not self.success

        if first_solution or candidate_length < self.path_length(self.path):
            self.path = candidate_path
            self.success = True
            self.final_node_index = node_index

            if first_solution:
                self.first_solution_iteration = self.iterations

        return True

    def finish_without_success_if_needed(self) -> None:
        if self.finished:
            return

        if self.success and self.first_solution_iteration is not None:
            passed = self.iterations - self.first_solution_iteration
            if passed >= self.extra_iterations_after_first_path:
                self.finished = True
                self.finish_time = time.perf_counter()
                return

        if self.iterations >= self.max_iterations:
            self.finished = True
            self.finish_time = time.perf_counter()

    def iterate(self) -> None:
        if self.finished:
            return

        self.iterations += 1

        random_cell = self.sample_free_cell()
        nearest_index = self.nearest_node_index(random_cell)
        nearest_cell = self.nodes[nearest_index].cell()

        route = self.steer_route(nearest_cell, random_cell)
        new_cell = route[-1]

        if new_cell == nearest_cell or not self.map.route_is_free(route):
            self.finish_without_success_if_needed()
            return

        near_indices = self.near_node_indices(new_cell)

        # Choose parent
        best_parent = nearest_index
        best_route = route
        best_cost = self.nodes[nearest_index].cost + len(route) - 1

        for index in near_indices:
            candidate = self.nodes[index]
            candidate_route = self.map.manhattan_route(candidate.cell(), new_cell)
            candidate_cost = candidate.cost + len(candidate_route) - 1

            if candidate_cost < best_cost and self.map.route_is_free(candidate_route):
                best_parent = index
                best_route = candidate_route
                best_cost = candidate_cost

        new_index = self.add_node(new_cell, best_parent, best_cost, route_from_parent=best_route)
        new_node = self.nodes[new_index]

        # Rewire
        for index in near_indices:
            neighbor = self.nodes[index]
            neighbor_route = self.map.manhattan_route(new_cell, neighbor.cell())
            new_cost = new_node.cost + len(neighbor_route) - 1

            if new_cost < neighbor.cost and self.map.route_is_free(neighbor_route):
                neighbor.parent = new_index
                neighbor.cost = new_cost
                neighbor.route_from_parent = neighbor_route
                self.update_descendant_costs(index)

        self.try_connect_goal(new_index)
        self.finish_without_success_if_needed()
