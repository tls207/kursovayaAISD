from planner_base import PlannerBase


class RRT(PlannerBase):

    name = "RRT"

    def iterate(self) -> None:
        if self.finished:
            return

        self.iterations += 1

        random_cell = self.sample_free_cell()
        nearest_index = self.nearest_node_index(random_cell)
        nearest_cell = self.nodes[nearest_index].cell()

        route = self.steer_route(nearest_cell, random_cell)
        new_cell = route[-1]

        if new_cell != nearest_cell and self.map.route_is_free(route):
            new_index = self.add_node(new_cell, nearest_index, route_from_parent=route)
            self.try_connect_goal(new_index)

        self.finish_without_success_if_needed()
