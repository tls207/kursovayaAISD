from dataclasses import dataclass
from typing import List, Optional, Tuple

Cell = Tuple[int, int]


@dataclass
class Node:

    x: int
    y: int
    parent: int
    cost: float = 0.0

    route_from_parent: Optional[List[Cell]] = None

    def cell(self) -> Cell:
        return self.x, self.y
