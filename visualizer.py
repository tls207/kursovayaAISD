import tkinter as tk

from comparison import compare_algorithms, create_planner
from config import (
    CELL_SIZE,
    COLS,
    COLOR_BG,
    COLOR_FAST_TREE,
    COLOR_FREE,
    COLOR_GOAL,
    COLOR_GRID,
    COLOR_OBSTACLE,
    COLOR_PATH,
    COLOR_RAW_PATH,
    COLOR_START,
    COLOR_TREE,
    FRAME_DELAY_MS,
    ROWS,
    STEPS_PER_FRAME,
    STEP_CELLS,
    COLOR_TEXT,
)
from fast_rrt import FastRRT
from grid_map import GridMap
from node import Cell


class App:
 

    def __init__(self):
        self.root = tk.Tk()
        self.root.title("RRT / RRT* / Fast-RRT")
        self.root.resizable(False, False)

        self.grid_map = GridMap(COLS, ROWS)
        self.start: Cell = (1, 1)
        self.goal: Cell = (COLS - 2, ROWS - 2)
        self.grid_map.generate_demo_obstacles(self.start, self.goal)

        self.current_algorithm = "RRT"
        self.planner = None
        self.paused = False
        self.show_tree = True

        self.create_widgets()
        self.bind_keys()
        self.draw()
        self.loop()

    def create_widgets(self) -> None:
        self.root.configure(bg=COLOR_BG)

        top = tk.Frame(self.root, bg=COLOR_BG)
        top.pack(fill="x", padx=6, pady=6)

        tk.Button(top, text="RRT", width=10, command=lambda: self.restart("RRT")).pack(side="left", padx=2)
        tk.Button(top, text="RRT*", width=10, command=lambda: self.restart("RRT*")).pack(side="left", padx=2)
        tk.Button(top, text="Fast-RRT", width=10, command=lambda: self.restart("Fast-RRT")).pack(side="left", padx=2)
        tk.Button(top, text="Restart", width=10, command=lambda: self.restart()).pack(side="left", padx=2)
        tk.Button(top, text="New map", width=10, command=self.new_map).pack(side="left", padx=2)
        tk.Button(top, text="Compare", width=10, command=self.compare).pack(side="left", padx=2)
        tk.Button(top, text="Show tree", width=10, command=self.toggle_tree).pack(side="left", padx=2)

        self.info_label = tk.Label(
            self.root,
            text="Нажмите RRT / RRT* / Fast-RRT для запуска",
            bg=COLOR_BG,
            fg=COLOR_TEXT,
            anchor="w",
            font=("Arial", 12),
        )
        self.info_label.pack(fill="x", padx=8, pady=(0, 6))

        self.canvas = tk.Canvas(
            self.root,
            width=COLS * CELL_SIZE,
            height=ROWS * CELL_SIZE,
            highlightthickness=1,
            highlightbackground="#999999",
        )
        self.canvas.pack(padx=6, pady=(0, 6))
        self.canvas.bind("<Button-1>", self.on_mouse)

    def bind_keys(self) -> None:
        self.root.bind("<Key>", self.on_key)

    def restart(self, name=None) -> None:
        if name is not None:
            self.current_algorithm = name
        self.planner = create_planner(self.current_algorithm, self.grid_map.copy(), self.start, self.goal)
        self.paused = False

    def new_map(self) -> None:
        self.grid_map.generate_demo_obstacles(self.start, self.goal)
        self.restart(self.current_algorithm)

    def compare(self) -> None:
        compare_algorithms(self.grid_map.copy(), self.start, self.goal, runs=10)

    def toggle_tree(self) -> None:
        self.show_tree = not self.show_tree

    def on_key(self, event) -> None:
        key = event.keysym.lower()

        if key == "escape":
            self.root.destroy()
        elif key == "1":
            self.restart("RRT")
        elif key == "2":
            self.restart("RRT*")
        elif key == "3":
            self.restart("Fast-RRT")
        elif key == "space":
            self.paused = not self.paused
        elif key == "r":
            self.restart()
        elif key == "n":
            self.new_map()
        elif key == "c":
            self.compare()
        elif key == "t":
            self.toggle_tree()

    def on_mouse(self, event) -> None:
        x = event.x // CELL_SIZE
        y = event.y // CELL_SIZE
        self.grid_map.toggle_obstacle(x, y, self.start, self.goal)
        self.restart(self.current_algorithm)
        self.paused = True

    def loop(self) -> None:
        if self.planner is not None and not self.paused and not self.planner.finished:
            for _ in range(STEPS_PER_FRAME):
                if self.planner.finished:
                    break
                self.planner.iterate()

        self.draw()
        self.root.after(FRAME_DELAY_MS, self.loop)

    def cell_center(self, cell: Cell):
        x, y = cell
        return x * CELL_SIZE + CELL_SIZE // 2, y * CELL_SIZE + CELL_SIZE // 2

    def draw(self) -> None:
        self.canvas.delete("all")
        self.draw_grid()

        if self.planner is not None:
            if self.show_tree:
                self.draw_tree()
            self.draw_path()

        self.draw_circle(self.start, COLOR_START, 9)
        self.draw_circle(self.goal, COLOR_GOAL, 9)
        self.update_info()

    def draw_grid(self) -> None:
        for y in range(ROWS):
            for x in range(COLS):
                x1 = x * CELL_SIZE
                y1 = y * CELL_SIZE
                x2 = x1 + CELL_SIZE
                y2 = y1 + CELL_SIZE
                fill = COLOR_OBSTACLE if self.grid_map.grid[y][x] else COLOR_FREE
                self.canvas.create_rectangle(x1, y1, x2, y2, fill=fill, outline=COLOR_GRID)

    def draw_circle(self, cell: Cell, color: str, radius: int) -> None:
        x, y = self.cell_center(cell)
        self.canvas.create_oval(x - radius, y - radius, x + radius, y + radius, fill=color, outline="")

    def draw_polyline(self, cells, color: str, width: int) -> None:
        if len(cells) < 2:
            return
        points = []
        for cell in cells:
            points.extend(self.cell_center(cell))
        self.canvas.create_line(*points, fill=color, width=width, joinstyle=tk.ROUND)

    def draw_tree(self) -> None:
        color = COLOR_FAST_TREE if self.planner.name == "Fast-RRT" else COLOR_TREE

        for node in self.planner.nodes:
            if node.parent == -1:
                continue

            if node.route_from_parent is not None:
                route = node.route_from_parent
            else:
                parent = self.planner.nodes[node.parent]
                route = self.grid_map.manhattan_route(parent.cell(), node.cell())

            self.draw_polyline(route, color, 1)

    def draw_path(self) -> None:
        if isinstance(self.planner, FastRRT) and len(self.planner.raw_path) > 1:
            self.draw_polyline(self.planner.raw_path, COLOR_RAW_PATH, 2)

        if len(self.planner.path) > 1:
            self.draw_polyline(self.planner.path, COLOR_PATH, 4)

    def update_info(self) -> None:
        if self.planner is None:
            self.info_label.config(text="Нажмите RRT / RRT* / Fast-RRT для запуска")
            return

        status = "пауза" if self.paused else "работает"
        if self.planner.success and not self.planner.finished and self.planner.name == "RRT*":
            status = "улучшает путь"
        if self.planner.finished:
            status = "путь найден" if self.planner.success else "путь не найден"

        path_length = self.planner.path_length() if self.planner.success else "—"
        text = (
            f"Алгоритм: {self.planner.name} | "
            f"Статус: {status} | "
            f"Итерации: {self.planner.iterations} | "
            f"Вершины: {len(self.planner.nodes)} | "
            f"Длина пути: {path_length} | "
            f"Шаг: {STEP_CELLS} клетки | "
            f"Клавиши: 1/2/3, R, N, C, T, Space"
        )
        self.info_label.config(text=text)

    def run(self) -> None:
        self.root.mainloop()
