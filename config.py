# Основные настройки проекта

COLS = 30
ROWS = 20
CELL_SIZE = 30

# Один шаг дерева в клетках.
STEP_CELLS = 5

# Если вершина дерева ближе этого расстояния к цели, алгоритм пробует соединиться с целью.
GOAL_RADIUS_CELLS = 5

MAX_ITERATIONS = 5000

# колчиество итераций RRT* для улучшения
RRTSTAR_EXTRA_ITERATIONS_AFTER_FIRST_PATH = 700

STEPS_PER_FRAME = 30
FRAME_DELAY_MS = 16

# Цвета интерфейса
COLOR_FREE = "#f5f5f5"
COLOR_GRID = "#cccccc"
COLOR_OBSTACLE = "#222222"
COLOR_START = "#00aa55"
COLOR_GOAL = "#dd3333"
COLOR_TREE = "#777777"
COLOR_FAST_TREE = "#6690cc"
COLOR_PATH = "#1455dd"
COLOR_RAW_PATH = "#e6b800"
COLOR_BG = "#eeeeee"
COLOR_TEXT = "#000000"