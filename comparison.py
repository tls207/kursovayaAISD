from config import (
    GOAL_RADIUS_CELLS,
    MAX_ITERATIONS,
    RRTSTAR_EXTRA_ITERATIONS_AFTER_FIRST_PATH,
    STEP_CELLS,
)
from fast_rrt import FastRRT
from grid_map import GridMap
from node import Cell
from rrt import RRT
from rrt_star import RRTStar


def create_planner(name: str, grid_map: GridMap, start: Cell, goal: Cell):
    common = {
        "grid_map": grid_map,
        "start": start,
        "goal": goal,
        "step_cells": STEP_CELLS,
        "goal_radius": GOAL_RADIUS_CELLS,
        "max_iterations": MAX_ITERATIONS,
    }

    if name == "RRT":
        return RRT(**common, goal_bias=0.06)

    if name == "RRT*":
        return RRTStar(
            **common,
            goal_bias=0.06,
            neighbor_radius=6.0,
            extra_iterations_after_first_path=RRTSTAR_EXTRA_ITERATIONS_AFTER_FIRST_PATH,
        )

    if name == "Fast-RRT":
        return FastRRT(
            **common,
            goal_bias=0.10,
            explored_radius=4.0,
            random_steer_attempts=10,
            smoothing_iterations=100,
        )

    raise ValueError(f"Unknown planner name: {name}")


def compare_algorithms(base_map: GridMap, start: Cell, goal: Cell, runs: int = 10) -> None:
    names = ["RRT", "RRT*", "Fast-RRT"]
    all_results = {name: [] for name in names}

    print("\n" + "=" * 80)
    print("СРАВНЕНИЕ АЛГОРИТМОВ")
    print("=" * 80)
    print(f"Запусков каждого алгоритма: {runs}")

    for name in names:
        for _ in range(runs):
            planner = create_planner(name, base_map.copy(), start, goal)
            all_results[name].append(planner.run_until_finished())

    header = (
        f"{'Алгоритм':<12} | {'Успешность':<10} | {'Время, мс':<12} | "
        f"{'Итерации':<10} | {'Узлы':<10} | {'Длина пути':<12}"
    )
    print("-" * len(header))
    print(header)
    print("-" * len(header))

    for name in names:
        results = all_results[name]
        success_count = sum(r["success"] for r in results)
        successful = [r for r in results if r["success"]]

        avg_time = sum(r["time_ms"] for r in results) / len(results)
        avg_iter = sum(r["iterations"] for r in results) / len(results)
        avg_nodes = sum(r["nodes"] for r in results) / len(results)
        avg_path = sum(r["path_length"] for r in successful) / len(successful) if successful else 0
        success_rate = success_count / runs * 100

        print(
            f"{name:<12} | {success_rate:>8.1f}% | {avg_time:>10.2f} | "
            f"{avg_iter:>10.1f} | {avg_nodes:>10.1f} | {avg_path:>12.2f}"
        )

    print("-" * len(header))

