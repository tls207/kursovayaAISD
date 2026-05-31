import csv
import random
import statistics
from pathlib import Path

import matplotlib.pyplot as plt

from config import COLS, ROWS
from grid_map import GridMap
from comparison import create_planner


# ============================================================
# Настройки эксперимента
# ============================================================

ALGORITHMS = ["RRT", "RRT*", "Fast-RRT"]

# Сколько разных карт проверить
MAP_COUNT = 5

# Сколько раз запускать каждый алгоритм на каждой карте
RUNS_PER_MAP = 10

# Начальное значение для генератора случайных чисел,
# чтобы результаты можно было повторить
BASE_SEED = 42

# Папка, куда сохраняются таблицы и графики
RESULTS_DIR = Path("experiment_results")


# ============================================================
# Создание карты
# ============================================================

def create_test_map(seed: int):
    """
    Создаёт одну тестовую карту.

    Важно:
    одна и та же карта потом используется для всех алгоритмов,
    чтобы сравнение было честным.
    """

    random.seed(seed)

    grid_map = GridMap(COLS, ROWS)
    start = (1, 1)
    goal = (COLS - 2, ROWS - 2)

    grid_map.generate_demo_obstacles(start, goal)

    return grid_map, start, goal


# ============================================================
# Запуск одного алгоритма
# ============================================================

def run_one_algorithm(algorithm_name: str, grid_map: GridMap, start, goal, seed: int):
    """
    Запускает один алгоритм на одной карте.
    Возвращает словарь с результатами.
    """

    random.seed(seed)

    # Каждый алгоритм получает копию карты,
    # чтобы он не мог изменить исходную карту.
    planner = create_planner(
        algorithm_name,
        grid_map.copy(),
        start,
        goal
    )

    result = planner.run_until_finished()

    return {
        "algorithm": algorithm_name,
        "success": int(result["success"]),
        "time_ms": float(result["time_ms"]),
        "iterations": int(result["iterations"]),
        "nodes": int(result["nodes"]),
        "path_length": float(result["path_length"]) if result["success"] else None,
    }


# ============================================================
# Проведение всех экспериментов
# ============================================================

def run_experiments():
    """
    Запускает все алгоритмы на нескольких картах и сохраняет все результаты.
    """

    RESULTS_DIR.mkdir(exist_ok=True)

    detailed_results = []

    for map_index in range(MAP_COUNT):
        map_seed = BASE_SEED + map_index
        grid_map, start, goal = create_test_map(map_seed)

        print(f"\nКарта {map_index + 1}/{MAP_COUNT}, seed = {map_seed}")

        for run_index in range(RUNS_PER_MAP):
            for algorithm_index, algorithm_name in enumerate(ALGORITHMS):
                algorithm_seed = (
                    BASE_SEED
                    + map_index * 10000
                    + run_index * 100
                    + algorithm_index
                )

                result = run_one_algorithm(
                    algorithm_name,
                    grid_map,
                    start,
                    goal,
                    algorithm_seed
                )

                result["map_index"] = map_index
                result["run_index"] = run_index
                result["map_seed"] = map_seed
                result["algorithm_seed"] = algorithm_seed

                detailed_results.append(result)

                print(
                    f"{algorithm_name:<9} | "
                    f"run {run_index + 1:<2} | "
                    f"success={result['success']} | "
                    f"time={result['time_ms']:.2f} ms | "
                    f"iter={result['iterations']} | "
                    f"nodes={result['nodes']} | "
                    f"path={result['path_length']}"
                )

    return detailed_results


# ============================================================
# Сохранение подробной таблицы
# ============================================================

def save_detailed_results(results):
    """
    Сохраняет все отдельные запуски в CSV.
    """

    file_path = RESULTS_DIR / "detailed_results.csv"

    fieldnames = [
        "map_index",
        "run_index",
        "map_seed",
        "algorithm_seed",
        "algorithm",
        "success",
        "time_ms",
        "iterations",
        "nodes",
        "path_length",
    ]

    with open(file_path, "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(results)

    print(f"\nПодробные результаты сохранены: {file_path}")


# ============================================================
# Подсчёт средних значений
# ============================================================

def mean(values):
    values = [value for value in values if value is not None]
    if not values:
        return 0
    return statistics.mean(values)


def std(values):
    values = [value for value in values if value is not None]
    if len(values) < 2:
        return 0
    return statistics.stdev(values)


def summarize_results(results):
    """
    Считает средние значения по каждому алгоритму.
    """

    summary = []

    for algorithm_name in ALGORITHMS:
        algorithm_results = [
            result for result in results
            if result["algorithm"] == algorithm_name
        ]

        successful_results = [
            result for result in algorithm_results
            if result["success"] == 1
        ]

        total_runs = len(algorithm_results)
        success_count = len(successful_results)

        success_rate = success_count / total_runs * 100 if total_runs else 0

        row = {
            "algorithm": algorithm_name,
            "runs": total_runs,
            "success_rate": success_rate,

            "time_ms_mean": mean([r["time_ms"] for r in algorithm_results]),
            "time_ms_std": std([r["time_ms"] for r in algorithm_results]),

            "iterations_mean": mean([r["iterations"] for r in algorithm_results]),
            "iterations_std": std([r["iterations"] for r in algorithm_results]),

            "nodes_mean": mean([r["nodes"] for r in algorithm_results]),
            "nodes_std": std([r["nodes"] for r in algorithm_results]),

            # Длину пути считаем только по успешным запускам.
            "path_length_mean": mean([r["path_length"] for r in successful_results]),
            "path_length_std": std([r["path_length"] for r in successful_results]),
        }

        summary.append(row)

    return summary


# ============================================================
# Сохранение итоговой таблицы
# ============================================================

def save_summary(summary):
    """
    Сохраняет итоговую таблицу в CSV.
    """

    file_path = RESULTS_DIR / "summary_results.csv"

    fieldnames = [
        "algorithm",
        "runs",
        "success_rate",
        "time_ms_mean",
        "time_ms_std",
        "iterations_mean",
        "iterations_std",
        "nodes_mean",
        "nodes_std",
        "path_length_mean",
        "path_length_std",
    ]

    with open(file_path, "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(summary)

    print(f"Итоговая таблица сохранена: {file_path}")


# ============================================================
# Печать таблицы в консоль
# ============================================================

def print_summary(summary):
    """
    Выводит итоговую таблицу в консоль.
    """

    print("\n" + "=" * 100)
    print("ИТОГОВОЕ СРАВНЕНИЕ АЛГОРИТМОВ")
    print("=" * 100)

    header = (
        f"{'Алгоритм':<10} | "
        f"{'Успешность':<10} | "
        f"{'Время, мс':<12} | "
        f"{'Итерации':<12} | "
        f"{'Узлы':<12} | "
        f"{'Длина пути':<12}"
    )

    print(header)
    print("-" * len(header))

    for row in summary:
        print(
            f"{row['algorithm']:<10} | "
            f"{row['success_rate']:>8.1f}% | "
            f"{row['time_ms_mean']:>10.2f} | "
            f"{row['iterations_mean']:>10.1f} | "
            f"{row['nodes_mean']:>10.1f} | "
            f"{row['path_length_mean']:>10.2f}"
        )

    print("=" * 100)


# ============================================================
# Построение графиков
# ============================================================

def plot_bar_chart(summary, metric_mean, metric_std, title, ylabel, filename):
    """
    Строит столбчатую диаграмму со средними значениями.
    """

    algorithms = [row["algorithm"] for row in summary]
    values = [row[metric_mean] for row in summary]
    errors = [row[metric_std] for row in summary] if metric_std else None

    plt.figure(figsize=(8, 5))
    plt.bar(algorithms, values, yerr=errors, capsize=5)

    plt.title(title)
    plt.xlabel("Алгоритм")
    plt.ylabel(ylabel)

    max_value = max(values) if values else 0
    offset = max_value * 0.03 if max_value > 0 else 1

    for i, value in enumerate(values):
        plt.text(i, value + offset, f"{value:.2f}", ha="center", va="bottom")

    plt.tight_layout()

    file_path = RESULTS_DIR / filename
    plt.savefig(file_path, dpi=200)
    plt.close()

    print(f"График сохранён: {file_path}")


def build_charts(summary):
    """
    Строит все графики для отчёта.
    """

    plot_bar_chart(
        summary,
        "time_ms_mean",
        "time_ms_std",
        "Сравнение времени выполнения",
        "Время, мс",
        "time_comparison.png"
    )

    plot_bar_chart(
        summary,
        "iterations_mean",
        "iterations_std",
        "Сравнение количества итераций",
        "Количество итераций",
        "iterations_comparison.png"
    )

    plot_bar_chart(
        summary,
        "nodes_mean",
        "nodes_std",
        "Сравнение количества вершин дерева",
        "Количество вершин",
        "nodes_comparison.png"
    )

    plot_bar_chart(
        summary,
        "path_length_mean",
        "path_length_std",
        "Сравнение длины найденного пути",
        "Длина пути, клетки",
        "path_length_comparison.png"
    )

    # Для успешности стандартное отклонение не нужно.
    algorithms = [row["algorithm"] for row in summary]
    values = [row["success_rate"] for row in summary]

    plt.figure(figsize=(8, 5))
    plt.bar(algorithms, values)
    plt.title("Сравнение успешности нахождения пути")
    plt.xlabel("Алгоритм")
    plt.ylabel("Успешность, %")
    plt.ylim(0, 110)

    for i, value in enumerate(values):
        plt.text(i, value + 2, f"{value:.1f}%", ha="center", va="bottom")

    plt.tight_layout()

    file_path = RESULTS_DIR / "success_rate_comparison.png"
    plt.savefig(file_path, dpi=200)
    plt.close()

    print(f"График сохранён: {file_path}")


# ============================================================
# Автоматический вывод
# ============================================================

def print_conclusion(summary):
    """
    Формирует простой вывод по результатам эксперимента.
    """

    fastest = min(summary, key=lambda row: row["time_ms_mean"])
    shortest = min(summary, key=lambda row: row["path_length_mean"])
    least_iterations = min(summary, key=lambda row: row["iterations_mean"])
    least_nodes = min(summary, key=lambda row: row["nodes_mean"])

    print("\nВЫВОД:")
    print(
        f"1. Самое маленькое среднее время выполнения показал алгоритм "
        f"{fastest['algorithm']}."
    )
    print(
        f"2. Наименьшее среднее количество итераций показал алгоритм "
        f"{least_iterations['algorithm']}."
    )
    print(
        f"3. Наименьшее среднее количество вершин дерева получил алгоритм "
        f"{least_nodes['algorithm']}."
    )
    print(
        f"4. Самый короткий средний путь был найден алгоритмом "
        f"{shortest['algorithm']}."
    )
    print(
        "5. Если важна скорость поиска, лучше использовать алгоритм с меньшим "
        "временем и количеством итераций. Если важна длина маршрута, следует "
        "ориентироваться на алгоритм с минимальной длиной пути."
    )


# ============================================================
# Главная функция
# ============================================================

def main():
    results = run_experiments()

    save_detailed_results(results)

    summary = summarize_results(results)

    save_summary(summary)
    print_summary(summary)

    build_charts(summary)

    print_conclusion(summary)

    print(f"\nВсе результаты сохранены в папку: {RESULTS_DIR}")


if __name__ == "__main__":
    main()