"""Turn-aware routing on the course Minneapolis map."""
import argparse
import csv
import heapq
import itertools
import math
import random
import statistics
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from time import perf_counter

from reference_search import LineGraphOracle

# Illustrative calibration because the CSV gives no physical coordinate units.
SPEED = 40 / 3.6
METERS_PER_UNIT = 1.0
LEFT_THRESHOLD = 15
UTURN_THRESHOLD = 165
ALGORITHMS = ("UCS", "A* geometric")
WEIGHTS = (1.5, 2.0, 3.0)


def load_map(path):
    graph = defaultdict(dict)
    with path.open(newline="") as stream:
        for line, row in enumerate(csv.reader(stream), 1):
            direction, x1, y1, x2, y2 = map(int, row)
            if direction not in (1, 2):
                raise ValueError(f"Unsupported direction at line {line}: {direction}")
            a, b = (x1, y1), (x2, y2)
            graph[b]
            if a == b:
                continue
            graph[a][b] = math.dist(a, b) * METERS_PER_UNIT
            if direction == 2:
                graph[b][a] = graph[a][b]
    return dict(graph)


def turn_angle(previous, current, following):
    if previous is None:
        return 0.0
    ax, ay = current[0] - previous[0], current[1] - previous[1]
    bx, by = following[0] - current[0], following[1] - current[1]
    return math.degrees(math.atan2(ax * by - ay * bx, ax * bx + ay * by))


def left_turn(previous, current, following):
    return LEFT_THRESHOLD <= turn_angle(previous, current, following) < UTURN_THRESHOLD


def count_reversals(route):
    return sum(abs(turn_angle(a, b, c)) >= UTURN_THRESHOLD
               for a, b, c in zip(route, route[1:], route[2:]))


@dataclass(frozen=True)
class Scenario:
    name: str
    penalty: float = 0
    congestion: dict = field(default_factory=dict)
    distance_scale: float = 1.0


def step_cost(graph, scenario, state, following):
    previous, current = state
    angle = turn_angle(previous, current, following) if scenario.penalty else 0
    delayed = LEFT_THRESHOLD <= angle < UTURN_THRESHOLD or abs(angle) >= UTURN_THRESHOLD
    return (graph[current][following] * scenario.distance_scale / SPEED
            * scenario.congestion.get((current, following), 1)
            + scenario.penalty * delayed)


def lower_bound(state, goal, algorithm, distance_scale=1.0):
    if algorithm == "A* geometric":
        return math.dist(state[1], goal) * METERS_PER_UNIT * distance_scale / SPEED
    return 0


def local_search(graph, start, goal, scenario, algorithm, landmark_tables=None, *, weight=1.0):
    if landmark_tables is not None:
        estimate = landmark_estimate(goal, scenario.distance_scale, landmark_tables)
    else:
        def estimate(node):
            return lower_bound((None, node), goal, algorithm, scenario.distance_scale)

    initial = (None, start)
    order = itertools.count()
    queue = [(weight * estimate(start), next(order), 0, initial)]
    costs = {initial: 0}
    paths = {initial: (start, None)}
    expanded = 0
    while queue:
        _, _, cost, state = heapq.heappop(queue)
        if cost != costs[state]:
            continue
        current = state[1]
        if current == goal:
            route = []
            path = paths[state]
            while path is not None:
                node, path = path
                route.append(node)
            return route[::-1], cost, expanded
        expanded += 1
        for following in graph[current]:
            child = (current, following)
            candidate = cost + step_cost(graph, scenario, state, following)
            if candidate < costs.get(child, math.inf):
                costs[child] = candidate
                paths[child] = (following, paths[state])
                priority = candidate + weight * estimate(following)
                heapq.heappush(queue, (priority, next(order), candidate, child))
    raise ValueError(f"No route from {start} to {goal}")


def aima_search(graph, start, goal, scenario, algorithm):
    from aima.search import Problem, astar_search, uniform_cost_search

    class RouteProblem(Problem):
        def __init__(self):
            super().__init__((None, start))
            self.expanded = 0

        def actions(self, state):
            self.expanded += 1
            return graph[state[1]]

        def result(self, state, action):
            return state[1], action

        def goal_test(self, state):
            return state[1] == goal

        def path_cost(self, cost, state, action, next_state):
            return cost + step_cost(graph, scenario, state, action)

        def h(self, node):
            return lower_bound(node.state, goal, algorithm, scenario.distance_scale)

    problem = RouteProblem()
    node = uniform_cost_search(problem) if algorithm == "UCS" else astar_search(problem)
    if node is None:
        raise ValueError(f"No route from {start} to {goal}")
    return [element.state[1] for element in node.path()], node.path_cost, problem.expanded


def sample_queries(graph, count, seed, excluded=()):
    rng = random.Random(seed)
    nodes = sorted(graph)
    pairs = set(excluded)
    queries = []
    # Sample distinct ordered pairs uniformly and reject unreachable destinations.
    for _ in range(max(1000, count * 100)):
        start, goal = rng.sample(nodes, 2)
        if (start, goal) in pairs:
            continue
        seen, pending = {start}, [start]
        while pending and goal not in seen:
            for neighbor in graph[pending.pop()]:
                if neighbor not in seen:
                    seen.add(neighbor)
                    pending.append(neighbor)
        if goal in seen:
            queries.append((start, goal))
            pairs.add((start, goal))
            if len(queries) == count:
                return queries
    raise ValueError(f"Could not sample {count} distinct reachable queries")


def evaluate_route(graph, scenario, route):
    distance = sum(graph[a][b] for a, b in zip(route, route[1:])) * scenario.distance_scale
    turns = sum(left_turn(a, b, c) for a, b, c in zip(route, route[1:], route[2:]))
    cost = sum(step_cost(graph, scenario, state, following)
               for state, following in zip(zip([None] + route, route), route[1:]))
    return distance, turns, cost


def grid_check(search):
    grid = {(x * 100, y * 100): {} for x in range(3) for y in range(3)}
    for x, y in grid:
        for neighbor in ((x + 100, y), (x, y + 100)):
            if neighbor in grid:
                grid[x, y][neighbor] = 100
    # East then north gives a left turn. North then east gives a right turn.
    for algorithm in ALGORITHMS:
        route, cost, expanded = search(grid, (0, 0), (200, 200),
                                       Scenario("grid", 15), algorithm)
        assert math.isclose(cost, 400 / SPEED)
        assert (route[0], route[-1]) == ((0, 0), (200, 200))
        assert evaluate_route(grid, Scenario("grid", 15), route)[1] == 0
        print(f"Grid {algorithm}: {cost:.1f} s, {expanded} expanded")


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def street_edges(graph):
    streets = defaultdict(list)
    for start in graph:
        for end in graph[start]:
            streets[tuple(sorted((start, end)))].append((start, end))
    return streets


def sample_congestion(streets, seed):
    selected = random.Random(seed).sample(sorted(streets), round(0.20 * len(streets)))
    return {edge: 2.0 for street in selected for edge in streets[street]}


def make_oracle(graph, scenario):
    return LineGraphOracle(graph, scenario, speed=SPEED, left_threshold=LEFT_THRESHOLD,
                           reversal_threshold=UTURN_THRESHOLD)


def run(graph, queries, search, seed, output):
    congestion = sample_congestion(street_edges(graph), seed + 1)
    scenarios = [Scenario("A", 0), Scenario("B", 15), Scenario("C", 30),
                 Scenario("D", 15, congestion)]
    oracles = {scenario.name: make_oracle(graph, scenario) for scenario in scenarios}
    rows, routes, checks = [], {}, []
    for query, (start, goal) in enumerate(queries, 1):
        for scenario in scenarios:
            baseline = oracles[scenario.name].distance(start, goal)
            checks.append(dict(query=query, start=start, goal=goal,
                               scenario=scenario.name, networkx_cost_s=baseline))
            for algorithm in ALGORITHMS:
                before = perf_counter()
                route, cost, expanded = search(graph, start, goal, scenario, algorithm)
                runtime = (perf_counter() - before) * 1000
                distance, turns, checked_cost = evaluate_route(graph, scenario, route)
                if not (route[0] == start and route[-1] == goal
                        and math.isclose(cost, checked_cost, abs_tol=1e-8)
                        and math.isclose(cost, baseline, abs_tol=1e-8)):
                    raise AssertionError((query, scenario.name, algorithm, cost, baseline))
                if algorithm == "UCS":
                    routes[query, scenario.name] = route
                rows.append(dict(query=query, start=start, goal=goal,
                                 scenario=scenario.name, algorithm=algorithm, time_s=cost,
                                 distance_m=distance, left_turns=turns,
                                 reversals=count_reversals(route),
                                 expanded=expanded, runtime_ms=runtime, route=route))
    write_csv(output / "runs.csv", rows)
    write_csv(output / "oracle_checks.csv", checks)
    summary = []
    for scenario in scenarios:
        for algorithm in ALGORITHMS:
            group = [r for r in rows if (r["scenario"], r["algorithm"]) == (scenario.name, algorithm)]
            row = dict(scenario=scenario.name, algorithm=algorithm, queries=len(group))
            for metric in ("time_s", "distance_m", "left_turns", "expanded", "runtime_ms"):
                values = [r[metric] for r in group]
                row[f"{metric}_mean"] = statistics.mean(values)
                row[f"{metric}_sd"] = statistics.stdev(values) if len(values) > 1 else 0
            summary.append(row)
    write_csv(output / "summary.csv", summary)
    paired = []
    for query in range(1, len(queries) + 1):
        base = routes[query, "A"]
        for scenario in scenarios[1:]:
            route = routes[query, scenario.name]
            distance, turns, cost = evaluate_route(graph, scenario, route)
            base_distance, base_turns, base_cost = evaluate_route(graph, scenario, base)
            paired.append(dict(query=query, scenario=scenario.name, route_changed=base != route,
                               time_saved_s=base_cost - cost, extra_distance_m=distance - base_distance,
                               left_turns_avoided=base_turns - turns))
    write_csv(output / "paired_routes.csv", paired)
    # Reuse the same queries across the penalty sweep to isolate the penalty effect.
    sensitivity = []
    for penalty in range(0, 61, 5):
        for query, (start, goal) in enumerate(queries, 1):
            scenario = Scenario("sweep", penalty)
            route, cost, _ = search(graph, start, goal, scenario, "A* geometric")
            _, turns, _ = evaluate_route(graph, scenario, route)
            _, _, baseline_cost = evaluate_route(graph, scenario, routes[query, "A"])
            sensitivity.append(dict(penalty_s=penalty, query=query, time_s=cost,
                                    left_turns=turns, reversals=count_reversals(route),
                                    time_saved_s=baseline_cost - cost))
    write_csv(output / "sensitivity.csv", sensitivity)
    for scenario in scenarios[1:]:
        group = [r for r in paired if r["scenario"] == scenario.name]
        improved = sum(r["time_saved_s"] > 1e-8 for r in group)
        print(f"{scenario.name}: {improved}/{len(group)} routes strictly faster than the "
              "distance baseline under the same scenario")
    return summary, paired, routes, sensitivity


def run_congestion_patterns(graph, queries, search, seed, patterns, routes, output):
    streets = street_edges(graph)
    observations, summaries, selected_streets = [], [], []
    for traffic_seed in range(seed + 1, seed + 1 + patterns):
        congestion = sample_congestion(streets, traffic_seed)
        for start, end in sorted({tuple(sorted(edge)) for edge in congestion}):
            selected_streets.append(dict(traffic_seed=traffic_seed, start=start, end=end))
        for scenario in (Scenario("congestion_only", 0, congestion),
                         Scenario("congestion_and_turns", 15, congestion)):
            group = []
            for query, (start, goal) in enumerate(queries, 1):
                route, cost, expanded = search(graph, start, goal, scenario, "A* geometric")
                _, ucs_cost, ucs_expanded = search(graph, start, goal, scenario, "UCS")
                distance, turns, recomputed = evaluate_route(graph, scenario, route)
                if not (route[0] == start and route[-1] == goal
                        and math.isclose(cost, ucs_cost, abs_tol=1e-8)
                        and math.isclose(cost, recomputed, abs_tol=1e-8)):
                    raise AssertionError((traffic_seed, scenario.name, query, cost, ucs_cost))
                _, _, distance_baseline = evaluate_route(graph, scenario, routes[query, "A"])
                # Match turn preferences when measuring the value of knowing congestion.
                uncongested = routes[query, "B" if scenario.penalty else "A"]
                _, _, congestion_blind = evaluate_route(graph, scenario, uncongested)
                if cost > min(distance_baseline, congestion_blind) + 1e-8:
                    raise AssertionError((traffic_seed, scenario.name, query, "baseline beats optimum"))
                group.append(dict(
                    traffic_seed=traffic_seed, scenario=scenario.name, query=query,
                    start=start, goal=goal, time_s=cost, distance_m=distance, left_turns=turns,
                    saved_vs_distance_s=max(0, distance_baseline - cost),
                    saved_vs_congestion_blind_s=max(0, congestion_blind - cost),
                    astar_expanded=expanded, ucs_expanded=ucs_expanded,
                    reversals=count_reversals(route), route=route,
                ))
            observations.extend(group)
            summary = dict(traffic_seed=traffic_seed, scenario=scenario.name, queries=len(group))
            for baseline in ("distance", "congestion_blind"):
                values = [row[f"saved_vs_{baseline}_s"] for row in group]
                summary[f"improved_vs_{baseline}"] = sum(value > 1e-8 for value in values)
                summary[f"mean_saved_vs_{baseline}_s"] = statistics.mean(values)
            summaries.append(summary)
    write_csv(output / "congestion_patterns_runs.csv", observations)
    write_csv(output / "congestion_patterns_summary.csv", summaries)
    write_csv(output / "congestion_patterns_streets.csv", selected_streets)


def run_robustness(graph, queries, search, seed, patterns, routes, output):
    streets = street_edges(graph)
    groups = []
    # Keep the street sample fixed within each seed and vary only its multiplier.
    for traffic_seed in range(seed + 1, seed + 1 + patterns):
        selected = sample_congestion(streets, traffic_seed)
        for multiplier in (1.25, 1.5, 2.0):
            scenario = Scenario("congestion_severity", 15, dict.fromkeys(selected, multiplier))
            groups.append((scenario, traffic_seed, multiplier))
    for scale in (0.5, 1.0, 2.0):
        groups.append((Scenario("map_scale", 15, distance_scale=scale), None, 1.0))

    observations, summaries = [], []
    for scenario, traffic_seed, multiplier in groups:
        settings = dict(experiment=scenario.name, traffic_seed=traffic_seed,
                        congestion_multiplier=multiplier, meters_per_unit=METERS_PER_UNIT * scenario.distance_scale)
        group = []
        for query, (start, goal) in enumerate(queries, 1):
            path, cost, _ = search(graph, start, goal, scenario, "A* geometric")
            _, expected, _ = search(graph, start, goal, scenario, "UCS")
            distance, turns, checked = evaluate_route(graph, scenario, path)
            _, _, shortest_cost = evaluate_route(graph, scenario, routes[query, "A"])
            # Scenario B is the turn-aware route before congestion is applied.
            baseline = routes[query, "B" if scenario.congestion else "A"]
            _, _, baseline_cost = evaluate_route(graph, scenario, baseline)
            if not (path[0] == start and path[-1] == goal
                    and math.isclose(cost, expected, abs_tol=1e-8)
                    and math.isclose(cost, checked, abs_tol=1e-8)
                    and cost <= min(shortest_cost, baseline_cost) + 1e-8):
                raise AssertionError((settings, query, cost, expected))
            group.append(dict(**settings, query=query, estimated_time_s=cost, distance_m=distance,
                              left_turns=turns, reversals=count_reversals(path),
                              saved_vs_shortest_s=max(0, shortest_cost - cost),
                              saved_vs_baseline_s=max(0, baseline_cost - cost), route=path))
        observations.extend(group)
        savings = [row["saved_vs_baseline_s"] for row in group]
        summaries.append(dict(**settings, queries=len(group),
                              improved=sum(value > 1e-8 for value in savings),
                              mean_saved_s=statistics.mean(savings),
                              mean_saved_vs_shortest_s=statistics.mean(row["saved_vs_shortest_s"] for row in group),
                              mean_left_turns=statistics.mean(row["left_turns"] for row in group)))

    write_csv(output / "robustness_runs.csv", observations)
    write_csv(output / "robustness_summary.csv", summaries)
    return summaries


def base_distances(graph, start):
    """One-to-all directed distances in nominal meters."""
    distances = {start: 0.0}
    queue = [(0.0, start)]
    while queue:
        distance, node = heapq.heappop(queue)
        if distance != distances[node]:
            continue
        for following, length in graph[node].items():
            candidate = distance + length
            if candidate < distances.get(following, math.inf):
                distances[following] = candidate
                heapq.heappush(queue, (candidate, following))
    return distances


def build_landmarks(graph, count=4):
    reverse = {node: {} for node in graph}
    for start, neighbors in graph.items():
        for end, length in neighbors.items():
            reverse[end][start] = length
    nodes = sorted(graph)
    landmarks = [nodes[0]]
    available = set(nodes[1:])
    while available and len(landmarks) < count:
        node = max(available, key=lambda point: (
            min(math.dist(point, landmark) for landmark in landmarks), point))
        available.remove(node)
        landmarks.append(node)
    return [(base_distances(graph, node), base_distances(reverse, node))
            for node in landmarks]


def landmark_estimate(goal, scale, tables):
    from_goal_terms = [(forward, forward[goal]) for forward, _ in tables if goal in forward]
    to_goal_terms = [(reverse, reverse[goal]) for _, reverse in tables if goal in reverse]
    cache = {}

    def estimate(node):
        if node not in cache:
            bound = math.dist(node, goal) * METERS_PER_UNIT
            for forward, distance in from_goal_terms:
                bound = max(bound, distance - forward.get(node, math.inf))
            for reverse, distance in to_goal_terms:
                # If the goal reaches the landmark but node does not, node cannot reach goal.
                bound = max(bound, reverse.get(node, math.inf) - distance)
            cache[node] = bound * scale / SPEED
        return cache[node]

    return estimate


def run_landmark_benchmark(graph, queries, seed, output):
    before = perf_counter()
    tables = build_landmarks(graph)
    preprocessing_ms = (perf_counter() - before) * 1000
    congestion = sample_congestion(street_edges(graph), seed + 1)
    scenario = Scenario("D", 15, congestion)
    algorithms = ("UCS", "A* geometric", "A* ALT")
    oracle = make_oracle(graph, scenario)
    rows, checks, weighted = [], [], []
    for query, (start, goal) in enumerate(queries, 1):
        distance_route, _, _ = local_search(graph, start, goal, Scenario("A"), "A* geometric")
        distance, _, baseline_cost = evaluate_route(graph, scenario, distance_route)
        optimum = oracle.distance(start, goal)
        checks.append(dict(query=query, start=start, goal=goal, scenario="D",
                           networkx_cost_s=optimum))
        expansions = {}
        for algorithm in algorithms:
            before = perf_counter()
            path, cost, expanded = local_search(graph, start, goal, scenario, algorithm,
                                                tables if algorithm == "A* ALT" else None)
            runtime = (perf_counter() - before) * 1000
            expansions[algorithm] = expanded
            if algorithm == "UCS":
                ucs_cost = cost
            _, _, recomputed = evaluate_route(graph, scenario, path)
            if not (path[0] == start and path[-1] == goal
                    and math.isclose(cost, optimum, abs_tol=1e-8)
                    and math.isclose(cost, recomputed, abs_tol=1e-8)
                    and optimum <= baseline_cost + 1e-8):
                raise AssertionError((query, algorithm, cost, optimum, baseline_cost))
            rows.append(dict(query=query, start=start, goal=goal, algorithm=algorithm,
                             shortest_distance_m=distance, expanded=expanded, runtime_ms=runtime,
                             time_s=cost, time_saved_s=max(0, baseline_cost - cost),
                             reversals=count_reversals(path), route=path))
        for weight in WEIGHTS:
            before = perf_counter()
            path, cost, expanded = local_search(graph, start, goal, scenario, "A* geometric",
                                                weight=weight)
            runtime = (perf_counter() - before) * 1000
            _, _, recomputed = evaluate_route(graph, scenario, path)
            if not (path[0] == start and path[-1] == goal
                    and math.isclose(cost, recomputed, abs_tol=1e-8)
                    and ucs_cost - 1e-8 <= cost <= weight * ucs_cost + 1e-8):
                raise AssertionError((query, weight, cost, optimum))
            weighted.append(dict(query=query, start=start, goal=goal, weight=weight,
                                 optimum_s=ucs_cost, time_s=cost, cost_ratio=cost / ucs_cost,
                                 expanded=expanded, ucs_expanded=expansions["UCS"],
                                 geometric_expanded=expansions["A* geometric"],
                                 runtime_ms=runtime, route=path))
    write_csv(output / "landmark_oracle_checks.csv", checks)
    write_csv(output / "weighted_runs.csv", weighted)
    write_csv(output / "landmark_runs.csv", rows)
    write_csv(output / "landmark_preprocessing.csv", [dict(landmarks=len(tables),
              preprocessing_ms=preprocessing_ms,
              distance_entries=sum(len(a) + len(b) for a, b in tables))])
    return rows, weighted


def style_chart(axis):
    axis.set_axisbelow(True)
    axis.grid(color="#d0d0d0", linewidth=0.7, linestyle=":")
    axis.tick_params(labelsize=14, width=1.5, length=4)
    for label in axis.get_xticklabels() + axis.get_yticklabels():
        label.set_fontweight("bold")
    for spine in axis.spines.values():
        spine.set_linewidth(1.6)
    for label in (axis.xaxis.label, axis.yaxis.label, axis.title):
        label.set_fontsize(16)
        label.set_fontweight("bold")


def plot(graph, output, summary, paired, routes, sensitivity, landmark_rows=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    with plt.rc_context({"font.family": "serif"}):
        fig, axes = plt.subplots(1, 3, figsize=(13, 4.5), layout="constrained")
        ax = axes[0]
        edges = {tuple(sorted((a, b))) for a in graph for b in graph[a]}
        ax.add_collection(LineCollection(sorted(edges), colors="#bac4cb", linewidths=0.65))
        best = max((r for r in paired if r["scenario"] == "D"), key=lambda r: r["time_saved_s"])
        query = best["query"]
        for scenario, label, color, style, width in [
            ("A", "Shortest distance", "#a33523", "-", 4.5),
            ("D", "Traffic-aware", "#185882", (0, (3, 2)), 2.7),
        ]:
            points = routes[query, scenario]
            ax.plot(*zip(*points), label=label, color=color, linestyle=style, linewidth=width)
        xs, ys = zip(*(routes[query, "A"] + routes[query, "D"]))
        pad = max(max(xs) - min(xs), max(ys) - min(ys)) * 0.12 or 1
        ax.set_xlim(min(xs) - pad, max(xs) + pad)
        ax.set_ylim(min(ys) - pad, max(ys) + pad)
        ax.scatter(*zip(points[0], points[-1]), color="#172833", edgecolor="white",
                   linewidth=0.8, s=48, zorder=3)
        for label, point in (("S", points[0]), ("D", points[-1])):
            ax.annotate(label, point, xytext=(6, 6), textcoords="offset points",
                        fontsize=12, fontweight="bold")
        ax.set_aspect("equal", adjustable="box")
        ax.axis("off")
        ax.set_title("(a) Route comparison", fontsize=16, fontweight="bold")
        ax.legend(loc="upper left", fontsize=12, framealpha=1)

        if landmark_rows:
            plot_landmark_scatter(axes[1], landmark_rows)
        else:
            for algorithm, color, line, marker, width, fill in [
                ("UCS", "#184d84", "-", "o", 3.3, "#184d84"),
                ("A* geometric", "#176745", "-", "^", 2.8, "#176745"),
            ]:
                points = [(r["scenario"], r["expanded_mean"])
                          for r in summary if r["algorithm"] == algorithm]
                axes[1].plot(*zip(*points), color=color, linestyle=line, linewidth=width,
                             marker=marker, markersize=8, markerfacecolor=fill,
                             markeredgewidth=1.7, label=algorithm)
            axes[1].set(xlabel="Scenario", ylabel="Mean expanded states", title="(b) Search effort")
            axes[1].legend(loc="center right", fontsize=12, framealpha=1, handlelength=3)

        penalties = sorted({r["penalty_s"] for r in sensitivity})
        means = [statistics.mean(r["left_turns"] for r in sensitivity
                                 if r["penalty_s"] == penalty) for penalty in penalties]
        axes[2].plot(penalties, means, marker="o", markersize=6, linewidth=2.8, color="#184d84")
        axes[2].set(xlabel="Left-turn penalty (s)", ylabel="Mean left turns",
                    title="(c) Turn-penalty sensitivity")
        for axis in axes[1:]:
            style_chart(axis)
        fig.savefig(output / "experiment.png", dpi=300)
        plt.close(fig)


def plot_robustness(output, summaries):
    import matplotlib.pyplot as plt

    with plt.rc_context({"font.family": "serif"}):
        has_traffic = any(row["experiment"] == "congestion_severity" for row in summaries)
        fig, axes = plt.subplots(1, 2 if has_traffic else 1, figsize=(10, 3.2),
                                 layout="constrained", squeeze=False)
        panels = axes[0]
        if has_traffic:
            by_multiplier = defaultdict(list)
            for row in summaries:
                if row["experiment"] == "congestion_severity":
                    by_multiplier[row["congestion_multiplier"]].append(row["mean_saved_s"])
            multipliers = sorted(by_multiplier)
            means = [statistics.mean(by_multiplier[m]) for m in multipliers]
            low = [mean - min(by_multiplier[m]) for m, mean in zip(multipliers, means)]
            high = [max(by_multiplier[m]) - mean for m, mean in zip(multipliers, means)]
            ax = panels[0]
            ax.errorbar(multipliers, means, yerr=[low, high], color="#184d84", marker="o",
                        linewidth=2.8, markersize=7, capsize=5,
                        label="Mean and pattern range")
            ax.set(xlabel="Congestion multiplier", ylabel="Time saved (s)",
                   title="(a) Congestion severity", xticks=multipliers)
            ax.legend(loc="upper left", fontsize=12, framealpha=1)

        ax = panels[-1]
        scale_rows = [row for row in summaries if row["experiment"] == "map_scale"]
        scales = [row["meters_per_unit"] for row in scale_rows]
        ax.plot(scales, [row["mean_saved_s"] for row in scale_rows],
                color="#a33523", marker="s", linewidth=2.8, markersize=7)
        ax.set(xlabel="Assumed meters per unit", ylabel="Mean time saved (s)",
               title="(b) Map scale" if has_traffic else "Map scale", xticks=scales)
        for panel in panels:
            panel.margins(y=0.10)
            panel.set_ylim(bottom=0)
            style_chart(panel)
        fig.savefig(output / "robustness.png", dpi=300)
        plt.close(fig)


def plot_landmark_scatter(axis, rows):
    for algorithm, color, marker in [
        ("UCS", "#184d84", "o"), ("A* geometric", "#176745", "^"), ("A* ALT", "#b53323", "s")
    ]:
        group = [row for row in rows if row["algorithm"] == algorithm]
        axis.scatter([row["shortest_distance_m"] / 1000 for row in group],
                     [row["expanded"] for row in group], c=color, marker=marker,
                     s=20, alpha=0.62, label=algorithm)
    axis.set(xlabel="Shortest-route length (km)", ylabel="Expanded states",
             title="(b) Per-trip search effort")
    axis.legend(loc="upper left", fontsize=11, framealpha=1, markerscale=1.15)


def plot_weighted(output, rows):
    import matplotlib.pyplot as plt

    with plt.rc_context({"font.family": "serif"}):
        fig, axis = plt.subplots(figsize=(7.6, 3.7), layout="constrained")
        for weight, color, marker in zip(WEIGHTS, ("#184d84", "#176745", "#b53323"),
                                         ("o", "^", "s")):
            group = [row for row in rows if row["weight"] == weight]
            excess = [100 * (row["cost_ratio"] - 1) for row in group]
            saved = [row["ucs_expanded"] - row["expanded"] for row in group]
            axis.scatter(excess, saved, alpha=0.36, s=19, marker=marker, color=color,
                         label=f"Weight {weight:g}")
            axis.scatter(statistics.mean(excess), statistics.mean(saved), marker=marker,
                         color=color, edgecolor="black", linewidth=1, s=115, zorder=5)
        axis.axhline(0, color="#666666", linewidth=0.8)
        axis.set(xlabel="Route cost above UCS optimum (%)", ylabel="States saved vs. UCS")
        axis.legend(loc="upper right", fontsize=12, framealpha=1)
        style_chart(axis)
        fig.savefig(output / "weighted.png", dpi=300)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    folder = Path(__file__).resolve().parent
    parser.add_argument("--map", type=Path, default=folder.parent / "map.csv")
    parser.add_argument("--output", type=Path, default=folder / "results")
    parser.add_argument("--queries", type=int, default=30)
    parser.add_argument("--seed", type=int, default=5511)
    parser.add_argument("--engine", choices=("local", "aima"), default="local")
    parser.add_argument("--traffic-patterns", type=int, default=20,
                        help="Number of seeded congestion patterns (0 skips the extension)")
    parser.add_argument("--robustness", action="store_true",
                        help="Run congestion severity and map scale sensitivity experiments")
    parser.add_argument("--landmark-queries", type=int, default=0,
                        help="Run the landmark and weighted A* benchmark on this many separate trips")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()
    if args.queries < 1:
        parser.error("--queries must be positive")
    if args.traffic_patterns < 0:
        parser.error("--traffic-patterns must be nonnegative")
    if args.landmark_queries < 0:
        parser.error("--landmark-queries must be nonnegative")
    if args.landmark_queries and args.engine != "local":
        parser.error("--landmark-queries requires the local engine")
    search = local_search if args.engine == "local" else aima_search
    if args.engine == "aima":
        try:
            import aima.search
        except ImportError as error:
            parser.error(f"AIMA import failed: {error}. See README.md for the homework setup.")
    try:
        import networkx
    except ImportError:
        parser.error("NetworkX is required for experiments. Install it with pip install networkx.")
    grid_check(search)
    graph = load_map(args.map)
    print(f"Map: {len(graph)} intersections, {sum(map(len, graph.values()))} directed edges")
    queries = sample_queries(graph, args.queries, args.seed)
    args.output.mkdir(parents=True, exist_ok=True)
    results = run(graph, queries, search, args.seed, args.output)
    if args.traffic_patterns:
        run_congestion_patterns(graph, queries, search, args.seed,
                                args.traffic_patterns, results[2], args.output)
    if args.robustness:
        robustness = run_robustness(graph, queries, search, args.seed, args.traffic_patterns,
                                    results[2], args.output)
    landmark_rows = None
    if args.landmark_queries:
        landmark_queries = sample_queries(graph, args.landmark_queries, args.seed + 2, excluded=queries)
        landmark_rows, weighted_rows = run_landmark_benchmark(graph, landmark_queries, args.seed, args.output)
    if not args.no_plot:
        plot(graph, args.output, *results, landmark_rows=landmark_rows)
        if args.robustness:
            plot_robustness(args.output, robustness)
        if args.landmark_queries:
            plot_weighted(args.output, weighted_rows)


if __name__ == "__main__":
    main()
