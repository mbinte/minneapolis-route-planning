"""Known-answer checks for the directed graph and turn-aware cost model."""
import tempfile
import unittest
from pathlib import Path

from route_planning import (
    ALGORITHMS, Scenario, build_landmarks, count_reversals, evaluate_route,
    landmark_estimate, left_turn, load_map, local_search, make_oracle,
)


class RoutingTests(unittest.TestCase):
    def check_route(self, graph, route, scenario, seconds):
        for algorithm in ALGORITHMS:
            with self.subTest(algorithm=algorithm):
                actual, cost, _ = local_search(graph, route[0], route[-1], scenario, algorithm)
                self.assertEqual(actual, route)
                self.assertAlmostEqual(cost, seconds)

    def test_csv_directions_and_unreachable_return(self):
        origin, middle, end = (0, 0), (100, 0), (200, 0)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "streets.csv"
            path.write_text("1,0,0,100,0\n2,100,0,200,0\n")
            graph = load_map(path)
        self.assertEqual(graph, {origin: {middle: 100}, middle: {end: 100}, end: {middle: 100}})
        self.check_route(graph, [origin, middle, end], Scenario("base"), 18)
        for algorithm in ALGORITHMS:
            with self.subTest(algorithm=algorithm), self.assertRaisesRegex(ValueError, "No route"):
                local_search(graph, end, origin, Scenario("base"), algorithm)

    def test_turn_direction_and_cost(self):
        west, center, north, south = (-100, 0), (0, 0), (0, 100), (0, -100)
        graph = {west: {center: 100}, center: {north: 100, south: 100}}
        self.assertTrue(left_turn(west, center, north))
        self.assertFalse(left_turn(west, center, south))
        self.assertFalse(left_turn(west, center, west))
        self.assertFalse(left_turn(None, center, north))
        scenario = Scenario("turns", 15)
        self.assertEqual(evaluate_route(graph, scenario, [west, center, north]), (200, 1, 33))
        self.assertEqual(evaluate_route(graph, scenario, [west, center, south]), (200, 0, 18))

    def test_congestion_makes_longer_route_faster(self):
        start, middle, goal, detour = (0, 0), (100, 0), (200, 0), (100, 75)
        graph = {start: {middle: 100, detour: 125}, middle: {goal: 100},
                 detour: {goal: 125}, goal: {}}
        self.check_route(graph, [start, middle, goal], Scenario("base"), 18)
        self.check_route(graph, [start, detour, goal],
                         Scenario("traffic", congestion={(start, middle): 2}), 22.5)

    def test_more_expensive_arrival_avoids_left_turn(self):
        start, west, junction, goal = (0, -100), (-100, 0), (0, 0), (0, 100)
        # Assigned lengths keep the cheaper arrival distinct from the best full route.
        graph = {start: {west: 142, junction: 300}, west: {junction: 100},
                 junction: {goal: 100}, goal: {}}
        self.check_route(graph, [start, west, junction, goal], Scenario("base"), 30.78)
        self.check_route(graph, [start, junction, goal], Scenario("turns", 15), 36)

    def test_reversal_gets_same_delay_as_left_turn(self):
        west, center = (-100, 0), (0, 0)
        graph = {west: {center: 100}, center: {west: 100}}
        path = [west, center, west]
        self.assertEqual(count_reversals(path), 1)
        self.assertEqual(evaluate_route(graph, Scenario("free"), path), (200, 0, 18))
        self.assertEqual(evaluate_route(graph, Scenario("turns", 30), path), (200, 0, 48))

    def test_landmarks_on_directed_graph_with_dead_end(self):
        start, junction, goal, dead_end = (0, 0), (100, 0), (100, 100), (0, 100)
        graph = {start: {junction: 100, dead_end: 100}, junction: {goal: 100},
                 goal: {}, dead_end: {}}
        tables = build_landmarks(graph)
        self.assertEqual(landmark_estimate(goal, 1.0, tables)(dead_end), float("inf"))
        path, cost, _ = local_search(graph, start, goal, Scenario("turns", 15),
                                     "A* ALT", tables)
        self.assertEqual(path, [start, junction, goal])
        self.assertAlmostEqual(cost, 33)

    def test_line_graph_oracle_charges_first_edge_and_maneuver(self):
        from networkx import NetworkXNoPath

        west, junction, north = (-100, 0), (0, 0), (0, 100)
        graph = {west: {junction: 100}, junction: {west: 100, north: 100}, north: {}}
        scenario = Scenario("oracle", 15, {(west, junction): 2.0}, distance_scale=0.5)
        oracle = make_oracle(graph, scenario)
        self.assertAlmostEqual(oracle.distance(west, north), 28.5)
        self.assertAlmostEqual(oracle.distance(west, junction), 9.0)
        self.assertAlmostEqual(oracle.line_graph[(west, junction)][(junction, west)]["cost"], 19.5)
        with self.assertRaises(NetworkXNoPath):
            oracle.distance(north, west)
        self.assertAlmostEqual(oracle.distance(west, north), 28.5)

    def test_weighted_a_star_can_trade_cost_for_expansions(self):
        start, detour, goal = (0, 0), (0, 100), (200, 0)
        graph = {start: {detour: 100, goal: 350}, detour: {goal: 224}, goal: {}}
        scenario = Scenario("weighted")
        optimum = make_oracle(graph, scenario).distance(start, goal)
        self.assertAlmostEqual(optimum, 29.16)
        path, cost, expanded = local_search(graph, start, goal, scenario, "A* geometric", weight=3)
        self.assertEqual(path, [start, goal])
        self.assertEqual(expanded, 1)
        self.assertAlmostEqual(cost, 31.5)
        self.assertLessEqual(cost, 3 * optimum)

    def test_scale_applies_to_travel_time_but_not_turn_delay(self):
        start, corner, goal = (0, 0), (100, 0), (100, 100)
        graph = {start: {corner: 100}, corner: {goal: 100}, goal: {}}
        for scale, seconds in ((0.5, 24), (1.0, 33), (2.0, 51)):
            scenario = Scenario("scale", 15, distance_scale=scale)
            self.check_route(graph, [start, corner, goal], scenario, seconds)
            self.assertEqual(evaluate_route(graph, scenario, [start, corner, goal]),
                             (200 * scale, 1, seconds))


if __name__ == "__main__":
    unittest.main()
