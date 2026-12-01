"""Independent Dijkstra oracle on a materialized directed line graph."""
import math
from collections import defaultdict


class LineGraphOracle:
    """Build one graph per cost scenario and attach endpoints for each query."""

    def __init__(self, graph, scenario, *, speed, left_threshold, reversal_threshold):
        import networkx as nx

        self.networkx = nx
        self.line_graph = nx.DiGraph()
        self.incoming = defaultdict(list)
        self.outgoing = defaultdict(list)
        travel = {}
        heading = {}
        for start, neighbors in graph.items():
            for end, length in neighbors.items():
                edge = (start, end)
                self.line_graph.add_node(edge)
                self.incoming[end].append(edge)
                self.outgoing[start].append(edge)
                travel[edge] = length * scenario.distance_scale * scenario.congestion.get(edge, 1) / speed
                heading[edge] = math.degrees(math.atan2(end[1] - start[1], end[0] - start[0]))

        self.travel = travel
        for previous in travel:
            for following in self.outgoing[previous[1]]:
                change = (heading[following] - heading[previous] + 180) % 360 - 180
                incurs_delay = change >= left_threshold or change <= -reversal_threshold
                cost = travel[following] + (scenario.penalty if incurs_delay else 0)
                self.line_graph.add_edge(previous, following, cost=cost)

    def distance(self, origin, destination):
        if origin == destination:
            return 0.0
        graph = self.line_graph
        graph.add_nodes_from(("S", "T"))
        try:
            for edge in self.outgoing.get(origin, ()):
                graph.add_edge("S", edge, cost=self.travel[edge])
            for edge in self.incoming.get(destination, ()):
                graph.add_edge(edge, "T", cost=0.0)
            return self.networkx.dijkstra_path_length(graph, "S", "T", weight="cost")
        finally:
            graph.remove_nodes_from(("S", "T"))
