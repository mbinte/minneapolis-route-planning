"""Serve the Minneapolis route comparison on localhost."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from route_planning import (
    Scenario, evaluate_route, load_map, local_search, sample_congestion,
    sample_queries, street_edges,
)

HERE = Path(__file__).resolve().parent


def make_handler(graph):
    nodes = sorted(graph)
    node_ids = {node: index for index, node in enumerate(nodes)}
    streets = street_edges(graph)
    example = sample_queries(graph, 10, 5511)[9]
    map_data = {
        "nodes": nodes,
        "streets": [[node_ids[a], node_ids[b]] for a, b in sorted(streets)],
        "example": [node_ids[node] for node in example],
    }

    def compare(start_id, goal_id, penalty, seed):
        start, goal = nodes[start_id], nodes[goal_id]
        congestion = sample_congestion(streets, seed)
        traffic = Scenario("traffic", penalty, congestion)
        routes = []
        for scenario in (Scenario("distance"), traffic):
            path, _, _ = local_search(graph, start, goal, scenario, "UCS")
            distance, turns, seconds = evaluate_route(graph, traffic, path)
            routes.append(dict(path=[node_ids[node] for node in path],
                               meters=distance, turns=turns, seconds=seconds))
        slow_streets = sorted({tuple(sorted(edge)) for edge in congestion})
        return dict(routes=routes, congested=[[node_ids[a], node_ids[b]] for a, b in slow_streets])

    class Handler(BaseHTTPRequestHandler):
        def send_bytes(self, body, content_type, status=200):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, data, status=200):
            self.send_bytes(json.dumps(data).encode(), "application/json", status)

        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == "/":
                self.send_bytes((HERE / "demo.html").read_bytes(), "text/html; charset=utf-8")
            elif url.path == "/map":
                self.send_json(map_data)
            elif url.path == "/compare":
                try:
                    params = parse_qs(url.query)
                    start, goal, penalty, seed = (
                        int(params[key][0]) for key in ("start", "goal", "penalty", "seed")
                    )
                    if not (0 <= start < len(nodes) and 0 <= goal < len(nodes)
                            and start != goal and 0 <= penalty <= 60 and 0 <= seed <= 999999):
                        raise ValueError
                except (KeyError, ValueError):
                    self.send_json({"error": "Choose two different intersections and valid traffic settings."}, 400)
                    return
                try:
                    self.send_json(compare(start, goal, penalty, seed))
                except ValueError:
                    self.send_json({"error": "No legal route in this direction. Try swapping the intersections."}, 422)
            else:
                self.send_error(404)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=HERE.parent / "map.csv")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(load_map(args.map))) as server:
        print(f"Open http://127.0.0.1:{server.server_port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
