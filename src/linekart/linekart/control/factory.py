"""Factory geometry and routing shared by the ROS controller and web dashboard."""

import heapq
import math


# Graph nodes (x, y) on the dual-lane factory floor
GRAPH_NODES: dict[str, tuple[float, float]] = {
    # Outer clockwise loop
    'o_nw': (-5.4, 0.0),
    'o_t_m4': (-4.0, 0.0),
    'o_t_m2': (-2.0, 0.0),
    'o_t_0': (0.0, 0.0),
    'o_t_2': (2.0, 0.0),
    'o_t_4': (4.0, 0.0),
    'o_ne': (6.6, 0.0),
    'o_e': (6.6, -2.2),
    'o_se': (6.6, -4.4),
    'o_b_4': (4.0, -4.4),
    'o_b_2': (2.0, -4.4),
    'o_b_0': (0.0, -4.4),
    'o_b_m2': (-2.0, -4.4),
    'o_b_m4': (-4.0, -4.4),
    'o_sw': (-5.4, -4.4),
    'o_w': (-5.4, -2.2),
    # Inner counter-clockwise loop
    'i_nw': (-4.8, -0.6),
    'i_t_m4': (-4.0, -0.6),
    'i_t_m2': (-2.0, -0.6),
    'i_chg1': (-1.0, -0.6),
    'i_t_m025': (-0.25, -0.6),
    'i_t_0': (0.0, -0.6),
    'i_t_p025': (0.25, -0.6),
    'i_chg2': (1.0, -0.6),
    'i_t_2': (2.0, -0.6),
    'i_t_4': (4.0, -0.6),
    'i_ne': (6.0, -0.6),
    'i_e': (6.0, -2.2),
    'i_se': (6.0, -3.8),
    'i_b_4': (4.0, -3.8),
    'i_b_2': (2.0, -3.8),
    'i_chg4': (1.0, -3.8),
    'i_b_p025': (0.25, -3.8),
    'i_b_0': (0.0, -3.8),
    'i_b_m025': (-0.25, -3.8),
    'i_chg3': (-1.0, -3.8),
    'i_b_m2': (-2.0, -3.8),
    'i_b_m4': (-4.0, -3.8),
    'i_sw': (-4.8, -3.8),
    'i_w': (-4.8, -2.2),
    # Dual one-way center cross-aisles + 4 off-lane charging bays
    'c_mid_s': (-0.25, -2.2),
    'c_mid_n': (0.25, -2.2),
    'chg_bay_1': (-1.0, -1.25),
    'chg_bay_2': (1.0, -1.25),
    'chg_bay_3': (-1.0, -3.15),
    'chg_bay_4': (1.0, -3.15),
}

# Directed adjacency list: outer = clockwise, inner = counter-clockwise, crossovers = bidirectional
def _build_edges() -> dict[str, list[tuple[str, float]]]:
    adj: dict[str, list[tuple[str, float]]] = {k: [] for k in GRAPH_NODES}

    def add_edge(u: str, v: str, bidir: bool = False) -> None:
        x1, y1 = GRAPH_NODES[u]
        x2, y2 = GRAPH_NODES[v]
        dist = math.hypot(x2 - x1, y2 - y1)
        adj[u].append((v, dist))
        if bidir:
            adj[v].append((u, dist))

    outer_cw = [
        'o_nw', 'o_t_m4', 'o_t_m2', 'o_t_0', 'o_t_2', 'o_t_4', 'o_ne',
        'o_e', 'o_se', 'o_b_4', 'o_b_2', 'o_b_0', 'o_b_m2', 'o_b_m4',
        'o_sw', 'o_w', 'o_nw',
    ]
    for a, b in zip(outer_cw, outer_cw[1:]):
        add_edge(a, b, bidir=False)

    inner_ccw = [
        'i_nw', 'i_w', 'i_sw', 'i_b_m4', 'i_b_m2', 'i_chg3', 'i_b_m025', 'i_b_0', 'i_b_p025',
        'i_chg4', 'i_b_2', 'i_b_4', 'i_se', 'i_e', 'i_ne', 'i_t_4', 'i_t_2', 'i_chg2',
        'i_t_p025', 'i_t_0', 'i_t_m025', 'i_chg1', 'i_t_m2', 'i_t_m4', 'i_nw',
    ]
    for a, b in zip(inner_ccw, inner_ccw[1:]):
        add_edge(a, b, bidir=False)

    # Dual one-way center lanes: x=-0.25 southbound, x=+0.25 northbound
    for a, b in [
        ('i_t_m025', 'c_mid_s'), ('c_mid_s', 'i_b_m025'),
        ('i_b_p025', 'c_mid_n'), ('c_mid_n', 'i_t_p025'),
    ]:
        add_edge(a, b, bidir=False)

    # 12 lane-switch crossovers + 4 off-lane charging bays
    for u, v in [
        ('o_t_m4', 'i_t_m4'), ('o_t_m2', 'i_t_m2'), ('o_t_0', 'i_t_0'),
        ('o_t_2', 'i_t_2'), ('o_t_4', 'i_t_4'),
        ('o_b_m4', 'i_b_m4'), ('o_b_m2', 'i_b_m2'), ('o_b_0', 'i_b_0'),
        ('o_b_2', 'i_b_2'), ('o_b_4', 'i_b_4'),
        ('o_w', 'i_w'), ('o_e', 'i_e'),
        ('i_chg1', 'chg_bay_1'), ('i_chg2', 'chg_bay_2'),
        ('i_chg3', 'chg_bay_3'), ('i_chg4', 'chg_bay_4'),
    ]:
        add_edge(u, v, bidir=True)

    return adj


GRAPH_EDGES = _build_edges()

FACTORY_STATIONS: dict[str, str] = {
    'raw_material': 'o_t_m4',
    'assembly': 'o_t_0',
    'quality_check': 'o_t_4',
    'packaging': 'o_e',
    'finished_goods': 'o_b_2',
    'charging_1': 'chg_bay_1',
    'charging_2': 'chg_bay_2',
    'charging_3': 'chg_bay_3',
    'charging_4': 'chg_bay_4',
    'charging': 'c_mid_n',
    'maintenance': 'i_b_m2',
    'loading_dock': 'o_w',
}


def dijkstra_shortest_path(start_node: str, goal_node: str) -> list[str]:
    """Compute shortest node sequence from start_node to goal_node on the directed lane graph."""
    if start_node == goal_node:
        return [start_node]
    pq: list[tuple[float, str]] = [(0.0, start_node)]
    dist: dict[str, float] = {start_node: 0.0}
    parent: dict[str, str] = {}

    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, float('inf')):
            continue
        if u == goal_node:
            break
        for v, w in GRAPH_EDGES[u]:
            nd = d + w
            if nd < dist.get(v, float('inf')):
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))

    if goal_node not in parent:
        return []
    path = [goal_node]
    cur = goal_node
    while cur != start_node:
        cur = parent[cur]
        path.append(cur)
    path.reverse()
    return path


def path_length_meters(route: list[str]) -> float:
    """Total Euclidean distance in meters along a sequence of graph nodes."""
    total = 0.0
    for a, b in zip(route, route[1:]):
        x1, y1 = GRAPH_NODES[a]
        x2, y2 = GRAPH_NODES[b]
        total += math.hypot(x2 - x1, y2 - y1)
    return total


if __name__ == '__main__':
    # Vite can build the same route previews without importing ROS or OpenCV.
    import json

    print(json.dumps({
        'nodes': GRAPH_NODES,
        'stations': FACTORY_STATIONS,
        'nextHop': {
            start: {end: dijkstra_shortest_path(start, end)[1] for end in GRAPH_NODES if start != end}
            for start in GRAPH_NODES
        },
    }))
