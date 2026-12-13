"""Route planning over the abstract road network.

Responsibility
--------------
Own *space*: the graph representation and the shortest-travel-time search that
turns "vehicle here, incident there" into a route and an ETA. It knows nothing
about fleet fairness, scheduling or replanning policy.

Stage 1 status
--------------
``RoadNetwork`` and ``euclidean_distance`` are implemented and tested because
every later component needs them. ``a_star`` is declared with its intended
contract and raises ``NotImplementedError`` (stage 2).

Why A*?
-------
Response time is a hard operational constraint, and it is queried thousands of
times per simulation episode (once per candidate vehicle/incident pair, every
time the scenario changes). A* is optimal like Dijkstra but expands far fewer
nodes when guided by a straight-line distance heuristic, so it keeps the
allocation search tractable. On a grid graph with uniform speed, the admissible
heuristic is ``euclidean_distance(a, b) / max_speed``; because the grid is
uniform, A* degenerates to near-greedy behaviour while remaining optimal.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Mapping

from app.data_generator import RoadNetworkRecord, SimPoint

#: Assumed top speed in map units per second, used by the A* heuristic.
#: 1 map unit ~ 1 km and 60 km/h ~ 0.0167 km/s, i.e. one grid edge per minute.
DEFAULT_SPEED_UNITS_PER_S = 1.0 / 60.0


@dataclass(frozen=True)
class Edge:
    """A directed connection to ``target`` costing ``travel_time_s`` seconds."""

    target: str
    travel_time_s: float


@dataclass(frozen=True)
class RoutePlan:
    """The result of a routing query, with the rationale needed for explanation."""

    path: tuple[str, ...]
    travel_time_s: float

    @property
    def hop_count(self) -> int:
        return max(len(self.path) - 1, 0)


def euclidean_distance(a: SimPoint, b: SimPoint) -> float:
    """Straight-line distance between two map points, in map units."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


class RoadNetwork:
    """Immutable directed, weighted graph of the simulated road network.

    The graph is directed on purpose: one-way streets, closures, and incident
    blockages are realistic constraints, and a directed container models them
    without remodelling later.
    """

    def __init__(
        self,
        nodes: Mapping[str, SimPoint],
        edges: Iterable[tuple[str, str, float]],
    ) -> None:
        self._nodes: dict[str, SimPoint] = dict(nodes)
        adjacency: dict[str, dict[str, float]] = {node: {} for node in self._nodes}

        for source, target, travel_time_s in edges:
            if source not in self._nodes:
                raise ValueError(f"edge references unknown source node {source!r}")
            if target not in self._nodes:
                raise ValueError(f"edge references unknown target node {target!r}")
            if travel_time_s <= 0:
                raise ValueError(
                    f"edge {source!r}->{target!r} has non-positive travel time"
                )
            adjacency[source][target] = float(travel_time_s)

        self._adjacency = {node: dict(targets) for node, targets in adjacency.items()}

    @classmethod
    def from_records(cls, record: RoadNetworkRecord) -> "RoadNetwork":
        """Build a network from a serialisable record."""
        return cls(nodes=record["nodes"], edges=record["edges"])

    # -- introspection ---------------------------------------------------
    @property
    def node_ids(self) -> tuple[str, ...]:
        return tuple(self._nodes)

    @property
    def edge_count(self) -> int:
        return sum(len(targets) for targets in self._adjacency.values())

    def __len__(self) -> int:
        return len(self._nodes)

    def has_node(self, node: str) -> bool:
        return node in self._nodes

    def position(self, node: str) -> SimPoint:
        return self._nodes[node]

    def neighbours(self, node: str) -> tuple[Edge, ...]:
        return tuple(
            Edge(target=target, travel_time_s=cost)
            for target, cost in self._adjacency[node].items()
        )

    def travel_time(self, source: str, target: str) -> float:
        """Travel time of a single edge; ``math.inf`` when the edge is absent."""
        return self._adjacency[source].get(target, math.inf)

    def nearest_node(self, point: SimPoint) -> str:
        """Snap an arbitrary map point to its closest node.

        Linear scan is O(n); the demonstration network has tens of nodes, so a
        spatial index would be premature complexity.
        """
        if not self._nodes:
            raise ValueError("cannot snap a point on an empty network")
        return min(self._nodes, key=lambda node: euclidean_distance(self._nodes[node], point))

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        return f"RoadNetwork(nodes={len(self._nodes)}, edges={self.edge_count})"


def a_star(
    network: RoadNetwork,
    start: str,
    goal: str,
    speed_units_per_s: float = DEFAULT_SPEED_UNITS_PER_S,
) -> RoutePlan:
    """Find the minimum-travel-time route between two nodes.

    Intended contract (stage 2)
    ---------------------------
    * open set prioritised by ``g(n) + h(n)``;
    * ``h(n) = euclidean_distance(n, goal) / speed_units_per_s`` — admissible and
      consistent on this grid, so the returned route is optimal;
    * returns ``RoutePlan(path, travel_time_s)``;
    * raises ``LookupError`` when no route exists, ``ValueError`` for unknown
      nodes.

    Deliberately unimplemented in stage 1 so that the scaffold cannot be
    mistaken for a working dispatcher.
    """
    raise NotImplementedError(
        "A* routing is scheduled for stage 2; see docs/project_architecture.md"
    )


def route_between_points(
    network: RoadNetwork,
    start: SimPoint,
    goal: SimPoint,
    speed_units_per_s: float = DEFAULT_SPEED_UNITS_PER_S,
) -> RoutePlan:
    """Convenience wrapper: snap two map points to nodes, then route between them."""
    return a_star(
        network,
        network.nearest_node(start),
        network.nearest_node(goal),
        speed_units_per_s=speed_units_per_s,
    )
