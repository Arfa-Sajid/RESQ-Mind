"""Route planning and vehicle-to-incident travel-time estimation.

Responsibility
--------------
Own *space*: the graph representation, the shortest-travel-time search that turns
"vehicle here, incident there" into a route and an ETA, and the ETA matrix that
later allocation stages consume. It knows nothing about fleet fairness,
scheduling, or replanning policy.

Stage 2
-------
Implemented here:

* ``shortest_route`` — A* over baseline travel times (graph-native seconds);
* ``a_star`` — the same route, with the ETA scaled for a vehicle's speed;
* ``build_eta_matrix`` — one planning round's vehicle x incident travel times,
  with unreachable and unavailable pairs recorded explicitly.

Uses only the standard library (``heapq``, ``math``, ``dataclasses``).

Units and assumptions
---------------------
* Node coordinates are **map units** (abstract; never latitude/longitude).
* Edge weights are **baseline travel times in seconds at the network's
  reference speed**. That speed is a property of the network: a generated grid
  sets it to ``spacing / base_travel_time_s`` (1/60 units per second by default),
  and a directly built ``RoadNetwork`` may declare it explicitly.
* A vehicle's speed is in **map units per second**. Its ETA is
  ``baseline_time * network_reference_speed / vehicle_speed``: a vehicle twice as
  fast as the network reference takes half the time. For a network whose edges
  all use the same reference speed — including every generated grid — this is
  exactly ``path_distance / vehicle_speed``.
* Route *choice* is independent of a uniform speed factor, so the search runs
  once in baseline units.
* Distance (map units) and travel time (seconds) are deliberately distinct;
  ``RoutePlan`` carries both and never conflates them.
* Straight-line snapping is used: a point is assigned to its nearest node, so an
  ETA is between snapped nodes, not exact addresses.

Why A*?
-------
Response time is a hard operational constraint and is queried once per candidate
vehicle/incident pair, every time the scenario changes. A* is optimal like
Dijkstra but expands far fewer nodes when guided by a straight-line heuristic,
which keeps the allocation search tractable.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from itertools import count
from types import MappingProxyType
from typing import Iterable, Iterator, Literal, Mapping, Protocol, Sequence

from app.data_generator import (
    DEFAULT_SPEED_UNITS_PER_S,
    RoadNetworkRecord,
    SimPoint,
)

# Re-exported for callers that import the constant from this module.
__all__ = [
    "DEFAULT_SPEED_UNITS_PER_S",
    "Edge",
    "EtaEntry",
    "EtaMatrix",
    "EtaStatus",
    "RoadNetwork",
    "RoutePlan",
    "STATUS_AVAILABLE",
    "STATUS_NO_ROUTE",
    "STATUS_VEHICLE_UNAVAILABLE",
    "a_star",
    "build_eta_matrix",
    "euclidean_distance",
    "remaining_time_lower_bound",
    "route_between_points",
    "scale_travel_time",
    "shortest_route",
]


@dataclass(frozen=True)
class Edge:
    """A directed connection to ``target`` costing ``travel_time_s`` seconds."""

    target: str
    travel_time_s: float


@dataclass(frozen=True)
class RoutePlan:
    """A route through the network, with time and distance kept separate.

    ``travel_time_s`` is vehicle-specific (see ``a_star``); ``distance_units`` is
    geometric and speed-independent. ``path`` is the sequence of node ids.
    """

    path: tuple[str, ...]
    travel_time_s: float
    distance_units: float = 0.0

    @property
    def hop_count(self) -> int:
        return max(len(self.path) - 1, 0)


def euclidean_distance(a: SimPoint, b: SimPoint) -> float:
    """Straight-line distance between two map points, in map units."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _is_finite_positive(value: object) -> bool:
    """Whether ``value`` is a finite real number strictly greater than zero."""
    try:
        return math.isfinite(value) and value > 0  # type: ignore[arg-type]
    except (TypeError, OverflowError):
        return False


def _validated_nodes(nodes: Mapping[str, SimPoint]) -> dict[str, SimPoint]:
    """Copy ``nodes`` after rejecting malformed or non-finite positions."""
    validated: dict[str, SimPoint] = {}
    for node, point in nodes.items():
        try:
            x, y = point
            finite = math.isfinite(x) and math.isfinite(y)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"node {node!r} must have a finite (x, y) position") from exc
        if not finite:
            raise ValueError(f"node {node!r} must have a finite (x, y) position")
        validated[node] = (float(x), float(y))
    return validated


class RoadNetwork:
    """Immutable directed, weighted graph of the simulated road network.

    The graph is directed on purpose: one-way streets, closures, and incident
    blockages are realistic constraints, and a directed container models them
    without remodelling later.

    ``reference_speed_units_per_s`` is the speed at which every edge weight is
    expressed. It defaults to ``DEFAULT_SPEED_UNITS_PER_S``; generated grids pass
    ``spacing / base_travel_time_s`` so that speed scaling stays physically
    consistent on non-default grids.
    """

    def __init__(
        self,
        nodes: Mapping[str, SimPoint],
        edges: Iterable[tuple[str, str, float]],
        reference_speed_units_per_s: float = DEFAULT_SPEED_UNITS_PER_S,
    ) -> None:
        self._nodes: dict[str, SimPoint] = _validated_nodes(nodes)
        if not _is_finite_positive(reference_speed_units_per_s):
            raise ValueError("reference_speed_units_per_s must be a finite positive number")
        self._reference_speed_units_per_s = float(reference_speed_units_per_s)
        adjacency: dict[str, dict[str, float]] = {node: {} for node in self._nodes}

        for source, target, travel_time_s in edges:
            if source not in self._nodes:
                raise ValueError(f"edge references unknown source node {source!r}")
            if target not in self._nodes:
                raise ValueError(f"edge references unknown target node {target!r}")
            if not _is_finite_positive(travel_time_s):
                raise ValueError(
                    f"edge {source!r}->{target!r} must have a finite positive travel time"
                )
            if target in adjacency[source]:
                raise ValueError(f"duplicate edge {source!r}->{target!r}")
            adjacency[source][target] = float(travel_time_s)

        self._adjacency: dict[str, dict[str, float]] = {
            node: dict(targets) for node, targets in adjacency.items()
        }
        self._fastest_speed_units_per_s = self._compute_fastest_speed()

    @classmethod
    def from_records(cls, record: RoadNetworkRecord) -> "RoadNetwork":
        """Build a network from a serialisable record."""
        return cls(
            nodes=record["nodes"],
            edges=record["edges"],
            reference_speed_units_per_s=record.get(
                "reference_speed_units_per_s", DEFAULT_SPEED_UNITS_PER_S
            ),
        )

    def _compute_fastest_speed(self) -> float | None:
        """Maximum ``distance / time`` over the edges, in map units per second.

        Used to build an admissible A* heuristic without assuming a particular
        speed convention in the input graph. Zero-length edges carry no speed
        information and are skipped.
        """
        fastest: float | None = None
        for source, targets in self._adjacency.items():
            for target, travel_time_s in targets.items():
                length = euclidean_distance(self._nodes[source], self._nodes[target])
                if length <= 0.0:
                    continue
                speed = length / travel_time_s
                if fastest is None or speed > fastest:
                    fastest = speed
        return fastest

    # -- introspection ---------------------------------------------------
    @property
    def node_ids(self) -> tuple[str, ...]:
        return tuple(self._nodes)

    @property
    def edge_count(self) -> int:
        return sum(len(targets) for targets in self._adjacency.values())

    @property
    def fastest_speed_units_per_s(self) -> float | None:
        """Fastest movement implied by any edge, or ``None`` if all are zero-length."""
        return self._fastest_speed_units_per_s

    @property
    def reference_speed_units_per_s(self) -> float:
        """Speed at which all edge weights are expressed, in map units per second."""
        return self._reference_speed_units_per_s

    def __len__(self) -> int:
        return len(self._nodes)

    def has_node(self, node: str) -> bool:
        return node in self._nodes

    def has_edge(self, source: str, target: str) -> bool:
        """Whether the directed edge exists; an unknown source has no edges."""
        return source in self._adjacency and target in self._adjacency[source]

    def position(self, node: str) -> SimPoint:
        return self._nodes[node]

    def neighbours(self, node: str) -> tuple[Edge, ...]:
        return tuple(
            Edge(target=target, travel_time_s=cost)
            for target, cost in self._adjacency[node].items()
        )

    def travel_time(self, source: str, target: str) -> float:
        """Travel time of a single edge; ``math.inf`` when the edge is absent.

        Raises ``KeyError`` when ``source`` is not a node of this network.
        """
        if source not in self._adjacency:
            raise KeyError(f"unknown node {source!r}")
        return self._adjacency[source].get(target, math.inf)

    def path_distance(self, path: Sequence[str]) -> float:
        """Geometric length of a node path in map units.

        Purely geometric: it does not require the edges to exist, so it can also
        describe a path that a caller is considering. Node ids are validated.
        """
        total = 0.0
        for node in path:
            if node not in self._nodes:
                raise ValueError(f"path references unknown node {node!r}")
        for source, target in zip(path, path[1:]):
            total += euclidean_distance(self._nodes[source], self._nodes[target])
        return total

    def nearest_node(self, point: SimPoint) -> str:
        """Snap an arbitrary map point to its closest node.

        Linear scan is O(n); the demonstration network has tens of nodes, so a
        spatial index would be premature complexity. Distance ties go to the
        first node in insertion order, which keeps snapping deterministic.
        """
        if not self._nodes:
            raise ValueError("cannot snap a point on an empty network")
        return min(self._nodes, key=lambda node: euclidean_distance(self._nodes[node], point))

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        return f"RoadNetwork(nodes={len(self._nodes)}, edges={self.edge_count})"


def remaining_time_lower_bound(network: RoadNetwork, node: str, goal: str) -> float:
    """Admissible, consistent lower bound on the baseline time from ``node`` to ``goal``.

    ``h(n) = euclidean_distance(n, goal) / v_max`` where ``v_max`` is the fastest
    speed implied by any edge of *this* network. Because every edge is no faster
    than ``v_max``, every real path takes at least ``path_length / v_max`` seconds,
    and the path is at least as long as the straight line. Hence ``h`` never
    overestimates, and ``|h(a) - h(b)| <= cost(a, b)`` holds for every edge, so
    A* may close nodes and still be optimal.

    Deriving ``v_max`` from the graph (instead of a fixed global speed) keeps the
    bound valid for hand-built or externally supplied graphs whose edge times do
    not follow the default map convention.
    """
    if not network.has_node(node):
        raise ValueError(f"unknown node {node!r}")
    if not network.has_node(goal):
        raise ValueError(f"unknown node {goal!r}")
    if node == goal:
        return 0.0
    speed = network.fastest_speed_units_per_s or DEFAULT_SPEED_UNITS_PER_S
    return euclidean_distance(network.position(node), network.position(goal)) / speed


def shortest_route(network: RoadNetwork, start: str, goal: str) -> RoutePlan:
    """A* over baseline travel times; returns the optimal route in graph seconds.

    Equal-cost alternatives are tie-broken by insertion order (a monotonic
    counter in the heap), never by comparing node ids. A fixed scenario
    therefore always produces the same route, including with heterogeneous id
    types.

    Raises ``ValueError`` for unknown nodes and ``LookupError`` when no directed
    path exists.
    """
    if not network.has_node(start):
        raise ValueError(f"unknown start node {start!r}")
    if not network.has_node(goal):
        raise ValueError(f"unknown goal node {goal!r}")
    if start == goal:
        return RoutePlan(path=(start,), travel_time_s=0.0, distance_units=0.0)

    g_score: dict[str, float] = {start: 0.0}
    came_from: dict[str, str] = {}
    closed: set[str] = set()
    # (f_score, insertion_counter, node): the counter breaks f-score ties in
    # discovery order, so node ids are never compared and heterogeneous id
    # types cannot raise TypeError. A fixed scenario therefore stays
    # deterministic.
    order = count()
    queue: list[tuple[float, int, str]] = [
        (remaining_time_lower_bound(network, start, goal), next(order), start)
    ]

    while queue:
        _, _, current = heapq.heappop(queue)
        if current in closed:
            continue
        if current == goal:
            path = _reconstruct_path(came_from, start, goal)
            return RoutePlan(
                path=path,
                travel_time_s=g_score[goal],
                distance_units=network.path_distance(path),
            )
        closed.add(current)

        for edge in network.neighbours(current):
            if edge.target in closed:
                continue
            tentative = g_score[current] + edge.travel_time_s
            if tentative < g_score.get(edge.target, math.inf):
                g_score[edge.target] = tentative
                came_from[edge.target] = current
                heapq.heappush(
                    queue,
                    (
                        tentative
                        + remaining_time_lower_bound(network, edge.target, goal),
                        next(order),
                        edge.target,
                    ),
                )

    raise LookupError(f"no route from {start!r} to {goal!r}")


def _reconstruct_path(came_from: Mapping[str, str], start: str, goal: str) -> tuple[str, ...]:
    path = [goal]
    while path[-1] != start:
        path.append(came_from[path[-1]])
    path.reverse()
    return tuple(path)


def _validate_speed(identifier: str, speed_units_per_s: float) -> None:
    if not _is_finite_positive(speed_units_per_s):
        raise ValueError(
            f"{identifier!r} must have a positive, finite speed, got {speed_units_per_s!r}"
        )


def scale_travel_time(
    baseline_time_s: float,
    speed_units_per_s: float,
    reference_speed_units_per_s: float = DEFAULT_SPEED_UNITS_PER_S,
) -> float:
    """Convert a baseline (network-reference-speed) travel time to a vehicle's ETA.

    The conversion is ``baseline * reference / vehicle_speed``. When the network
    reference speed equals the vehicle speed the baseline is returned unchanged;
    when a grid declares a non-default reference speed, the result is the true
    time at the vehicle's declared speed instead of an accidental ratio against
    the global default.
    """
    _validate_speed("vehicle", speed_units_per_s)
    _validate_speed("network reference", reference_speed_units_per_s)
    if not math.isfinite(baseline_time_s) or baseline_time_s < 0.0:
        raise ValueError(
            f"baseline travel time must be finite and non-negative, got {baseline_time_s!r}"
        )
    eta = baseline_time_s * reference_speed_units_per_s / speed_units_per_s
    if not math.isfinite(eta):
        raise ValueError(
            "scaled travel time is not finite; check the vehicle speed magnitude"
        )
    return eta


def a_star(
    network: RoadNetwork,
    start: str,
    goal: str,
    speed_units_per_s: float = DEFAULT_SPEED_UNITS_PER_S,
) -> RoutePlan:
    """Find the minimum-travel-time route for a vehicle at ``speed_units_per_s``.

    The route is searched in baseline units and then scaled for the vehicle's
    speed relative to the *network's* reference speed. A uniform speed factor
    multiplies every edge cost by the same positive constant, which cannot change
    which path is cheapest — so the search is done once and only the reported ETA
    changes. On a generated grid this makes the ETA exactly
    ``distance_units / speed_units_per_s``.

    Raises ``ValueError`` for unknown nodes or a non-positive/non-finite speed,
    and ``LookupError`` when no directed path exists.
    """
    _validate_speed("speed_units_per_s", speed_units_per_s)
    baseline = shortest_route(network, start, goal)
    return RoutePlan(
        path=baseline.path,
        travel_time_s=scale_travel_time(
            baseline.travel_time_s,
            speed_units_per_s,
            network.reference_speed_units_per_s,
        ),
        distance_units=baseline.distance_units,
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


# ---------------------------------------------------------------------------
# ETA matrix
# ---------------------------------------------------------------------------

#: The only permitted outcomes for a vehicle/incident pair.
EtaStatus = Literal["available", "no_route", "vehicle_unavailable"]

STATUS_AVAILABLE: EtaStatus = "available"
STATUS_NO_ROUTE: EtaStatus = "no_route"
STATUS_VEHICLE_UNAVAILABLE: EtaStatus = "vehicle_unavailable"


class VehicleLike(Protocol):
    """Structural view of a vehicle; keeps ``routing`` independent of ``simulation``."""

    vehicle_id: str
    location: SimPoint
    speed_units_per_s: float

    @property
    def is_available(self) -> bool: ...


class IncidentLike(Protocol):
    """Structural view of an incident: it only needs an id and a location."""

    incident_id: str
    location: SimPoint


@dataclass(frozen=True)
class EtaEntry:
    """One vehicle/incident pair.

    ``travel_time_s`` is ``None`` whenever the pair cannot be served, and
    ``status`` says why. A missing ETA is never replaced by a placeholder value.
    """

    vehicle_id: str
    incident_id: str
    status: EtaStatus
    travel_time_s: float | None
    distance_units: float | None
    route: tuple[str, ...] | None
    reason: str

    def __post_init__(self) -> None:
        if self.status == STATUS_AVAILABLE:
            if self.travel_time_s is None or self.distance_units is None:
                raise ValueError("an available ETA needs a travel time and a distance")
            if self.route is None:
                raise ValueError("an available ETA needs the route used to compute it")
        elif self.status in (STATUS_NO_ROUTE, STATUS_VEHICLE_UNAVAILABLE):
            if self.travel_time_s is not None or self.distance_units is not None:
                raise ValueError(f"a {self.status!r} ETA must not carry time or distance")
            if self.route is not None:
                raise ValueError(f"a {self.status!r} ETA must not carry a route")
        else:
            raise ValueError(f"unknown ETA status {self.status!r}")


class EtaMatrix:
    """Travel times for one planning round, keyed by vehicle and incident id.

    Rebuilt from scratch for every planning round; nothing is cached across
    network changes, so a closed road or moved vehicle can never be served a
    stale ETA.
    """

    def __init__(
        self,
        vehicle_ids: Sequence[str],
        incident_ids: Sequence[str],
        entries: Mapping[tuple[str, str], EtaEntry],
        route_searches: int,
    ) -> None:
        self._vehicle_ids = tuple(vehicle_ids)
        self._incident_ids = tuple(incident_ids)
        self._entries = MappingProxyType(dict(entries))
        self._route_searches = route_searches

    @property
    def vehicle_ids(self) -> tuple[str, ...]:
        return self._vehicle_ids

    @property
    def incident_ids(self) -> tuple[str, ...]:
        return self._incident_ids

    @property
    def route_searches(self) -> int:
        """Number of A* searches actually executed (cache misses) this round."""
        return self._route_searches

    def __len__(self) -> int:
        return len(self._entries)

    def __iter__(self) -> Iterator[EtaEntry]:
        return iter(self._entries.values())

    def entry(self, vehicle_id: str, incident_id: str) -> EtaEntry:
        """The entry for one pair; raises ``KeyError`` if the pair is unknown."""
        try:
            return self._entries[(vehicle_id, incident_id)]
        except KeyError:
            raise KeyError(
                f"no ETA entry for vehicle {vehicle_id!r} and incident {incident_id!r}"
            ) from None

    def travel_time(self, vehicle_id: str, incident_id: str) -> float | None:
        """ETA in seconds, or ``None`` if the pair cannot be served."""
        return self.entry(vehicle_id, incident_id).travel_time_s

    def pairs_with_status(self, status: EtaStatus) -> tuple[tuple[str, str], ...]:
        """All ``(vehicle_id, incident_id)`` pairs carrying ``status``, in order."""
        return tuple(
            key for key, entry in self._entries.items() if entry.status == status
        )

    def to_dict(self) -> dict[str, object]:
        """Plain, JSON-friendly view for logs, tests and future UIs."""
        return {
            "vehicles": list(self._vehicle_ids),
            "incidents": list(self._incident_ids),
            "route_searches": self._route_searches,
            "entries": [
                {
                    "vehicle_id": entry.vehicle_id,
                    "incident_id": entry.incident_id,
                    "status": entry.status,
                    "travel_time_s": entry.travel_time_s,
                    "distance_units": entry.distance_units,
                    "route": list(entry.route) if entry.route is not None else None,
                    "reason": entry.reason,
                }
                for entry in self._entries.values()
            ],
        }


def _unique_ids(ids: Sequence[str], label: str) -> None:
    seen: set[str] = set()
    for identifier in ids:
        if identifier in seen:
            raise ValueError(f"duplicate {label} id {identifier!r}")
        seen.add(identifier)


def build_eta_matrix(
    network: RoadNetwork,
    vehicles: Iterable[VehicleLike],
    incidents: Iterable[IncidentLike],
) -> EtaMatrix:
    """Compute travel time from every vehicle to every incident for one round.

    Route searches are memoised by snapped ``(start_node, goal_node)`` within the
    call, so vehicles that snap to the same node share one A* search. The result
    is deterministic for a fixed scenario and ordering.

    Pairs are classified instead of guessed:

    ``available``            a directed route exists; ETA and distance are set;
    ``no_route``             no directed path between the snapped nodes;
    ``vehicle_unavailable``  the vehicle's status is not ``available``.

    Unavailable vehicles are skipped entirely (no search), which also documents
    that their ETA is unknown rather than zero.
    """
    vehicle_list = list(vehicles)
    incident_list = list(incidents)
    _unique_ids([vehicle.vehicle_id for vehicle in vehicle_list], "vehicle")
    _unique_ids([incident.incident_id for incident in incident_list], "incident")

    incident_nodes = {
        incident.incident_id: network.nearest_node(incident.location)
        for incident in incident_list
    }
    route_cache: dict[tuple[str, str], RoutePlan | None] = {}
    route_searches = 0
    entries: dict[tuple[str, str], EtaEntry] = {}

    for vehicle in vehicle_list:
        _validate_speed(f"vehicle {vehicle.vehicle_id!r}", vehicle.speed_units_per_s)
        if not vehicle.is_available:
            for incident in incident_list:
                entries[(vehicle.vehicle_id, incident.incident_id)] = EtaEntry(
                    vehicle_id=vehicle.vehicle_id,
                    incident_id=incident.incident_id,
                    status=STATUS_VEHICLE_UNAVAILABLE,
                    travel_time_s=None,
                    distance_units=None,
                    route=None,
                    reason="vehicle status is not 'available'",
                )
            continue

        start_node = network.nearest_node(vehicle.location)
        for incident in incident_list:
            goal_node = incident_nodes[incident.incident_id]
            cache_key = (start_node, goal_node)
            if cache_key not in route_cache:
                try:
                    route_cache[cache_key] = shortest_route(network, start_node, goal_node)
                except LookupError:
                    route_cache[cache_key] = None
                route_searches += 1

            route = route_cache[cache_key]
            if route is None:
                entries[(vehicle.vehicle_id, incident.incident_id)] = EtaEntry(
                    vehicle_id=vehicle.vehicle_id,
                    incident_id=incident.incident_id,
                    status=STATUS_NO_ROUTE,
                    travel_time_s=None,
                    distance_units=None,
                    route=None,
                    reason=f"no directed route from {start_node!r} to {goal_node!r}",
                )
                continue

            entries[(vehicle.vehicle_id, incident.incident_id)] = EtaEntry(
                vehicle_id=vehicle.vehicle_id,
                incident_id=incident.incident_id,
                status=STATUS_AVAILABLE,
                travel_time_s=scale_travel_time(
                    route.travel_time_s,
                    vehicle.speed_units_per_s,
                    network.reference_speed_units_per_s,
                ),
                distance_units=route.distance_units,
                route=route.path,
                reason=f"baseline route {start_node!r}->{goal_node!r}",
            )

    return EtaMatrix(
        vehicle_ids=[vehicle.vehicle_id for vehicle in vehicle_list],
        incident_ids=[incident.incident_id for incident in incident_list],
        entries=entries,
        route_searches=route_searches,
    )
