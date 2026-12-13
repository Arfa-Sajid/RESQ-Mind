"""Synthetic scenario generation.

Responsibility
--------------
Own the *inputs* of the simulation and nothing else: incidents, emergency
vehicles and an abstract road network. No routing, no optimisation, no
scheduling logic lives here.

Why plain records instead of domain objects?
-------------------------------------------
This module returns JSON-serialisable dictionaries with explicit ``TypedDict``
schemas. Keeping the generator free of imports from the rest of the package
avoids an import cycle (``simulation`` -> ``data_generator``) and lets the same
records be dumped to / loaded from JSON fixtures in later stages. The domain
dataclasses in ``app.simulation`` are materialised from these records by
``SimulationEngine.from_config``.

All coordinates are in abstract "map units" on a small local grid. They are
NOT latitude/longitude and carry no geographic meaning.

EDUCATIONAL SIMULATION ONLY — data is synthetic and randomly generated.
"""

from __future__ import annotations

import random
from typing import TypedDict

#: A point on the abstract 2-D map, ``(x, y)`` in map units.
SimPoint = tuple[float, float]

SEVERITY_MIN = 1
SEVERITY_MAX = 5

#: Vehicle archetypes and the capabilities they bring to an incident.
VEHICLE_KINDS: dict[str, tuple[str, ...]] = {
    "ambulance": ("medical", "transport"),
    "fire_engine": ("fire_suppression", "rescue"),
    "rescue_unit": ("rescue", "extrication"),
}

DEFAULT_MAP_SIZE = 10.0


class IncidentRecord(TypedDict):
    """A single synthetic emergency call."""

    incident_id: str
    location: SimPoint
    severity: int  # 1 (minor) .. 5 (critical)
    required_units: int
    time_reported_s: float


class VehicleRecord(TypedDict):
    """A single synthetic emergency vehicle."""

    vehicle_id: str
    kind: str
    capabilities: tuple[str, ...]
    location: SimPoint
    status: str  # "available" | "busy" | "offline"


class RoadNetworkRecord(TypedDict):
    """A directed weighted graph used as the abstract road network."""

    nodes: dict[str, SimPoint]
    #: ``(from_node, to_node, travel_time_seconds)`` triples.
    edges: list[tuple[str, str, float]]


class ScenarioRecord(TypedDict):
    """A complete, self-contained synthetic scenario."""

    incidents: list[IncidentRecord]
    vehicles: list[VehicleRecord]
    network: RoadNetworkRecord


def _random_point(rng: random.Random, map_size: float) -> SimPoint:
    return (round(rng.uniform(0.0, map_size), 3), round(rng.uniform(0.0, map_size), 3))


def generate_incidents(
    count: int = 6,
    seed: int = 7,
    map_size: float = DEFAULT_MAP_SIZE,
) -> list[IncidentRecord]:
    """Generate ``count`` synthetic incidents with reproducible randomness.

    Severity drives how many units an incident needs: critical calls (5) request
    three units, minor calls (1-2) request one.
    """
    if count < 0:
        raise ValueError("count must be non-negative")
    if map_size <= 0:
        raise ValueError("map_size must be positive")

    rng = random.Random(seed)
    incidents: list[IncidentRecord] = []
    for index in range(count):
        severity = rng.randint(SEVERITY_MIN, SEVERITY_MAX)
        incidents.append(
            IncidentRecord(
                incident_id=f"INC-{index + 1:03d}",
                location=_random_point(rng, map_size),
                severity=severity,
                required_units=1 if severity <= 2 else 2 if severity <= 4 else 3,
                # Calls arrive over the first 10 simulated minutes.
                time_reported_s=float(rng.randint(0, 600)),
            )
        )
    return incidents


def generate_vehicles(
    count: int = 4,
    seed: int = 11,
    map_size: float = DEFAULT_MAP_SIZE,
) -> list[VehicleRecord]:
    """Generate ``count`` synthetic vehicles, cycling through the archetypes."""
    if count < 0:
        raise ValueError("count must be non-negative")
    if map_size <= 0:
        raise ValueError("map_size must be positive")

    rng = random.Random(seed)
    kinds = list(VEHICLE_KINDS)
    vehicles: list[VehicleRecord] = []
    for index in range(count):
        kind = kinds[index % len(kinds)]
        vehicles.append(
            VehicleRecord(
                vehicle_id=f"VEH-{index + 1:03d}",
                kind=kind,
                capabilities=VEHICLE_KINDS[kind],
                location=_random_point(rng, map_size),
                status="available",
            )
        )
    return vehicles


def generate_grid_network(
    rows: int = 4,
    cols: int = 4,
    spacing: float = 1.0,
    base_travel_time_s: float = 60.0,
) -> RoadNetworkRecord:
    """Build a bidirectional grid graph, the simplest plausible road network.

    A grid is used deliberately: it is easy to reason about, easy to visualise,
    and it lets routing and allocation be tested against known answers. Later
    stages can swap in richer topologies without touching callers.
    """
    if rows < 2 or cols < 2:
        raise ValueError("grid needs at least 2 rows and 2 columns")
    if spacing <= 0 or base_travel_time_s <= 0:
        raise ValueError("spacing and base_travel_time_s must be positive")

    def node_id(row: int, col: int) -> str:
        return f"N{row}{col}"

    nodes: dict[str, SimPoint] = {
        node_id(row, col): (round(col * spacing, 3), round(row * spacing, 3))
        for row in range(rows)
        for col in range(cols)
    }

    edges: list[tuple[str, str, float]] = []
    for row in range(rows):
        for col in range(cols):
            if col + 1 < cols:
                a, b = node_id(row, col), node_id(row, col + 1)
                edges.extend([(a, b, base_travel_time_s), (b, a, base_travel_time_s)])
            if row + 1 < rows:
                a, b = node_id(row, col), node_id(row + 1, col)
                edges.extend([(a, b, base_travel_time_s), (b, a, base_travel_time_s)])

    return RoadNetworkRecord(nodes=nodes, edges=edges)


def generate_scenario(
    incident_count: int = 6,
    vehicle_count: int = 4,
    seed: int = 42,
    map_size: float = DEFAULT_MAP_SIZE,
) -> ScenarioRecord:
    """Generate one complete reproducible scenario (the standard entry point)."""
    return ScenarioRecord(
        incidents=generate_incidents(incident_count, seed=seed, map_size=map_size),
        vehicles=generate_vehicles(vehicle_count, seed=seed + 1, map_size=map_size),
        network=generate_grid_network(),
    )
