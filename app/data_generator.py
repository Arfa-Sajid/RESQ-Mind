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

import math
import random
from typing import NotRequired, TypedDict

#: A point on the abstract 2-D map, ``(x, y)`` in map units.
SimPoint = tuple[float, float]

SEVERITY_MIN = 1
SEVERITY_MAX = 5

#: Default reference speed for the abstract map, in map units per second.
#: 1 map unit ~ 1 km and 60 km/h => 1 unit per 60 s. A network may declare its
#: own reference speed: for a grid it is ``spacing / base_travel_time_s``.
#: Edge travel times in ``RoadNetworkRecord`` must be expressed at that
#: reference speed; slower vehicles scale those times up (see
#: ``app.routing.a_star``).
DEFAULT_SPEED_UNITS_PER_S = 1.0 / 60.0

#: Vehicle archetypes and the capabilities they bring to an incident.
VEHICLE_KINDS: dict[str, tuple[str, ...]] = {
    "ambulance": ("medical", "transport"),
    "fire_engine": ("fire_suppression", "rescue"),
    "rescue_unit": ("rescue", "extrication"),
}

#: The complete capability vocabulary. Every requirement and every vehicle
#: capability must be a member of this set; the eligibility rule is
#: ``required_capabilities`` is a subset of ``vehicle_capabilities``.
CAPABILITIES: frozenset[str] = frozenset(
    capability for capabilities in VEHICLE_KINDS.values() for capability in capabilities
)

#: Synthetic incident categories and the capabilities they demand.
#:
#: These are invented labels for an educational model. They carry no clinical or
#: operational meaning, and every requirement set is deliberately coverable by at
#: least one vehicle archetype so capability matching is a real constraint rather
#: than an unsatisfiable one.
INCIDENT_TYPES: dict[str, tuple[str, ...]] = {
    "medical_emergency": ("medical",),
    "patient_transport": ("medical", "transport"),
    "structure_fire": ("fire_suppression",),
    "traffic_collision": ("rescue",),
    "entrapment": ("rescue", "extrication"),
    "fire_rescue": ("fire_suppression", "rescue"),
}

DEFAULT_MAP_SIZE = 10.0


class IncidentRecord(TypedDict):
    """A single synthetic emergency call."""

    incident_id: str
    location: SimPoint
    severity: int  # 1 (minor) .. 5 (critical)
    required_units: int
    time_reported_s: float
    incident_type: str
    required_capabilities: tuple[str, ...]


class VehicleRecord(TypedDict):
    """A single synthetic emergency vehicle."""

    vehicle_id: str
    kind: str
    capabilities: tuple[str, ...]
    location: SimPoint
    #: Illustrative movement speed in map units per second. Not a performance
    #: specification for any real vehicle; defaults to the map reference speed.
    speed_units_per_s: float
    status: str  # "available" | "busy" | "en_route" | "on_scene" | "offline"


class RoadNetworkRecord(TypedDict):
    """A directed weighted graph used as the abstract road network."""

    nodes: dict[str, SimPoint]
    #: ``(from_node, to_node, travel_time_seconds)`` triples.
    edges: list[tuple[str, str, float]]
    #: Speed at which every edge weight is expressed, in map units per second.
    #: Omitted records are treated as using ``DEFAULT_SPEED_UNITS_PER_S``.
    reference_speed_units_per_s: NotRequired[float]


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
    if not math.isfinite(map_size) or map_size <= 0:
        raise ValueError("map_size must be a finite positive number")

    rng = random.Random(seed)
    # First pass: exactly the historical draw order (severity, x, y, report
    # time). The documented seed-42 scenario depends on this order, so incident
    # types are drawn in a second pass rather than interleaved with these calls.
    base_records: list[tuple[str, SimPoint, int, int, float]] = []
    for index in range(count):
        severity = rng.randint(SEVERITY_MIN, SEVERITY_MAX)
        base_records.append(
            (
                f"INC-{index + 1:03d}",
                _random_point(rng, map_size),
                severity,
                1 if severity <= 2 else 2 if severity <= 4 else 3,
                # Calls arrive over the first 10 simulated minutes.
                float(rng.randint(0, 600)),
            )
        )

    # Second pass: derive a synthetic incident type, then its capabilities. The
    # capability set is looked up from the type, never drawn independently, so
    # the record can never disagree with the published mapping.
    type_names = tuple(INCIDENT_TYPES)
    incidents: list[IncidentRecord] = []
    for incident_id, location, severity, required_units, time_reported_s in base_records:
        incident_type = type_names[rng.randrange(len(type_names))]
        incidents.append(
            IncidentRecord(
                incident_id=incident_id,
                location=location,
                severity=severity,
                required_units=required_units,
                time_reported_s=time_reported_s,
                incident_type=incident_type,
                required_capabilities=INCIDENT_TYPES[incident_type],
            )
        )
    return incidents


def generate_vehicles(
    count: int = 4,
    seed: int = 11,
    map_size: float = DEFAULT_MAP_SIZE,
    speed_units_per_s: float = DEFAULT_SPEED_UNITS_PER_S,
) -> list[VehicleRecord]:
    """Generate ``count`` synthetic vehicles, cycling through the archetypes.

    All vehicles receive the same illustrative speed by default. Pass a different
    ``speed_units_per_s`` to model a uniformly faster or slower fleet; per-vehicle
    differences are the caller's choice, because inventing performance figures
    per vehicle type would fake data the simulation has no basis for.
    """
    if count < 0:
        raise ValueError("count must be non-negative")
    if not math.isfinite(map_size) or map_size <= 0:
        raise ValueError("map_size must be a finite positive number")
    if not math.isfinite(speed_units_per_s) or speed_units_per_s <= 0:
        raise ValueError("speed_units_per_s must be a finite positive number")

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
                speed_units_per_s=speed_units_per_s,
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

    Every edge spans ``spacing`` map units in ``base_travel_time_s`` seconds, so
    the network's reference speed is ``spacing / base_travel_time_s``. It is
    recorded in the returned record so ``RoadNetwork`` and ``a_star`` can scale
    ETAs consistently for non-default grids instead of assuming 1 unit / 60 s.
    """
    if rows < 2 or cols < 2:
        raise ValueError("grid needs at least 2 rows and 2 columns")
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError("spacing must be a finite positive number")
    if not math.isfinite(base_travel_time_s) or base_travel_time_s <= 0:
        raise ValueError("base_travel_time_s must be a finite positive number")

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

    return RoadNetworkRecord(
        nodes=nodes,
        edges=edges,
        reference_speed_units_per_s=spacing / base_travel_time_s,
    )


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
