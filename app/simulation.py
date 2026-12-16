"""Simulation orchestration: clock, state, and the replanning loop.

Responsibility
--------------
Own *time*. It materialises the synthetic scenario into domain objects, advances
a simulated clock, asks ``allocation`` for decisions, asks ``routing`` for
travel times, and records what happened so the run can be explained afterwards.

This is the seam between data/decisions and presentation. Keeping it separate
means the algorithms can be unit-tested without running a clock, and the CLI or
a future web UI can drive the same engine.

Stage 2 status; data model hardened in Milestone 3.1
----------------------------------------------------
Scenario loading (``SimulationEngine.from_config``), entity/config validation,
``snapshot()`` and the vehicle speed field are implemented. ``tick``, ``run`` and
``explain`` raise ``NotImplementedError`` until the clock, allocation and
explanation stages land.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any

from app import __stage__, data_generator
from app.allocation import ConstraintSet
from app.data_generator import (
    CAPABILITIES,
    DEFAULT_SPEED_UNITS_PER_S,
    INCIDENT_TYPES,
    SEVERITY_MAX,
    SEVERITY_MIN,
    SimPoint,
)
from app.routing import RoadNetwork

#: Lifecycle states a synthetic incident may hold.
INCIDENT_STATUSES: frozenset[str] = frozenset({"pending", "assigned", "resolved"})

#: Lifecycle states a synthetic vehicle may hold. ``busy`` is accepted as the
#: unavailable snapshot state used by the generator record schema and stage-2
#: tests; it behaves exactly like ``offline`` for availability checks.
VEHICLE_STATUSES: frozenset[str] = frozenset(
    {"available", "busy", "en_route", "on_scene", "offline"}
)


@dataclass(frozen=True)
class Incident:
    """A synthetic emergency awaiting or receiving service."""

    incident_id: str
    location: SimPoint
    severity: int
    required_units: int
    time_reported_s: float
    incident_type: str
    required_capabilities: tuple[str, ...]
    status: str = "pending"  # "pending" | "assigned" | "resolved"

    def __post_init__(self) -> None:
        if not isinstance(self.incident_id, str) or not self.incident_id.strip():
            raise ValueError("incident_id must be a non-empty string")
        if not (
            isinstance(self.location, tuple)
            and len(self.location) == 2
            and all(
                isinstance(coordinate, (int, float))
                and not isinstance(coordinate, bool)
                and math.isfinite(coordinate)
                for coordinate in self.location
            )
        ):
            raise ValueError("location must be a pair of finite coordinates")
        if (
            not isinstance(self.severity, int)
            or isinstance(self.severity, bool)
            or not SEVERITY_MIN <= self.severity <= SEVERITY_MAX
        ):
            raise ValueError(
                f"severity must be an integer in [{SEVERITY_MIN}, {SEVERITY_MAX}]"
            )
        if (
            not isinstance(self.required_units, int)
            or isinstance(self.required_units, bool)
            or not 1 <= self.required_units <= 3
        ):
            raise ValueError("required_units must be an integer in [1, 3]")
        if (
            not isinstance(self.time_reported_s, (int, float))
            or isinstance(self.time_reported_s, bool)
            or not math.isfinite(self.time_reported_s)
            or self.time_reported_s < 0
        ):
            raise ValueError("time_reported_s must be finite and non-negative")
        if self.incident_type not in INCIDENT_TYPES:
            raise ValueError(
                f"unknown synthetic incident type {self.incident_type!r}; "
                f"known types are {sorted(INCIDENT_TYPES)}"
            )
        capabilities = tuple(self.required_capabilities)
        if capabilities != INCIDENT_TYPES[self.incident_type]:
            raise ValueError(
                f"required_capabilities must match the mapping for "
                f"{self.incident_type!r}: {INCIDENT_TYPES[self.incident_type]}"
            )
        if not set(capabilities) <= CAPABILITIES:
            raise ValueError("required_capabilities contains unknown capabilities")
        if self.status not in INCIDENT_STATUSES:
            raise ValueError(f"unknown incident status {self.status!r}")

    @property
    def is_open(self) -> bool:
        return self.status != "resolved"


@dataclass
class Vehicle:
    """A synthetic emergency vehicle. Mutable: its status changes during a run."""

    vehicle_id: str
    kind: str
    capabilities: tuple[str, ...]
    location: SimPoint
    speed_units_per_s: float = DEFAULT_SPEED_UNITS_PER_S
    status: str = "available"  # see VEHICLE_STATUSES

    def __post_init__(self) -> None:
        if not isinstance(self.vehicle_id, str) or not self.vehicle_id.strip():
            raise ValueError("vehicle_id must be a non-empty string")
        if self.kind not in data_generator.VEHICLE_KINDS:
            raise ValueError(f"unknown vehicle kind {self.kind!r}")
        capabilities = tuple(self.capabilities)
        if not capabilities:
            raise ValueError("capabilities must not be empty")
        if len(set(capabilities)) != len(capabilities):
            raise ValueError("capabilities must not contain duplicates")
        if not set(capabilities) <= CAPABILITIES:
            raise ValueError("capabilities contains unknown capability names")
        if not (
            isinstance(self.location, tuple)
            and len(self.location) == 2
            and all(
                isinstance(coordinate, (int, float))
                and not isinstance(coordinate, bool)
                and math.isfinite(coordinate)
                for coordinate in self.location
            )
        ):
            raise ValueError("location must be a pair of finite coordinates")
        if not math.isfinite(self.speed_units_per_s) or self.speed_units_per_s <= 0:
            raise ValueError("speed_units_per_s must be positive and finite")
        if self.status not in VEHICLE_STATUSES:
            raise ValueError(f"unknown vehicle status {self.status!r}")

    @property
    def is_available(self) -> bool:
        return self.status == "available"


@dataclass(frozen=True)
class SimulationConfig:
    """Everything needed to reproduce a run from a seed."""

    seed: int = 42
    incident_count: int = 6
    vehicle_count: int = 4
    duration_s: float = 3600.0
    replan_interval_s: float = 120.0
    constraints: ConstraintSet = field(default_factory=ConstraintSet)

    def __post_init__(self) -> None:
        if not isinstance(self.seed, int) or isinstance(self.seed, bool):
            raise ValueError("seed must be an integer")
        for name, value in (
            ("incident_count", self.incident_count),
            ("vehicle_count", self.vehicle_count),
        ):
            if not isinstance(value, int) or isinstance(value, bool):
                raise ValueError(f"{name} must be an integer")
        if self.incident_count < 0:
            raise ValueError("incident_count must be non-negative")
        if self.vehicle_count < 1:
            raise ValueError("vehicle_count must be at least 1")
        for name in ("duration_s", "replan_interval_s"):
            value = getattr(self, name)
            if (
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"{name} must be a finite positive number")


class SimulationEngine:
    """Holds one scenario's state and drives it forward through simulated time."""

    def __init__(
        self,
        config: SimulationConfig,
        network: RoadNetwork,
        incidents: list[Incident],
        vehicles: list[Vehicle],
    ) -> None:
        self.config = config
        self.network = network
        self.incidents = incidents
        self.vehicles = vehicles
        self.clock_s: float = 0.0
        #: Chronological log of (simulated time, event, detail) for explanations.
        self.event_log: list[tuple[float, str, dict[str, Any]]] = []

    @classmethod
    def from_config(cls, config: SimulationConfig | None = None) -> "SimulationEngine":
        """Build an engine from synthetic data — the only supported entry point.

        Real dispatch records are intentionally unsupported: this project must
        never ingest operational or patient data.
        """
        config = config or SimulationConfig()
        scenario = data_generator.generate_scenario(
            incident_count=config.incident_count,
            vehicle_count=config.vehicle_count,
            seed=config.seed,
        )
        incidents = [
            Incident(
                incident_id=record["incident_id"],
                location=record["location"],
                severity=record["severity"],
                required_units=record["required_units"],
                time_reported_s=record["time_reported_s"],
                incident_type=record["incident_type"],
                required_capabilities=tuple(record["required_capabilities"]),
            )
            for record in scenario["incidents"]
        ]
        vehicles = [
            Vehicle(
                vehicle_id=record["vehicle_id"],
                kind=record["kind"],
                capabilities=tuple(record["capabilities"]),
                location=record["location"],
                speed_units_per_s=record["speed_units_per_s"],
                status=record["status"],
            )
            for record in scenario["vehicles"]
        ]
        return cls(
            config=config,
            network=RoadNetwork.from_records(scenario["network"]),
            incidents=incidents,
            vehicles=vehicles,
        )

    # -- state inspection -------------------------------------------------
    @property
    def available_vehicles(self) -> list[Vehicle]:
        return [vehicle for vehicle in self.vehicles if vehicle.is_available]

    @property
    def open_incidents(self) -> list[Incident]:
        return [incident for incident in self.incidents if incident.is_open]

    def set_vehicle_status(self, vehicle_id: str, status: str) -> Vehicle:
        """Update a vehicle's status, returning the updated object.

        Errors instead of silently ignoring an unknown id: a silently dropped
        state change would corrupt an entire simulation run.
        """
        if status not in VEHICLE_STATUSES:
            raise ValueError(f"unknown vehicle status {status!r}")
        for index, vehicle in enumerate(self.vehicles):
            if vehicle.vehicle_id == vehicle_id:
                self.vehicles[index] = replace(vehicle, status=status)
                self.event_log.append(
                    (self.clock_s, "vehicle_status", {"vehicle_id": vehicle_id, "status": status})
                )
                return self.vehicles[index]
        raise KeyError(f"unknown vehicle {vehicle_id!r}")

    def snapshot(self) -> dict[str, Any]:
        """Plain-data summary of current state, safe to print or serialise."""
        return {
            "stage": __stage__,
            "clock_s": self.clock_s,
            "seed": self.config.seed,
            "network": {
                "nodes": len(self.network),
                "edges": self.network.edge_count,
            },
            "incidents": {
                "total": len(self.incidents),
                "open": len(self.open_incidents),
                "by_severity": _count_by(self.incidents, lambda i: i.severity),
            },
            "vehicles": {
                "total": len(self.vehicles),
                "available": len(self.available_vehicles),
                "by_kind": _count_by(self.vehicles, lambda v: v.kind),
                "speed_units_per_s": sorted(
                    {vehicle.speed_units_per_s for vehicle in self.vehicles}
                ),
            },
            "event_count": len(self.event_log),
        }

    # -- forward simulation (stage 2+) ------------------------------------
    def tick(self, dt_s: float | None = None) -> None:
        """Advance simulated time by ``dt_s`` (default: the replan interval).

        Planned behaviour: expire stale reports, move en-route vehicles along
        their A* path, resolve incidents on arrival, inject scheduled
        disturbances, and trigger ``allocation.replan`` when the horizon is hit.
        """
        raise NotImplementedError(
            "time stepping is scheduled for stage 2; see docs/project_architecture.md"
        )

    def run(self) -> list[dict[str, Any]]:
        """Run the full episode and return the per-tick trace."""
        raise NotImplementedError(
            "episode execution is scheduled for stage 2; see docs/project_architecture.md"
        )

    def explain(self, result: Any = None) -> list[str]:
        """Render decisions and constraint outcomes as human-readable lines."""
        raise NotImplementedError(
            "the explanation layer is scheduled for stage 4; "
            "see docs/project_architecture.md"
        )


def _count_by(items: list[Any], key: Any) -> dict[Any, int]:
    counts: dict[Any, int] = {}
    for item in items:
        value = key(item)
        counts[value] = counts.get(value, 0) + 1
    return dict(sorted(counts.items(), key=lambda pair: str(pair[0])))
