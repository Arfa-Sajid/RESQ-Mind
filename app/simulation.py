"""Simulation orchestration: clock, state, and the replanning loop.

Responsibility
--------------
Own *time*. It materialises the synthetic scenario into domain objects, advances
a simulated clock, asks ``allocation`` for decisions, asks ``routing`` for
travel times, and records what happened so the run can be explained afterwards.

This is the seam between data/decisions and presentation. Keeping it separate
means the algorithms can be unit-tested without running a clock, and the CLI or
a future web UI can drive the same engine.

Stage 2 status
--------------
Scenario loading (``SimulationEngine.from_config``), validation, ``snapshot()``
and the vehicle speed field are implemented. ``tick``, ``run`` and ``explain``
raise ``NotImplementedError`` until the clock and allocation stages land.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any

from app import __stage__, data_generator
from app.allocation import ConstraintSet
from app.data_generator import DEFAULT_SPEED_UNITS_PER_S, SimPoint
from app.routing import RoadNetwork


@dataclass(frozen=True)
class Incident:
    """A synthetic emergency awaiting or receiving service."""

    incident_id: str
    location: SimPoint
    severity: int
    required_units: int
    time_reported_s: float
    status: str = "pending"  # "pending" | "assigned" | "resolved"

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
    status: str = "available"  # "available" | "en_route" | "on_scene" | "offline"

    def __post_init__(self) -> None:
        if not math.isfinite(self.speed_units_per_s) or self.speed_units_per_s <= 0:
            raise ValueError("speed_units_per_s must be positive and finite")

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
        if self.incident_count < 0:
            raise ValueError("incident_count must be non-negative")
        if self.vehicle_count < 1:
            raise ValueError("vehicle_count must be at least 1")
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if self.replan_interval_s <= 0:
            raise ValueError("replan_interval_s must be positive")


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
