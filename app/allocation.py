"""Fleet allocation: constraints, objective, and explainability.

Responsibility
--------------
Own *decisions*: decide which vehicle serves which incident, prove that the
decision satisfies operational constraints, and explain why. This module is the
only place that knows about constraint satisfaction (CSP), the genetic
algorithm (GA), and replanning policy.

Stage 1 status
--------------
Data structures (``ConstraintSet``, ``Assignment``, ``AllocationResult``) are
implemented so the rest of the system and the tests can talk about results.
``check_constraints``, ``allocate`` and ``replan`` raise ``NotImplementedError``.

Why CSP *and* GA, rather than one method?
-----------------------------------------
They answer different questions, and the split is the core research claim of
RESQ-MIND:

1. **CSP (hard feasibility).** "Is there any assignment that respects the
   rules?" Rules are non-negotiable: a vehicle must carry the capability an
   incident needs, must not exceed its operating time, must not be double
   booked, and — if policy says so — must arrive within a maximum response
   time. A backtracking search with forward checking prunes the space early and
   returns ``UNSAT`` when the fleet genuinely cannot cover the demand. Crucially,
   a CSP failure is *proven*, which makes it explainable.

2. **GA (soft optimisation).** Among the many feasible assignments, "which is
   best?" Objective: minimise a weighted sum of total/mean travel time, the
   worst-case response time (fairness), and unmet high-severity demand.
   Permutation/priority encoding keeps every chromosome valid under CSP repair,
   so the GA never wastes generations on infeasible fleets.

Using CSP only gives a feasible-but-arbitrary answer; using GA only gives an
unexplained, possibly rule-breaking answer. CSP constrains, GA optimises, and
the explanation layer reports which constraint bound each assignment.

Constraint model (stage 2/3)
----------------------------
Hard constraints
  C1  capability   — vehicle capabilities must include the incident's need
  C2  capacity     — at most ``max_incidents_per_vehicle`` concurrent calls
  C3  exclusivity  — a vehicle is not in two places at once
  C4  response     — ``travel_time_s <= max_response_time_s``
  C5  shift        — cumulative busy time within ``max_shift_s``
Soft objectives (weights are configurable, not hard-coded)
  O1  total travel time
  O2  worst-case response time (equity across incidents)
  O3  severity-weighted unmet demand
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping, Sequence

from app.data_generator import SimPoint
from app.routing import RoadNetwork


@dataclass(frozen=True)
class ConstraintSet:
    """Hard operational rules. Defaults are illustrative, not clinical."""

    max_response_time_s: float = 900.0
    max_shift_s: float = 8 * 3600.0
    max_incidents_per_vehicle: int = 1
    require_capability_match: bool = True

    def __post_init__(self) -> None:
        if self.max_response_time_s <= 0:
            raise ValueError("max_response_time_s must be positive")
        if self.max_shift_s <= 0:
            raise ValueError("max_shift_s must be positive")
        if self.max_incidents_per_vehicle < 1:
            raise ValueError("max_incidents_per_vehicle must be at least 1")


@dataclass(frozen=True)
class Assignment:
    """One vehicle committed to one incident, with its justification."""

    vehicle_id: str
    incident_id: str
    travel_time_s: float
    #: Human-readable reason, e.g. "capability match; ETA 214 s <= 900 s limit".
    rationale: str = ""


@dataclass
class AllocationResult:
    """The outcome of one allocation round, shaped for explanation."""

    assignments: list[Assignment] = field(default_factory=list)
    unmet_incident_ids: list[str] = field(default_factory=list)
    #: Lower is better; comparable only within the same scenario and weights.
    objective_score: float = float("inf")
    #: A short narrative suitable for the UI, generated from the numbers above.
    explanation: list[str] = field(default_factory=list)

    @property
    def feasible(self) -> bool:
        return not self.unmet_incident_ids

    @property
    def assigned_count(self) -> int:
        return len(self.assignments)


@dataclass(frozen=True)
class AllocationRequest:
    """Immutable snapshot handed to the allocator for one decision round."""

    incident_locations: Mapping[str, SimPoint]
    incident_severity: Mapping[str, int]
    incident_requirements: Mapping[str, Sequence[str]]
    vehicle_locations: Mapping[str, SimPoint]
    vehicle_capabilities: Mapping[str, Sequence[str]]
    network: RoadNetwork
    constraints: ConstraintSet = ConstraintSet()

    def __post_init__(self) -> None:
        if set(self.incident_locations) != set(self.incident_requirements):
            raise ValueError("every incident needs a location and a requirement list")
        if set(self.vehicle_locations) != set(self.vehicle_capabilities):
            raise ValueError("every vehicle needs a location and a capability list")


def check_constraints(
    request: AllocationRequest,
    assignments: Sequence[Assignment],
) -> tuple[bool, list[str]]:
    """Validate assignments against ``ConstraintSet``.

    Returns ``(is_valid, violations)`` so the simulation can report *why* a plan
    was rejected — the explainability requirement, not just a boolean.
    """
    raise NotImplementedError(
        "CSP constraint checking is scheduled for stage 3; "
        "see docs/project_architecture.md"
    )


def allocate(request: AllocationRequest) -> AllocationResult:
    """Produce a feasible, optimised allocation together with its explanation.

    Planned pipeline (stage 3): build the capability/ETA matrix with A*, run
    backtracking CSP for proven feasibility, seed the GA population from that
    solution, evolve under CSP repair, then derive ``explanation`` strings from
    the binding constraints and the objective components.
    """
    raise NotImplementedError(
        "CSP + GA allocation is scheduled for stage 3; see docs/project_architecture.md"
    )


def replan(
    previous: AllocationResult,
    request: AllocationRequest,
    disturbance: str,
) -> AllocationResult:
    """Re-optimise after a dynamic event (new incident, vehicle breakdown, closure).

    Replanning policy (stage 4): keep in-progress commitments fixed, mark the
    remainder as free, and re-solve. ``disturbance`` is a short tag used in the
    explanation (e.g. ``"new_incident:INC-007"``).
    """
    raise NotImplementedError(
        "dynamic replanning is scheduled for stage 4; see docs/project_architecture.md"
    )
