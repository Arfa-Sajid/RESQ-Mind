"""Fleet allocation: constraints, objective, and explainability.

Responsibility
--------------
Own *decisions*: decide which vehicle serves which incident, prove that the
decision satisfies operational constraints, and explain why. This module is the
only place that knows about constraint satisfaction (CSP), the genetic
algorithm (GA), and replanning policy.

Stage status
------------
Milestone 3.1 hardened the data model: snapshots carry authoritative speeds,
availability and search/GA configuration; results carry explicit proof, coverage
and budget fields; and ``objective_score`` is a read-only value derived from a
``RankingContext``. ``check_constraints``, ``allocate`` and ``replan`` still raise
``NotImplementedError``: no CSP search, GA operation or dynamic replanning has
been implemented, and this module never returns a placeholder answer. The design
recorded below is frozen (Milestone 3.0); it is the contract later milestones
must meet, not behaviour claimed here.

Result lifecycle
----------------
``csp_status=None`` is a lifecycle state meaning "the allocator has not run",
not a fifth CSP outcome. The four real outcomes are ``feasible``, ``partial``,
``infeasible`` and ``unknown``. ``coverage_optimality_proven`` (with the
compatibility alias ``optimality_proven``) means the lexicographic
``(assigned_count, assigned_severity_weight)`` class is proven optimal; it does
not claim response-time or GA optimality. ``full_coverage_status`` reports
``possible``, ``impossible`` or ``unknown`` separately. Budget exhaustion in
Phase A implies unknown coverage; exhaustion in Phase B means coverage
impossibility was already proven but partial-plan optimality was not.

Why CSP *and* GA, rather than one method?
-----------------------------------------
They answer different questions, and the split is the core research claim of
RESQ-MIND:

1. **CSP (hard feasibility).** "Is there any assignment that respects the
   rules?" Rules are non-negotiable: a vehicle must carry every capability an
   incident needs, must not be double booked, and must arrive within the
   maximum response time. A backtracking search with forward checking prunes
   the space early and returns a *proven* answer — including a proven
   infeasibility, which is what makes the outcome explainable. Search work is
   capped by a node budget, so a budget-exhausted search reports ``unknown``
   instead of pretending the fleet cannot cope.

2. **GA (soft optimisation).** Among the feasible plans, "which is best?"
   Assignment-vector chromosomes (one gene per incident: a vehicle id or an
   explicit "unassigned") plus feasibility-preserving repair keep every
   chromosome valid, so the GA never wastes generations on infeasible fleets
   and can never trade a hard constraint for a better score.

Using CSP only gives a feasible-but-arbitrary answer; using GA only gives an
unexplained, possibly rule-breaking answer. CSP constrains, GA optimises, and
the explanation layer reports which constraint bound each assignment.

Constraint model (frozen for stage 3)
-------------------------------------
Hard constraints
  C1  capability   — required capabilities must be a subset of the vehicle's
                     capabilities; enforced when ``require_capability_match``
  C2  exclusivity  — one active incident assignment per vehicle. Stage 3
                     rejects ``max_incidents_per_vehicle != 1``.
  C3  single unit  — exactly one vehicle per incident. ``required_units`` (1-3)
                     is generated but deliberately ignored: multi-unit demand
                     is deferred, not silently satisfied.
  C4  response     — ``travel_time_s <= max_response_time_s``
  C5  shift        — cumulative busy time within ``max_shift_s``.
                     DEFERRED: no busy-time, service-time or shift-usage field
                     exists, so this rule is declared and not enforced. Stage 3
                     must say so rather than pretend to check it.

Soft objective (lexicographic, no scalar exchange rate)
  Plans are ordered by the key K = (-assigned_count, -assigned_severity_weight,
  response_term), lowest first:

  1. more assigned incidents is better;
  2. among equal counts, more assigned severity weight is better;
  3. among equal count and weight, a lower response term is better, where
     response_term = sum(s_i * t_i) / W + lambda * max(t_i),
     ``W`` is the total severity weight of the request, ``s_i`` and ``t_i`` the
     severity and ETA of assigned incident ``i``, and
     ``lambda = worst_response_weight``.

  Count dominates weight, and weight dominates response time; nothing is
  traded across a tier. A penalty on unassigned severity weight alone cannot
  express this: one severity-3 incident and a severity-1 plus severity-2 pair
  leave the same weight unmet, so a weight-only penalty would let the faster
  plan win with fewer incidents served. The CSP maximises (count, weight) and
  proves the optimum; the GA only minimises the response term inside that
  proven class.
"""

from __future__ import annotations

import math
from collections.abc import Mapping as MappingABC
from dataclasses import dataclass, field
from typing import Literal, Mapping, Sequence

from app.data_generator import (
    CAPABILITIES,
    SEVERITY_MAX,
    SEVERITY_MIN,
    SimPoint,
)
from app.routing import (
    STATUS_AVAILABLE,
    STATUS_VEHICLE_UNAVAILABLE,
    EtaMatrix,
    RoadNetwork,
)

#: Honest outcomes of the feasibility search (Milestone 3.0).
CspStatus = Literal["feasible", "partial", "infeasible", "unknown"]

#: Whether complete coverage is possible. ``unknown`` is a real answer.
FullCoverageStatus = Literal["possible", "impossible", "unknown"]

#: Which phase consumed the node budget, when one did. ``full_coverage`` is the
#: Phase A search for any complete assignment; ``partial_optimisation`` is the
#: Phase B branch and bound over ``(assigned_count, assigned_severity_weight)``.
BudgetExhaustedPhase = Literal["none", "full_coverage", "partial_optimisation"]

CSP_STATUSES: frozenset[str] = frozenset(
    {"feasible", "partial", "infeasible", "unknown"}
)
FULL_COVERAGE_STATUSES: frozenset[str] = frozenset(
    {"possible", "impossible", "unknown"}
)
BUDGET_EXHAUSTED_PHASES: frozenset[str] = frozenset(
    {"none", "full_coverage", "partial_optimisation"}
)


def _is_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _require_identifier(label: str, value: object) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a non-empty string")


def _require_finite_positive(label: str, value: object) -> None:
    if not _is_number(value) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{label} must be a finite positive number")


def _require_finite_non_negative(label: str, value: object) -> None:
    if not _is_number(value) or not math.isfinite(value) or value < 0:
        raise ValueError(f"{label} must be a finite non-negative number")


def _require_non_negative_or_inf(label: str, value: object) -> None:
    if not _is_number(value) or math.isnan(value) or value < 0:
        raise ValueError(f"{label} must be non-negative, finite or inf")


def _require_point(label: str, point: object) -> None:
    if not isinstance(point, tuple) or len(point) != 2:
        raise ValueError(f"{label} must be an (x, y) tuple")
    for coordinate in point:
        if not _is_number(coordinate) or not math.isfinite(coordinate):
            raise ValueError(f"{label} coordinates must be finite numbers")


def _require_mapping(label: str, value: object) -> MappingABC:
    if not isinstance(value, MappingABC):
        raise ValueError(f"{label} must be a mapping")
    return value


def _require_capability_sequence(
    label: str, values: object, *, allow_empty: bool
) -> tuple[str, ...]:
    if isinstance(values, (str, bytes)) or not isinstance(values, Sequence):
        raise ValueError(f"{label} must be a sequence of capability names")
    capabilities = tuple(values)
    if not capabilities and not allow_empty:
        raise ValueError(f"{label} must declare at least one capability")
    for capability in capabilities:
        if not isinstance(capability, str) or capability not in CAPABILITIES:
            raise ValueError(
                f"{label} contains unknown capability {capability!r}; "
                f"known capabilities are {sorted(CAPABILITIES)}"
            )
    if len(set(capabilities)) != len(capabilities):
        raise ValueError(f"{label} contains duplicate capabilities")
    return capabilities


@dataclass(frozen=True)
class ConstraintSet:
    """Hard operational rules. Defaults are illustrative, not clinical."""

    max_response_time_s: float = 900.0
    max_shift_s: float = 8 * 3600.0
    max_incidents_per_vehicle: int = 1
    require_capability_match: bool = True

    def __post_init__(self) -> None:
        _require_finite_positive("max_response_time_s", self.max_response_time_s)
        _require_finite_positive("max_shift_s", self.max_shift_s)
        if not _is_int(self.max_incidents_per_vehicle) or self.max_incidents_per_vehicle < 1:
            raise ValueError(
                "max_incidents_per_vehicle must be an integer of at least 1 "
                "(stage 3 supports exactly one active assignment per vehicle)"
            )
        if not isinstance(self.require_capability_match, bool):
            raise ValueError("require_capability_match must be a bool")


@dataclass(frozen=True)
class ObjectiveWeights:
    """Tuning for the third tier only: lower response time is better.

    ``worst_response_weight`` blends the worst-case ETA into the response term.
    It cannot outrank coverage: incident count and assigned severity weight are
    compared lexicographically before this weight is ever consulted.
    """

    worst_response_weight: float = 0.25

    def __post_init__(self) -> None:
        _require_finite_non_negative(
            "worst_response_weight", self.worst_response_weight
        )


@dataclass(frozen=True)
class CspConfig:
    """Deterministic search budget for the feasibility stage.

    Work is counted in node expansions, never wall-clock time, so a fixed seed
    replays exactly. Both phases share this budget.
    """

    node_budget: int = 200_000

    def __post_init__(self) -> None:
        if not _is_int(self.node_budget) or self.node_budget < 1:
            raise ValueError("node_budget must be an integer of at least 1")


@dataclass(frozen=True)
class GaConfig:
    """Configuration for the response-time tier of the genetic algorithm.

    These are illustrative defaults for an educational model, not tuned
    performance parameters: population 40, 50 generations, tournament 3,
    elitism 2, crossover 0.9, mutation 0.1, no patience limit and seed 0.
    Termination is by generation count (plus an optional no-improvement
    patience), never by wall-clock time. Relationships are validated: at least
    two parents, at least one generation, tournament size within the population,
    elitism below the population size, rates in [0, 1], and a positive integer
    patience when one is supplied.
    """

    population_size: int = 40
    generations: int = 50
    tournament_size: int = 3
    elitism: int = 2
    crossover_rate: float = 0.9
    mutation_rate: float = 0.1
    no_improvement_patience: int | None = None
    seed: int = 0

    def __post_init__(self) -> None:
        for name, value, minimum in (
            ("population_size", self.population_size, 2),
            ("generations", self.generations, 1),
            ("tournament_size", self.tournament_size, 2),
        ):
            if not _is_int(value) or value < minimum:
                raise ValueError(f"{name} must be an integer of at least {minimum}")
        if not _is_int(self.elitism) or not 0 <= self.elitism < self.population_size:
            raise ValueError("elitism must be between 0 and population_size - 1")
        if self.tournament_size > self.population_size:
            raise ValueError("tournament_size must not exceed population_size")
        for name, value in (
            ("crossover_rate", self.crossover_rate),
            ("mutation_rate", self.mutation_rate),
        ):
            if not _is_number(value) or not math.isfinite(value) or not 0.0 <= value <= 1.0:
                raise ValueError(f"{name} must be a finite number in [0, 1]")
        if self.no_improvement_patience is not None:
            if (
                not _is_int(self.no_improvement_patience)
                or self.no_improvement_patience < 1
            ):
                raise ValueError(
                    "no_improvement_patience must be None or an integer of at least 1"
                )
        if not _is_int(self.seed):
            raise ValueError("seed must be an integer")


def _response_term_bound(
    constraints: ConstraintSet, weights: ObjectiveWeights
) -> float:
    """Largest response term a valid plan can have for this request.

    The bound is derived, not tuned: every ETA is at most
    ``constraints.max_response_time_s``, so the weighted mean and the
    worst-response term cannot exceed ``T_max * (1 + lambda)``.
    """
    if not isinstance(constraints, ConstraintSet):
        raise ValueError("constraints must be a ConstraintSet")
    if not isinstance(weights, ObjectiveWeights):
        raise ValueError("weights must be an ObjectiveWeights")
    bound = constraints.max_response_time_s * (1.0 + weights.worst_response_weight)
    if not math.isfinite(bound) or bound <= 0.0:
        raise ValueError("the derived response-term bound must be finite and positive")
    return bound


@dataclass(frozen=True)
class Assignment:
    """One vehicle committed to one incident, with its justification."""

    vehicle_id: str
    incident_id: str
    travel_time_s: float
    #: Human-readable reason, e.g. "capability match; ETA 214 s <= 900 s limit".
    rationale: str = ""

    def __post_init__(self) -> None:
        _require_identifier("vehicle_id", self.vehicle_id)
        _require_identifier("incident_id", self.incident_id)
        # A zero-second ETA is legitimate: two points can snap to the same node.
        # Negative, NaN or infinite travel times are not.
        _require_finite_non_negative("travel_time_s", self.travel_time_s)
        if not isinstance(self.rationale, str):
            raise ValueError("rationale must be a string")


@dataclass(frozen=True)
class RankingContext:
    """Request facts required to derive one result's lexicographic score.

    The score depends on the instance's incident count, total severity weight,
    response limit and worst-response weight. Grouping them in one immutable
    value keeps ``objective_score`` derived: it cannot be supplied independently
    and silently contradict the plan it describes.
    """

    incident_count: int
    total_severity_weight: int
    constraints: ConstraintSet
    objective_weights: ObjectiveWeights

    def __post_init__(self) -> None:
        if not _is_int(self.incident_count) or self.incident_count < 0:
            raise ValueError("incident_count must be a non-negative integer")
        if not _is_int(self.total_severity_weight):
            raise ValueError("total_severity_weight must be an integer")
        if not (
            self.incident_count
            <= self.total_severity_weight
            <= SEVERITY_MAX * self.incident_count
        ):
            raise ValueError(
                "total_severity_weight must be between incident_count and "
                f"{SEVERITY_MAX} * incident_count"
            )
        if not isinstance(self.constraints, ConstraintSet):
            raise ValueError("constraints must be a ConstraintSet")
        if not isinstance(self.objective_weights, ObjectiveWeights):
            raise ValueError("objective_weights must be an ObjectiveWeights")
        _response_term_bound(self.constraints, self.objective_weights)


@dataclass(frozen=True)
class AllocationResult:
    """The outcome of one allocation round, shaped for explanation.

    Lifecycle and truth fields (Milestone 3.1):

    ``csp_status``
        ``None`` means the allocator has not run; it is not a fifth CSP outcome.
        Otherwise one of ``feasible``, ``partial``, ``infeasible`` or ``unknown``.
    ``full_coverage_status``
        ``possible``, ``impossible`` or ``unknown``. ``impossible`` requires a
        completed search or a sound independent argument, never a failed
        budget-limited search.
    ``coverage_optimality_proven`` (derived property; alias ``optimality_proven``)
        True only when the lexicographic ``(assigned_count,
        assigned_severity_weight)`` class is proven optimal. It says nothing
        about response-time optimality or the GA's heuristic search.
    ``assigned_count`` (derived property)
        ``len(assignments)``.
    ``ranking_context``
        The immutable request facts needed to derive ``objective_score``. It is
        required for any result that claims a CSP status.
    ``objective_score`` (derived property)
        The Milestone 3.0 scalar encoding of the lexicographic key, computed by
        :func:`ranking_score`. It is ``inf`` only for the unrun lifecycle state.
    ``response_term``
        ``sum(s_i * t_i) / W + lambda * max(t_i)`` in seconds. It must be finite
        for an evaluated result, within the derived bound, and exactly ``0.0``
        when no incident is assigned.
    ``assigned_severity_weight``
        Sum of severities of assigned incidents, validated against both the
        assignments and the ranking context.
    ``unmet_reasons`` / ``unmet_incident_ids``
        Exactly one non-empty diagnostic per unmet id. Reasons are diagnostics,
        not proofs of infeasibility.
    ``constraint_violations``
        Always empty here. ``AllocationResult`` stores accepted plans only;
        rejected-candidate violations are returned by :func:`check_constraints`.
    ``csp_nodes_explored`` / ``budget_exhausted_phase``
        Deterministic work accounting. A status of ``unknown`` requires at
        least one expansion and names exactly the phase that exhausted the
        budget; proven statuses must report ``none``.
    """

    assignments: list[Assignment] = field(default_factory=list)
    unmet_incident_ids: list[str] = field(default_factory=list)
    unmet_reasons: dict[str, str] = field(default_factory=dict)
    constraint_violations: list[str] = field(default_factory=list)
    #: A short narrative suitable for the UI, generated from the numbers above.
    explanation: list[str] = field(default_factory=list)
    #: ``None`` = lifecycle state "allocator has not run".
    csp_status: CspStatus | None = None
    full_coverage_status: FullCoverageStatus = "unknown"
    ranking_context: RankingContext | None = None
    assigned_severity_weight: int = 0
    response_term: float = float("inf")
    csp_nodes_explored: int = 0
    budget_exhausted_phase: BudgetExhaustedPhase = "none"

    def __post_init__(self) -> None:
        if self.csp_status is not None and self.csp_status not in CSP_STATUSES:
            raise ValueError(f"unknown csp_status {self.csp_status!r}")
        if self.full_coverage_status not in FULL_COVERAGE_STATUSES:
            raise ValueError(
                f"unknown full_coverage_status {self.full_coverage_status!r}"
            )
        if self.budget_exhausted_phase not in BUDGET_EXHAUSTED_PHASES:
            raise ValueError(
                f"unknown budget_exhausted_phase {self.budget_exhausted_phase!r}"
            )
        for label, value in (
            ("assignments", self.assignments),
            ("unmet_incident_ids", self.unmet_incident_ids),
            ("constraint_violations", self.constraint_violations),
            ("explanation", self.explanation),
        ):
            if not isinstance(value, list):
                raise ValueError(f"{label} must be a list")
        if not isinstance(self.unmet_reasons, dict):
            raise ValueError("unmet_reasons must be a dict")
        if not _is_int(self.csp_nodes_explored) or self.csp_nodes_explored < 0:
            raise ValueError("csp_nodes_explored must be a non-negative integer")
        if (
            not _is_int(self.assigned_severity_weight)
            or self.assigned_severity_weight < 0
        ):
            raise ValueError(
                "assigned_severity_weight must be a non-negative integer"
            )
        _require_non_negative_or_inf("response_term", self.response_term)
        if self.ranking_context is not None and not isinstance(
            self.ranking_context, RankingContext
        ):
            raise ValueError("ranking_context must be a RankingContext or None")

        seen_vehicles: set[str] = set()
        seen_incidents: set[str] = set()
        for assignment in self.assignments:
            if not isinstance(assignment, Assignment):
                raise ValueError("assignments must contain Assignment objects")
            if assignment.vehicle_id in seen_vehicles:
                raise ValueError(
                    f"vehicle {assignment.vehicle_id!r} is assigned more than once"
                )
            if assignment.incident_id in seen_incidents:
                raise ValueError(
                    f"incident {assignment.incident_id!r} is assigned more than once"
                )
            seen_vehicles.add(assignment.vehicle_id)
            seen_incidents.add(assignment.incident_id)

        if len(set(self.unmet_incident_ids)) != len(self.unmet_incident_ids):
            raise ValueError("unmet_incident_ids must not contain duplicates")
        for incident_id in self.unmet_incident_ids:
            _require_identifier("unmet incident id", incident_id)
        overlap = seen_incidents & set(self.unmet_incident_ids)
        if overlap:
            raise ValueError(
                f"incidents cannot be both assigned and unmet: {sorted(overlap)}"
            )
        if set(self.unmet_reasons) != set(self.unmet_incident_ids):
            raise ValueError(
                "unmet_reasons must have exactly one entry per unmet incident id"
            )
        for reason in self.unmet_reasons.values():
            if not isinstance(reason, str) or not reason.strip():
                raise ValueError("every unmet reason must be a non-empty string")

        for violation in self.constraint_violations:
            if not isinstance(violation, str) or not violation.strip():
                raise ValueError("constraint violations must be non-empty strings")
        if self.constraint_violations:
            raise ValueError(
                "AllocationResult stores accepted plans only; rejected-plan "
                "violations are returned by check_constraints"
            )
        for line in self.explanation:
            if not isinstance(line, str):
                raise ValueError("explanation must contain strings")

        if self.csp_status is None:
            # Lifecycle state: nothing has been computed or claimed.
            if self.assignments or self.unmet_incident_ids or self.explanation:
                raise ValueError(
                    "an unrun allocation cannot carry assignments, unmet ids or "
                    "an explanation"
                )
            if self.ranking_context is not None:
                raise ValueError("an unrun allocation cannot have a ranking context")
            if self.assigned_severity_weight != 0:
                raise ValueError("an unrun allocation cannot report severity weight")
            if self.response_term != float("inf"):
                raise ValueError("an unrun allocation cannot carry a response term")
            if self.csp_nodes_explored != 0 or self.budget_exhausted_phase != "none":
                raise ValueError("an unrun allocation cannot report search work")
            if self.full_coverage_status != "unknown":
                raise ValueError(
                    "an unrun allocation cannot claim a coverage verdict"
                )
            return

        # An evaluated result must carry enough context to derive its score.
        context = self.ranking_context
        if context is None:
            raise ValueError("an evaluated result requires a ranking_context")
        if not math.isfinite(self.response_term):
            raise ValueError("an evaluated result requires a finite response_term")
        bound = _response_term_bound(context.constraints, context.objective_weights)
        if self.response_term > bound + 1e-9:
            raise ValueError(
                "response_term exceeds the maximum possible value given the "
                f"response limit and worst-response weight ({bound}); the tier "
                "guarantee would not hold"
            )
        if not self.assignments and self.response_term != 0.0:
            raise ValueError("an empty assignment must have response_term 0.0")
        if not (
            self.assigned_count
            <= self.assigned_severity_weight
            <= SEVERITY_MAX * self.assigned_count
        ):
            raise ValueError(
                "assigned_severity_weight must be between assigned_count and "
                f"{SEVERITY_MAX} * assigned_count"
            )
        if self.assigned_severity_weight > context.total_severity_weight:
            raise ValueError(
                "assigned_severity_weight cannot exceed the request's total severity"
            )
        if self.assigned_count + len(self.unmet_incident_ids) != context.incident_count:
            raise ValueError(
                "assigned_count plus unmet_incident_ids must equal the request's "
                "incident count"
            )
        unmet_count = len(self.unmet_incident_ids)
        if self.assigned_severity_weight > context.total_severity_weight - unmet_count:
            raise ValueError(
                "assigned_severity_weight cannot exceed total_severity_weight minus "
                "the number of unmet incidents (each incident has severity >= 1)"
            )
        # Reuse the one canonical encoding so objective_score cannot disagree.
        score = ranking_score(
            incident_count=context.incident_count,
            total_severity_weight=context.total_severity_weight,
            assigned_count=self.assigned_count,
            assigned_severity_weight=self.assigned_severity_weight,
            response_term=self.response_term,
            constraints=context.constraints,
            weights=context.objective_weights,
        )
        if not math.isfinite(score):
            raise ValueError("an evaluated result must have a finite objective_score")

        if self.csp_status == "unknown":
            if context.incident_count == 0:
                raise ValueError("an empty request cannot exhaust a search budget")
            if self.budget_exhausted_phase not in (
                "full_coverage",
                "partial_optimisation",
            ):
                raise ValueError(
                    "an unknown result must name the phase that exhausted the budget"
                )
            if self.csp_nodes_explored <= 0:
                raise ValueError(
                    "an unknown result must report at least one explored node"
                )
            if self.budget_exhausted_phase == "full_coverage":
                if self.full_coverage_status != "unknown":
                    raise ValueError(
                        "Phase A exhaustion requires full_coverage_status 'unknown'"
                    )
            elif self.full_coverage_status != "impossible":
                raise ValueError(
                    "Phase B can only run after full coverage is proven impossible"
                )
        elif self.budget_exhausted_phase != "none":
            raise ValueError(
                "budget_exhausted_phase must be 'none' for a proven status"
            )

        if self.csp_status == "feasible":
            if self.unmet_incident_ids:
                raise ValueError("a feasible result cannot have unmet incidents")
            if self.assigned_count != context.incident_count:
                raise ValueError("a feasible result must cover every incident")
            if self.assigned_severity_weight != context.total_severity_weight:
                raise ValueError(
                    "a feasible result must assign the request's total severity weight"
                )
            if self.full_coverage_status != "possible":
                raise ValueError(
                    "a feasible result must report full_coverage_status 'possible'"
                )
        elif self.csp_status == "partial":
            if not self.assignments or not self.unmet_incident_ids:
                raise ValueError(
                    "a partial result must assign some incidents and name the rest"
                )
            if self.assigned_count >= context.incident_count:
                raise ValueError("a partial result cannot cover every incident")
            if self.full_coverage_status != "impossible":
                raise ValueError(
                    "a partial result requires proven full-coverage impossibility"
                )
        elif self.csp_status == "infeasible":
            if self.assignments:
                raise ValueError("an infeasible result cannot assign vehicles")
            if self.full_coverage_status != "impossible":
                raise ValueError(
                    "an infeasible result requires proven full-coverage impossibility"
                )

    @property
    def feasible(self) -> bool:
        """True only for a completed feasible round; unrun results are not feasible."""
        return self.csp_status == "feasible"

    @property
    def assigned_count(self) -> int:
        """Derived from ``assignments`` so it cannot go stale."""
        return len(self.assignments)

    @property
    def coverage_optimality_proven(self) -> bool:
        """Whether the proven coverage/severity class is optimal.

        This does not claim response-time optimality, and the GA never supplies
        this proof. ``unknown`` results always return ``False``.
        """
        return self.csp_status in ("feasible", "partial", "infeasible")

    @property
    def optimality_proven(self) -> bool:
        """Compatibility alias for :attr:`coverage_optimality_proven`."""
        return self.coverage_optimality_proven

    @property
    def objective_score(self) -> float:
        """Lexicographic ranking scalar derived from the result's context.

        Lower is better. ``inf`` means "not scored", which only occurs for the
        unrun lifecycle state. The value is comparable only within one request.
        """
        context = self.ranking_context
        if context is None or not math.isfinite(self.response_term):
            return float("inf")
        return ranking_score(
            incident_count=context.incident_count,
            total_severity_weight=context.total_severity_weight,
            assigned_count=self.assigned_count,
            assigned_severity_weight=self.assigned_severity_weight,
            response_term=self.response_term,
            constraints=context.constraints,
            weights=context.objective_weights,
        )


@dataclass(frozen=True)
class AllocationRequest:
    """Immutable snapshot handed to the allocator for one decision round.

    The request is authoritative for positions, capabilities, speeds and
    availability. ``vehicle_speeds`` and ``vehicle_available`` are optional here
    so the request can still be used for capability/exclusivity checking without
    routing data; :meth:`validate_for_allocation` requires them, and every
    allocation entry point calls it before doing any work.

    Search budgets and the GA seed/configuration are part of the snapshot too,
    so a fixed seed plus this request determines the whole run. A derived
    ``EtaMatrix`` is a per-round cache, never an independent source of truth:
    :func:`validate_eta_matrix` rejects one that disagrees with this request.
    """

    incident_locations: Mapping[str, SimPoint]
    incident_severity: Mapping[str, int]
    incident_requirements: Mapping[str, Sequence[str]]
    vehicle_locations: Mapping[str, SimPoint]
    vehicle_capabilities: Mapping[str, Sequence[str]]
    network: RoadNetwork
    constraints: ConstraintSet = field(default_factory=ConstraintSet)
    vehicle_speeds: Mapping[str, float] | None = None
    vehicle_available: Mapping[str, bool] | None = None
    objective_weights: ObjectiveWeights = field(default_factory=ObjectiveWeights)
    csp_config: CspConfig = field(default_factory=CspConfig)
    ga_config: GaConfig = field(default_factory=GaConfig)

    def __post_init__(self) -> None:
        incident_locations = _require_mapping(
            "incident_locations", self.incident_locations
        )
        incident_severity = _require_mapping(
            "incident_severity", self.incident_severity
        )
        incident_requirements = _require_mapping(
            "incident_requirements", self.incident_requirements
        )
        vehicle_locations = _require_mapping(
            "vehicle_locations", self.vehicle_locations
        )
        vehicle_capabilities = _require_mapping(
            "vehicle_capabilities", self.vehicle_capabilities
        )

        if set(incident_locations) != set(incident_severity):
            raise ValueError("every incident needs a location and a severity")
        if set(incident_locations) != set(incident_requirements):
            raise ValueError("every incident needs a location and a requirement list")
        if set(vehicle_locations) != set(vehicle_capabilities):
            raise ValueError("every vehicle needs a location and a capability list")
        if not isinstance(self.network, RoadNetwork):
            raise ValueError("network must be a RoadNetwork")
        if not isinstance(self.constraints, ConstraintSet):
            raise ValueError("constraints must be a ConstraintSet")
        if not isinstance(self.objective_weights, ObjectiveWeights):
            raise ValueError("objective_weights must be ObjectiveWeights")
        if not isinstance(self.csp_config, CspConfig):
            raise ValueError("csp_config must be a CspConfig")
        if not isinstance(self.ga_config, GaConfig):
            raise ValueError("ga_config must be a GaConfig")

        for incident_id, location in incident_locations.items():
            _require_identifier("incident id", incident_id)
            _require_point(f"incident {incident_id!r} location", location)
            severity = incident_severity[incident_id]
            if not _is_int(severity) or not SEVERITY_MIN <= severity <= SEVERITY_MAX:
                raise ValueError(
                    f"incident {incident_id!r} severity must be an integer in "
                    f"[{SEVERITY_MIN}, {SEVERITY_MAX}]"
                )
            _require_capability_sequence(
                f"incident {incident_id!r} requirements",
                incident_requirements[incident_id],
                allow_empty=True,
            )

        for vehicle_id, location in vehicle_locations.items():
            _require_identifier("vehicle id", vehicle_id)
            _require_point(f"vehicle {vehicle_id!r} location", location)
            _require_capability_sequence(
                f"vehicle {vehicle_id!r} capabilities",
                vehicle_capabilities[vehicle_id],
                allow_empty=False,
            )

        if self.vehicle_speeds is not None:
            speeds = _require_mapping("vehicle_speeds", self.vehicle_speeds)
            if set(speeds) != set(vehicle_locations):
                raise ValueError("vehicle_speeds must cover exactly the request vehicles")
            for vehicle_id, speed in speeds.items():
                _require_finite_positive(
                    f"vehicle {vehicle_id!r} speed", speed
                )

        if self.vehicle_available is not None:
            available = _require_mapping(
                "vehicle_available", self.vehicle_available
            )
            if set(available) != set(vehicle_locations):
                raise ValueError(
                    "vehicle_available must cover exactly the request vehicles"
                )
            for vehicle_id, flag in available.items():
                if not isinstance(flag, bool):
                    raise ValueError(
                        f"vehicle {vehicle_id!r} availability must be a bool"
                    )

    def validate_for_allocation(self) -> None:
        """Reject a snapshot that cannot support an allocation decision.

        Missing speeds or availability are errors, never defaults: inventing a
        speed or assuming a vehicle is free would silently change the answer.
        """
        if self.constraints.max_incidents_per_vehicle != 1:
            raise ValueError(
                "stage 3 supports exactly one active assignment per vehicle; "
                f"got max_incidents_per_vehicle={self.constraints.max_incidents_per_vehicle}"
            )
        if self.vehicle_speeds is None:
            raise ValueError(
                "allocation requires vehicle_speeds for every vehicle; "
                "none were supplied"
            )
        if self.vehicle_available is None:
            raise ValueError(
                "allocation requires vehicle_available for every vehicle; "
                "none were supplied"
            )

    def ranking_context(self) -> RankingContext:
        """Build the immutable score context for this request snapshot.

        The total severity weight is derived from the authoritative severity
        map; no caller-supplied scalar is trusted.
        """
        return RankingContext(
            incident_count=len(self.incident_locations),
            total_severity_weight=sum(self.incident_severity.values()),
            constraints=self.constraints,
            objective_weights=self.objective_weights,
        )


def ranking_score(
    *,
    incident_count: int,
    total_severity_weight: int,
    assigned_count: int,
    assigned_severity_weight: int,
    response_term: float,
    constraints: ConstraintSet,
    weights: ObjectiveWeights,
) -> float:
    """Encode the lexicographic plan order as one derived scalar (lower is better).

    Milestone 3.0 established

    ``K = (-assigned_count, -assigned_severity_weight, response_term)``

    and this function encodes it exactly. With ``T_max`` the response limit and
    ``lambda`` the worst-response weight, every valid plan has
    ``0 <= response_term <= T_max * (1 + lambda)``. Define

    ``B = T_max * (1 + lambda) + 1``  (one second above the largest response term)

    ``C = (total_severity_weight + 1) * B``

    ``score = (incident_count - assigned_count) * C
              + (total_severity_weight - assigned_severity_weight) * B
              + response_term``

    One more assigned incident always beats any possible weight or response
    advantage, and one more severity unit beats any response advantage. The
    constants are derived from the request and its limits, never tuned.

    The result is a ranking score, not a duration. It is comparable only between
    plans for the same request.
    """
    if not _is_int(incident_count) or incident_count < 0:
        raise ValueError("incident_count must be a non-negative integer")
    if not _is_int(total_severity_weight) or total_severity_weight < 0:
        raise ValueError("total_severity_weight must be a non-negative integer")
    if not _is_int(assigned_count) or not 0 <= assigned_count <= incident_count:
        raise ValueError("assigned_count must be an integer in [0, incident_count]")
    if not _is_int(assigned_severity_weight):
        raise ValueError("assigned_severity_weight must be an integer")
    if not (
        assigned_count <= assigned_severity_weight
        <= SEVERITY_MAX * assigned_count
    ):
        raise ValueError(
            "assigned_severity_weight must be between assigned_count and "
            f"{SEVERITY_MAX} * assigned_count"
        )
    if assigned_severity_weight > total_severity_weight:
        raise ValueError(
            "assigned_severity_weight cannot exceed total_severity_weight"
        )
    _require_non_negative_or_inf("response_term", response_term)

    bound = _response_term_bound(constraints, weights)
    if math.isfinite(response_term) and response_term > bound + 1e-9:
        raise ValueError(
            "response_term exceeds the maximum possible value given the response "
            f"limit and worst-response weight ({bound}); the tier guarantee "
            "would not hold"
        )

    response_bound = bound + 1.0
    incident_step = (total_severity_weight + 1) * response_bound
    severity_step = response_bound
    return (
        (incident_count - assigned_count) * incident_step
        + (total_severity_weight - assigned_severity_weight) * severity_step
        + response_term
    )


def validate_eta_matrix(request: AllocationRequest, matrix: EtaMatrix) -> None:
    """Reject a derived ETA matrix that disagrees with the authoritative request.

    The matrix must cover exactly the request's vehicle and incident ids, contain
    one entry per pair, and mirror the request's availability flags. Missing,
    extra, duplicated or contradictory data raises ``ValueError`` rather than
    turning into an "unassigned" outcome.

    Exact id-set equality is the Stage 3 rule. A future subset-fleet replan will
    need an explicit, documented relaxation (for example an allow-list of
    preserved ids); it must not be simulated by silently skipping entries.
    """
    if not isinstance(matrix, EtaMatrix):
        raise ValueError("matrix must be an EtaMatrix")
    if request.vehicle_available is None:
        raise ValueError(
            "ETA agreement cannot be checked without request vehicle_available flags"
        )

    expected_vehicles = set(request.vehicle_locations)
    expected_incidents = set(request.incident_locations)
    matrix_vehicles = tuple(matrix.vehicle_ids)
    matrix_incidents = tuple(matrix.incident_ids)
    if len(set(matrix_vehicles)) != len(matrix_vehicles):
        raise ValueError("ETA matrix contains duplicate vehicle ids")
    if len(set(matrix_incidents)) != len(matrix_incidents):
        raise ValueError("ETA matrix contains duplicate incident ids")
    if set(matrix_vehicles) != expected_vehicles:
        missing = sorted(expected_vehicles - set(matrix_vehicles))
        extra = sorted(set(matrix_vehicles) - expected_vehicles)
        raise ValueError(
            f"ETA matrix vehicles disagree with the request (missing={missing}, extra={extra})"
        )
    if set(matrix_incidents) != expected_incidents:
        missing = sorted(expected_incidents - set(matrix_incidents))
        extra = sorted(set(matrix_incidents) - expected_incidents)
        raise ValueError(
            f"ETA matrix incidents disagree with the request (missing={missing}, extra={extra})"
        )

    expected_pairs = len(expected_vehicles) * len(expected_incidents)
    if len(matrix) != expected_pairs:
        raise ValueError(
            f"ETA matrix has {len(matrix)} entries, expected {expected_pairs} "
            "(one per vehicle/incident pair)"
        )

    for vehicle_id in matrix_vehicles:
        for incident_id in matrix_incidents:
            try:
                entry = matrix.entry(vehicle_id, incident_id)
            except KeyError as exc:
                raise ValueError(
                    "ETA matrix is missing the pair "
                    f"({vehicle_id!r}, {incident_id!r}); every request pair "
                    "must have an entry"
                ) from exc
            if entry.vehicle_id != vehicle_id or entry.incident_id != incident_id:
                raise ValueError(
                    "ETA entry ids do not match the pair they are stored under"
                )
            available = request.vehicle_available[vehicle_id]
            if entry.status == STATUS_VEHICLE_UNAVAILABLE and available:
                raise ValueError(
                    f"vehicle {vehicle_id!r} is available in the request but marked "
                    "unavailable in the ETA matrix"
                )
            if entry.status != STATUS_VEHICLE_UNAVAILABLE and not available:
                raise ValueError(
                    f"vehicle {vehicle_id!r} is unavailable in the request but the "
                    "ETA matrix reports a travel time"
                )
            if entry.status == STATUS_AVAILABLE:
                travel_time = entry.travel_time_s
                if (
                    travel_time is None
                    or not math.isfinite(travel_time)
                    or travel_time < 0
                ):
                    raise ValueError(
                        f"ETA matrix pair ({vehicle_id!r}, {incident_id!r}) has an "
                        "invalid travel time"
                    )


def _require_single_assignment(constraints: ConstraintSet) -> None:
    if constraints.max_incidents_per_vehicle != 1:
        raise ValueError(
            "stage 3 supports exactly one active assignment per vehicle; "
            f"got max_incidents_per_vehicle={constraints.max_incidents_per_vehicle}"
        )


def _validate_assignment_ids(
    request: AllocationRequest, assignments: Sequence[Assignment]
) -> None:
    if isinstance(assignments, (str, bytes)) or not isinstance(assignments, Sequence):
        raise ValueError("assignments must be a sequence of Assignment objects")
    known_incidents = set(request.incident_locations)
    known_vehicles = set(request.vehicle_locations)
    for assignment in assignments:
        if not isinstance(assignment, Assignment):
            raise ValueError("assignments must contain Assignment objects")
        if assignment.incident_id not in known_incidents:
            raise ValueError(f"unknown incident {assignment.incident_id!r}")
        if assignment.vehicle_id not in known_vehicles:
            raise ValueError(f"unknown vehicle {assignment.vehicle_id!r}")


def check_constraints(
    request: AllocationRequest,
    assignments: Sequence[Assignment],
) -> tuple[bool, list[str]]:
    """Validate assignments against ``ConstraintSet``.

    Returns ``(is_valid, violations)`` so the simulation can report *why* a plan
    was rejected — the explainability requirement, not just a boolean.

    Only the interface contract is enforced in this milestone: unsupported
    fleet policy and assignments referencing unknown entities are rejected before
    the (still unimplemented) feasibility logic runs.
    """
    _require_single_assignment(request.constraints)
    _validate_assignment_ids(request, assignments)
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

    The request snapshot is validated first: a missing speed, a missing
    availability flag or an unsupported fleet policy is an error, never a
    default.
    """
    request.validate_for_allocation()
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
    if not isinstance(previous, AllocationResult):
        raise ValueError("previous must be an AllocationResult")
    _require_identifier("disturbance", disturbance)
    request.validate_for_allocation()
    raise NotImplementedError(
        "dynamic replanning is scheduled for stage 4; see docs/project_architecture.md"
    )
