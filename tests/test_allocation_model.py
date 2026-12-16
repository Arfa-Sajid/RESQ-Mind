"""Milestone 3.1: data-model, validation and result-semantics tests.

These tests cover the interface contract only. CSP search, GA operations and
dynamic replanning remain unimplemented stubs at this milestone.
"""

from __future__ import annotations

import math
import random
import unittest
from dataclasses import replace

from app.allocation import (
    AllocationRequest,
    AllocationResult,
    Assignment,
    CspConfig,
    ConstraintSet,
    GaConfig,
    ObjectiveWeights,
    RankingContext,
    allocate,
    check_constraints,
    ranking_score,
    replan,
    validate_eta_matrix,
)
from app.data_generator import (
    CAPABILITIES,
    INCIDENT_TYPES,
    VEHICLE_KINDS,
    generate_grid_network,
    generate_incidents,
)
from app.routing import (
    STATUS_AVAILABLE,
    STATUS_NO_ROUTE,
    STATUS_VEHICLE_UNAVAILABLE,
    EtaEntry,
    EtaMatrix,
    RoadNetwork,
)
from app.simulation import (
    INCIDENT_STATUSES,
    VEHICLE_STATUSES,
    Incident,
    SimulationConfig,
    SimulationEngine,
    Vehicle,
)

SPEED = 1.0 / 60.0


def make_context(incident_count: int = 2, total_severity_weight: int = 3) -> RankingContext:
    return RankingContext(
        incident_count=incident_count,
        total_severity_weight=total_severity_weight,
        constraints=ConstraintSet(),
        objective_weights=ObjectiveWeights(),
    )


def make_assignment(
    vehicle_id: str = "VEH-1",
    incident_id: str = "INC-1",
    travel_time_s: float = 100.0,
    rationale: str = "test rationale",
) -> Assignment:
    return Assignment(vehicle_id, incident_id, travel_time_s, rationale)


def valid_feasible() -> AllocationResult:
    return AllocationResult(
        assignments=[make_assignment(travel_time_s=210.0)],
        csp_status="feasible",
        full_coverage_status="possible",
        ranking_context=make_context(1, 2),
        assigned_severity_weight=2,
        response_term=210.0,
    )


def valid_partial() -> AllocationResult:
    return AllocationResult(
        assignments=[make_assignment()],
        unmet_incident_ids=["INC-2"],
        unmet_reasons={"INC-2": "no capability-compatible vehicle"},
        csp_status="partial",
        full_coverage_status="impossible",
        ranking_context=make_context(2, 3),
        assigned_severity_weight=2,
        response_term=100.0,
    )


def valid_infeasible() -> AllocationResult:
    return AllocationResult(
        unmet_incident_ids=["INC-1", "INC-2"],
        unmet_reasons={
            "INC-1": "empty domain",
            "INC-2": "empty domain",
        },
        csp_status="infeasible",
        full_coverage_status="impossible",
        ranking_context=make_context(2, 3),
        response_term=0.0,
    )


def valid_unknown_phase_a() -> AllocationResult:
    return AllocationResult(
        unmet_incident_ids=["INC-1", "INC-2"],
        unmet_reasons={
            "INC-1": "search budget exhausted",
            "INC-2": "search budget exhausted",
        },
        csp_status="unknown",
        full_coverage_status="unknown",
        ranking_context=make_context(2, 3),
        response_term=0.0,
        csp_nodes_explored=199_999,
        budget_exhausted_phase="full_coverage",
    )


def valid_unknown_phase_b() -> AllocationResult:
    return AllocationResult(
        assignments=[make_assignment()],
        unmet_incident_ids=["INC-2"],
        unmet_reasons={"INC-2": "partial optimality not proven"},
        csp_status="unknown",
        full_coverage_status="impossible",
        ranking_context=make_context(2, 3),
        assigned_severity_weight=2,
        response_term=100.0,
        csp_nodes_explored=200_000,
        budget_exhausted_phase="partial_optimisation",
    )


def make_request() -> AllocationRequest:
    return AllocationRequest(
        incident_locations={"INC-1": (0.0, 0.0), "INC-2": (1.0, 1.0)},
        incident_severity={"INC-1": 2, "INC-2": 1},
        incident_requirements={
            "INC-1": ("medical",),
            "INC-2": ("medical", "transport"),
        },
        vehicle_locations={"VEH-1": (0.0, 0.0), "VEH-2": (1.0, 0.0)},
        vehicle_capabilities={
            "VEH-1": ("medical", "transport"),
            "VEH-2": ("rescue", "extrication"),
        },
        network=RoadNetwork.from_records(generate_grid_network(rows=3, cols=3)),
        vehicle_speeds={"VEH-1": SPEED, "VEH-2": SPEED},
        vehicle_available={"VEH-1": True, "VEH-2": True},
    )


def available_entry(vehicle_id: str, incident_id: str, travel_time_s: float) -> EtaEntry:
    return EtaEntry(
        vehicle_id=vehicle_id,
        incident_id=incident_id,
        status=STATUS_AVAILABLE,
        travel_time_s=travel_time_s,
        distance_units=1.0,
        route=("N00", "N01"),
        reason="test",
    )


def unavailable_entry(vehicle_id: str, incident_id: str, status: str) -> EtaEntry:
    return EtaEntry(
        vehicle_id=vehicle_id,
        incident_id=incident_id,
        status=status,
        travel_time_s=None,
        distance_units=None,
        route=None,
        reason="test",
    )


def make_matrix(
    request: AllocationRequest,
    *,
    unavailable: frozenset[str] = frozenset(),
    no_route: frozenset[tuple[str, str]] = frozenset(),
    omit: frozenset[tuple[str, str]] = frozenset(),
    replace_key: tuple[str, str] | None = None,
) -> EtaMatrix:
    entries: dict[tuple[str, str], EtaEntry] = {}
    for vehicle_id in request.vehicle_locations:
        for incident_id in request.incident_locations:
            pair = (vehicle_id, incident_id)
            if vehicle_id in unavailable:
                entries[pair] = unavailable_entry(
                    vehicle_id, incident_id, STATUS_VEHICLE_UNAVAILABLE
                )
            elif pair in no_route:
                entries[pair] = unavailable_entry(vehicle_id, incident_id, STATUS_NO_ROUTE)
            else:
                entries[pair] = available_entry(vehicle_id, incident_id, 100.0)
    for pair in omit:
        entries.pop(pair, None)
    if replace_key is not None:
        original = next(iter(entries))
        entry = entries.pop(original)
        entries[replace_key] = entry
    return EtaMatrix(
        tuple(request.vehicle_locations),
        tuple(request.incident_locations),
        entries,
        route_searches=0,
    )


def valid_incident() -> Incident:
    return Incident(
        incident_id="INC-1",
        location=(0.0, 0.0),
        severity=3,
        required_units=1,
        time_reported_s=0.0,
        incident_type="medical_emergency",
        required_capabilities=("medical",),
    )


def valid_vehicle() -> Vehicle:
    return Vehicle(
        vehicle_id="VEH-1",
        kind="ambulance",
        capabilities=("medical", "transport"),
        location=(0.0, 0.0),
    )


class TestConfigValidation(unittest.TestCase):
    def test_constraint_set_rejects_non_finite_and_non_positive_bounds(self) -> None:
        for field_name in ("max_response_time_s", "max_shift_s"):
            for bad in (0, -1, math.inf, math.nan, "900", True):
                with self.subTest(field=field_name, bad=bad), self.assertRaises(ValueError):
                    ConstraintSet(**{field_name: bad})

    def test_constraint_set_rejects_unsupported_fleet_policy(self) -> None:
        for bad in (0, 1.5, True, "1"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                ConstraintSet(max_incidents_per_vehicle=bad)
        # Values above one remain constructible for compatibility; the
        # allocation boundary rejects them.
        supported = ConstraintSet(max_incidents_per_vehicle=2)
        self.assertEqual(supported.max_incidents_per_vehicle, 2)
        self.assertEqual(ConstraintSet().max_incidents_per_vehicle, 1)

    def test_capability_flag_must_be_a_real_bool(self) -> None:
        for bad in (1, 0, "yes", None):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                ConstraintSet(require_capability_match=bad)

    def test_objective_weights_are_finite_and_non_negative(self) -> None:
        self.assertEqual(ObjectiveWeights().worst_response_weight, 0.25)
        self.assertEqual(ObjectiveWeights(0.0).worst_response_weight, 0.0)
        for bad in (-0.1, math.inf, math.nan, True, "0.25"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                ObjectiveWeights(bad)

    def test_csp_budget_is_a_positive_integer(self) -> None:
        self.assertEqual(CspConfig().node_budget, 200_000)
        for bad in (0, -1, 1.5, True, "10"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                CspConfig(bad)

    def test_ga_defaults_are_documented_and_relationships_are_validated(self) -> None:
        config = GaConfig()
        self.assertEqual(
            (
                config.population_size,
                config.generations,
                config.tournament_size,
                config.elitism,
                config.crossover_rate,
                config.mutation_rate,
                config.no_improvement_patience,
                config.seed,
            ),
            (40, 50, 3, 2, 0.9, 0.1, None, 0),
        )
        bad_configs = (
            {"population_size": 1},
            {"generations": 0},
            {"tournament_size": 1},
            {"tournament_size": 41},
            {"elitism": -1},
            {"elitism": 40},
            {"crossover_rate": -0.1},
            {"crossover_rate": math.nan},
            {"mutation_rate": 1.1},
            {"mutation_rate": math.inf},
            {"no_improvement_patience": 0},
            {"no_improvement_patience": 1.5},
            {"seed": 1.5},
        )
        for kwargs in bad_configs:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                GaConfig(**kwargs)

    def test_ranking_context_rejects_inconsistent_totals(self) -> None:
        for count, total in ((-1, 0), (2, 1), (2, 11), (0, 1)):
            with self.subTest(count=count, total=total), self.assertRaises(ValueError):
                RankingContext(count, total, ConstraintSet(), ObjectiveWeights())
        with self.assertRaises(ValueError):
            RankingContext(1, 2, "not constraints", ObjectiveWeights())
        with self.assertRaises(ValueError):
            RankingContext(1, 2, ConstraintSet(), "not weights")

    def test_ranking_context_rejects_an_overflowing_response_bound(self) -> None:
        huge = 1e308
        with self.assertRaises(ValueError):
            RankingContext(
                1,
                1,
                ConstraintSet(max_response_time_s=huge),
                ObjectiveWeights(worst_response_weight=huge),
            )


class TestAssignmentAndRequestValidation(unittest.TestCase):
    def test_assignment_validates_identifiers_and_finite_non_negative_eta(self) -> None:
        self.assertEqual(make_assignment().travel_time_s, 100.0)
        bad_assignments = (
            {"vehicle_id": ""},
            {"incident_id": "  "},
            {"travel_time_s": -1.0},
            {"travel_time_s": math.inf},
            {"travel_time_s": math.nan},
            {"rationale": 7},
        )
        for kwargs in bad_assignments:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                make_assignment(**kwargs)

    def test_request_key_sets_must_agree(self) -> None:
        base = make_request()
        with self.assertRaises(ValueError):
            replace(base, incident_severity={"INC-1": 2})
        with self.assertRaises(ValueError):
            replace(base, incident_requirements={"INC-1": ("medical",)})
        with self.assertRaises(ValueError):
            replace(base, vehicle_capabilities={"VEH-1": ("medical",)})

    def test_request_validates_ids_severities_points_and_capabilities(self) -> None:
        base = make_request()
        bad_variants = (
            {"incident_locations": {"": (0.0, 0.0), "INC-2": (1.0, 1.0)}},
            {"incident_severity": {"INC-1": 0, "INC-2": 1}},
            {"incident_severity": {"INC-1": 6, "INC-2": 1}},
            {"incident_severity": {"INC-1": 2.5, "INC-2": 1}},
            {"incident_severity": {"INC-1": True, "INC-2": 1}},
            {"incident_locations": {"INC-1": [0.0, 0.0], "INC-2": (1.0, 1.0)}},
            {"incident_locations": {"INC-1": (math.nan, 0.0), "INC-2": (1.0, 1.0)}},
            {"incident_requirements": {"INC-1": "medical", "INC-2": ("medical",)}},
            {
                "incident_requirements": {
                    "INC-1": ("medical", "medical"),
                    "INC-2": ("medical",),
                }
            },
            {
                "incident_requirements": {
                    "INC-1": ("unknown",),
                    "INC-2": ("medical",),
                }
            },
            {"vehicle_capabilities": {"VEH-1": (), "VEH-2": ("rescue",)}},
        )
        for kwargs in bad_variants:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replace(base, **kwargs)

    def test_request_validates_speeds_availability_and_config_types(self) -> None:
        base = make_request()
        bad_variants = (
            {"vehicle_speeds": {"VEH-1": SPEED}},
            {"vehicle_speeds": {"VEH-1": 0.0, "VEH-2": SPEED}},
            {"vehicle_speeds": {"VEH-1": math.nan, "VEH-2": SPEED}},
            {"vehicle_available": {"VEH-1": True}},
            {"vehicle_available": {"VEH-1": "yes", "VEH-2": True}},
            {"network": "not a network"},
            {"constraints": "not constraints"},
            {"objective_weights": "not weights"},
            {"csp_config": "not csp config"},
            {"ga_config": "not ga config"},
        )
        for kwargs in bad_variants:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replace(base, **kwargs)

    def test_allocation_boundary_requires_a_complete_authoritative_snapshot(self) -> None:
        base = make_request()
        base.validate_for_allocation()
        unsupported = replace(
            base, constraints=ConstraintSet(max_incidents_per_vehicle=2)
        )
        for variant in (
            replace(base, vehicle_speeds=None),
            replace(base, vehicle_available=None),
            unsupported,
        ):
            with self.assertRaises(ValueError):
                variant.validate_for_allocation()

    def test_request_builds_a_ranking_context(self) -> None:
        context = make_request().ranking_context()
        self.assertEqual(context.incident_count, 2)
        self.assertEqual(context.total_severity_weight, 3)
        with self.assertRaises(AttributeError):
            context.total_severity_weight = 99  # type: ignore[misc]

    def test_algorithm_stubs_validate_before_raising(self) -> None:
        request = make_request()
        with self.assertRaises(NotImplementedError):
            check_constraints(request, [])
        with self.assertRaises(NotImplementedError):
            allocate(request)
        with self.assertRaises(NotImplementedError):
            replan(AllocationResult(), request, "new_incident:INC-3")
        with self.assertRaises(ValueError):
            check_constraints(
                replace(request, constraints=ConstraintSet(max_incidents_per_vehicle=2)),
                [],
            )
        with self.assertRaises(ValueError):
            check_constraints(request, [make_assignment("VEH-9", "INC-1")])
        with self.assertRaises(ValueError):
            allocate(replace(request, vehicle_speeds=None))
        with self.assertRaises(ValueError):
            replan("not a result", request, "breakdown:VEH-1")
        with self.assertRaises(ValueError):
            replan(AllocationResult(), request, "  ")


class TestAllocationResultInvariants(unittest.TestCase):
    def test_unrun_result_is_a_lifecycle_state_not_a_verdict(self) -> None:
        result = AllocationResult()
        self.assertIsNone(result.csp_status)
        self.assertFalse(result.feasible)
        self.assertFalse(result.coverage_optimality_proven)
        self.assertEqual(result.objective_score, math.inf)
        self.assertEqual(result.assigned_count, 0)

    def test_unrun_result_rejects_any_claimed_content(self) -> None:
        variants = (
            {"assignments": [make_assignment()]},
            {"unmet_incident_ids": ["INC-1"]},
            {"constraint_violations": ["bad plan"]},
            {"explanation": ["not yet computed"]},
            {"ranking_context": make_context(1, 2)},
            {"response_term": 0.0},
            {"assigned_severity_weight": 1},
            {"csp_nodes_explored": 1},
            {"budget_exhausted_phase": "full_coverage"},
            {"full_coverage_status": "possible"},
        )
        for kwargs in variants:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                AllocationResult(**kwargs)

    def test_all_four_proven_and_unknown_transitions_are_valid(self) -> None:
        for result in (
            valid_feasible(),
            valid_partial(),
            valid_infeasible(),
            valid_unknown_phase_a(),
            valid_unknown_phase_b(),
        ):
            self.assertTrue(math.isfinite(result.objective_score))
            self.assertEqual(
                result.objective_score,
                ranking_score(
                    incident_count=result.ranking_context.incident_count,
                    total_severity_weight=(
                        result.ranking_context.total_severity_weight
                    ),
                    assigned_count=result.assigned_count,
                    assigned_severity_weight=result.assigned_severity_weight,
                    response_term=result.response_term,
                    constraints=result.ranking_context.constraints,
                    weights=result.ranking_context.objective_weights,
                ),
            )

    def test_proof_property_names_and_status_mapping(self) -> None:
        self.assertTrue(valid_feasible().coverage_optimality_proven)
        self.assertTrue(valid_partial().coverage_optimality_proven)
        self.assertTrue(valid_infeasible().coverage_optimality_proven)
        self.assertFalse(valid_unknown_phase_a().coverage_optimality_proven)
        self.assertFalse(valid_unknown_phase_b().coverage_optimality_proven)
        self.assertEqual(
            valid_partial().optimality_proven,
            valid_partial().coverage_optimality_proven,
        )
        with self.assertRaises(AttributeError):
            valid_feasible().optimality_proven = False  # type: ignore[misc]

    def test_unknown_statuses_never_claim_coverage_possible(self) -> None:
        for result in (valid_unknown_phase_a(), valid_unknown_phase_b()):
            self.assertFalse(result.coverage_optimality_proven)
            self.assertNotEqual(result.full_coverage_status, "possible")

    def test_result_rejects_unknown_literal_values(self) -> None:
        base = valid_feasible()
        variants = (
            {"csp_status": "done"},
            {"full_coverage_status": "maybe"},
            {"budget_exhausted_phase": "ga"},
        )
        for kwargs in variants:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replace(base, **kwargs)

    def test_assignments_and_unmet_ids_cannot_contradict_each_other(self) -> None:
        base = valid_partial()
        variants = (
            {
                "assignments": [
                    make_assignment("VEH-1", "INC-1"),
                    make_assignment("VEH-1", "INC-2"),
                ],
                "assigned_severity_weight": 3,
            },
            {
                "assignments": [
                    make_assignment("VEH-1", "INC-1"),
                    make_assignment("VEH-2", "INC-1"),
                ],
                "assigned_severity_weight": 2,
            },
            {
                "unmet_incident_ids": ["INC-2", "INC-2"],
                "unmet_reasons": {"INC-2": "reason"},
            },
            {"unmet_reasons": {}},
            {"unmet_reasons": {"INC-9": "reason"}},
            {"unmet_reasons": {"INC-2": "  "}},
        )
        for kwargs in variants:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replace(base, **kwargs)
        with self.assertRaises(ValueError):
            replace(
                base,
                assignments=[make_assignment("VEH-1", "INC-2")],
                assigned_severity_weight=1,
                unmet_incident_ids=["INC-2"],
            )

    def test_severity_weight_and_response_term_are_bounded(self) -> None:
        base = valid_feasible()
        variants = (
            {"assigned_severity_weight": 0},
            {"assigned_severity_weight": 11},
            {"assigned_severity_weight": 3},
            {"response_term": math.inf},
            {"response_term": math.nan},
            {"response_term": 1126.0},
        )
        for kwargs in variants:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replace(base, **kwargs)
        with self.assertRaises(ValueError):
            replace(valid_infeasible(), response_term=10.0)

    def test_assigned_plus_unmet_must_equal_request_incident_count(self) -> None:
        with self.assertRaises(ValueError):
            replace(valid_partial(), ranking_context=make_context(3, 4))
        with self.assertRaises(ValueError):
            replace(
                valid_feasible(),
                unmet_incident_ids=["INC-9"],
                unmet_reasons={"INC-9": "reason"},
            )

    def test_feasible_result_must_match_total_severity_weight(self) -> None:
        result = valid_feasible()
        self.assertEqual(
            result.assigned_severity_weight,
            result.ranking_context.total_severity_weight,
        )
        with self.assertRaisesRegex(ValueError, "total severity weight"):
            replace(result, assigned_severity_weight=1)

    def test_partial_result_cannot_exceed_severity_available_to_assigned_incidents(
        self,
    ) -> None:
        result = valid_partial()
        self.assertEqual(result.assigned_severity_weight, 2)
        with self.assertRaisesRegex(ValueError, "unmet incidents"):
            replace(result, assigned_severity_weight=3)
        accepted = replace(result, assigned_severity_weight=1)
        self.assertEqual(accepted.assigned_severity_weight, 1)

    def test_existing_infeasible_and_unknown_results_remain_valid(self) -> None:
        infeasible = valid_infeasible()
        unknown_a = valid_unknown_phase_a()
        unknown_b = valid_unknown_phase_b()
        self.assertEqual(infeasible.csp_status, "infeasible")
        self.assertEqual(unknown_a.budget_exhausted_phase, "full_coverage")
        self.assertEqual(unknown_b.budget_exhausted_phase, "partial_optimisation")

    def test_constraint_violations_are_not_stored_in_results(self) -> None:
        base = valid_infeasible()
        with self.assertRaises(ValueError):
            replace(base, constraint_violations=["vehicle double-booked"])
        with self.assertRaises(ValueError):
            replace(base, constraint_violations=[""])

    def test_budget_phase_node_count_and_status_combinations(self) -> None:
        for factory in (
            lambda: replace(valid_unknown_phase_a(), budget_exhausted_phase="none"),
            lambda: replace(valid_unknown_phase_a(), full_coverage_status="impossible"),
            lambda: replace(valid_unknown_phase_b(), full_coverage_status="unknown"),
            lambda: replace(valid_unknown_phase_b(), full_coverage_status="possible"),
            lambda: replace(valid_unknown_phase_a(), csp_nodes_explored=0),
            lambda: replace(valid_unknown_phase_b(), csp_nodes_explored=0),
            lambda: replace(valid_feasible(), budget_exhausted_phase="full_coverage"),
            lambda: replace(valid_partial(), budget_exhausted_phase="partial_optimisation"),
        ):
            with self.assertRaises(ValueError):
                factory()

    def test_proven_statuses_may_report_completed_search_work(self) -> None:
        result = replace(valid_feasible(), csp_nodes_explored=123)
        self.assertEqual(result.csp_nodes_explored, 123)
        self.assertEqual(result.budget_exhausted_phase, "none")

    def test_status_specific_coverage_claims_are_enforced(self) -> None:
        for factory in (
            lambda: replace(valid_feasible(), full_coverage_status="unknown"),
            lambda: replace(valid_feasible(), unmet_incident_ids=["INC-9"]),
            lambda: replace(valid_partial(), full_coverage_status="possible"),
            lambda: replace(valid_partial(), assignments=[]),
            lambda: replace(valid_infeasible(), full_coverage_status="possible"),
            lambda: replace(valid_infeasible(), assignments=[make_assignment()]),
        ):
            with self.assertRaises(ValueError):
                factory()


class TestRankingScore(unittest.TestCase):
    def test_count_beats_weight_at_equal_total_unmet_weight(self) -> None:
        # Severities 1, 2 and 3: {s3} and {s1, s2} leave equal weight unmet,
        # but the two-incident plan must win regardless of its higher ETA.
        kwargs = {
            "incident_count": 3,
            "total_severity_weight": 6,
            "constraints": ConstraintSet(),
            "weights": ObjectiveWeights(),
        }
        one_incident = ranking_score(
            assigned_count=1,
            assigned_severity_weight=3,
            response_term=10.0,
            **kwargs,
        )
        two_incidents = ranking_score(
            assigned_count=2,
            assigned_severity_weight=3,
            response_term=1100.0,
            **kwargs,
        )
        self.assertLess(two_incidents, one_incident)

    def test_lower_response_breaks_equal_coverage_ties(self) -> None:
        kwargs = {
            "incident_count": 2,
            "total_severity_weight": 3,
            "assigned_count": 1,
            "assigned_severity_weight": 2,
            "constraints": ConstraintSet(),
            "weights": ObjectiveWeights(),
        }
        self.assertLess(
            ranking_score(response_term=100.0, **kwargs),
            ranking_score(response_term=200.0, **kwargs),
        )

    def test_one_severity_unit_beats_any_response_difference(self) -> None:
        kwargs = {
            "incident_count": 2,
            "total_severity_weight": 3,
            "assigned_count": 1,
            "constraints": ConstraintSet(),
            "weights": ObjectiveWeights(),
        }
        lighter = ranking_score(
            assigned_severity_weight=2, response_term=0.0, **kwargs
        )
        heavier = ranking_score(
            assigned_severity_weight=3, response_term=1100.0, **kwargs
        )
        self.assertLess(heavier, lighter)

    def test_ranking_score_rejects_inconsistent_inputs(self) -> None:
        base = {
            "incident_count": 2,
            "total_severity_weight": 3,
            "assigned_count": 1,
            "assigned_severity_weight": 2,
            "response_term": 100.0,
            "constraints": ConstraintSet(),
            "weights": ObjectiveWeights(),
        }
        variants = (
            {"incident_count": -1},
            {"incident_count": 1.5},
            {"assigned_count": 3},
            {"assigned_severity_weight": 0},
            {"assigned_severity_weight": 4},
            {"response_term": math.nan},
            {"response_term": -1.0},
            {"response_term": 1126.0},
        )
        for kwargs in variants:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                ranking_score(**(base | kwargs))

    def test_unscored_response_term_is_allowed_by_the_helper(self) -> None:
        score = ranking_score(
            incident_count=1,
            total_severity_weight=2,
            assigned_count=0,
            assigned_severity_weight=0,
            response_term=math.inf,
            constraints=ConstraintSet(),
            weights=ObjectiveWeights(),
        )
        self.assertEqual(score, math.inf)


class TestEtaMatrixAgreement(unittest.TestCase):
    def test_valid_matrix_is_accepted(self) -> None:
        validate_eta_matrix(make_request(), make_matrix(make_request()))

    def test_matrix_id_sets_must_match_the_request_exactly(self) -> None:
        request = make_request()
        bad_matrices = (
            EtaMatrix(
                ("VEH-1",),
                tuple(request.incident_locations),
                {},
                0,
            ),
            EtaMatrix(
                tuple(request.vehicle_locations) + ("VEH-9",),
                tuple(request.incident_locations),
                {},
                0,
            ),
            EtaMatrix(
                tuple(request.vehicle_locations),
                ("INC-1",),
                {},
                0,
            ),
            EtaMatrix(
                tuple(request.vehicle_locations),
                tuple(request.incident_locations) + ("INC-9",),
                {},
                0,
            ),
            EtaMatrix(
                ("VEH-1", "VEH-1"),
                tuple(request.incident_locations),
                {},
                0,
            ),
        )
        for matrix in bad_matrices:
            with self.subTest(matrix=matrix), self.assertRaises(ValueError):
                validate_eta_matrix(request, matrix)

    def test_missing_pairs_raise_value_error_not_key_error(self) -> None:
        request = make_request()
        with self.assertRaisesRegex(ValueError, "one per vehicle/incident pair"):
            validate_eta_matrix(
                request,
                make_matrix(request, omit=frozenset({("VEH-2", "INC-2")})),
            )
        with self.assertRaisesRegex(ValueError, "missing the pair"):
            validate_eta_matrix(
                request,
                make_matrix(request, replace_key=("VEH-9", "INC-2")),
            )

    def test_entry_ids_must_match_the_pair_they_are_stored_under(self) -> None:
        request = make_request()
        matrix = make_matrix(request)
        entry = replace(matrix.entry("VEH-1", "INC-1"), vehicle_id="VEH-9")
        entries = {
            pair: replace(entry) if pair == ("VEH-1", "INC-1") else matrix.entry(*pair)
            for pair in (
                (vehicle, incident)
                for vehicle in matrix.vehicle_ids
                for incident in matrix.incident_ids
            )
        }
        bad = EtaMatrix(matrix.vehicle_ids, matrix.incident_ids, entries, 0)
        with self.assertRaisesRegex(ValueError, "entry ids do not match"):
            validate_eta_matrix(request, bad)

    def test_availability_must_agree_in_both_directions(self) -> None:
        request = make_request()
        available_request = request
        unavailable_request = replace(
            request, vehicle_available={"VEH-1": True, "VEH-2": False}
        )
        with self.assertRaisesRegex(ValueError, "unavailable in the request"):
            validate_eta_matrix(
                unavailable_request,
                make_matrix(unavailable_request, unavailable=frozenset()),
            )
        with self.assertRaisesRegex(ValueError, "available in the request"):
            validate_eta_matrix(
                available_request,
                make_matrix(
                    available_request, unavailable=frozenset({"VEH-1"})
                ),
            )
        validate_eta_matrix(
            unavailable_request,
            make_matrix(unavailable_request, unavailable=frozenset({"VEH-2"})),
        )
        no_route_matrix = make_matrix(
            available_request,
            no_route=frozenset({("VEH-2", "INC-2")}),
        )
        validate_eta_matrix(available_request, no_route_matrix)

    def test_available_entries_must_have_finite_non_negative_etas(self) -> None:
        request = make_request()
        for bad_time in (-1.0, math.inf, math.nan):
            entry = available_entry("VEH-1", "INC-1", 100.0)
            bad_entry = replace(entry, travel_time_s=bad_time)
            matrix = make_matrix(request)
            entries = {
                pair: (
                    bad_entry
                    if pair == ("VEH-1", "INC-1")
                    else matrix.entry(*pair)
                )
                for pair in (
                    (vehicle, incident)
                    for vehicle in matrix.vehicle_ids
                    for incident in matrix.incident_ids
                )
            }
            rebuilt = EtaMatrix(matrix.vehicle_ids, matrix.incident_ids, entries, 0)
            with self.subTest(bad_time=bad_time), self.assertRaises(ValueError):
                validate_eta_matrix(request, rebuilt)

    def test_validation_requires_request_availability_flags(self) -> None:
        request = replace(make_request(), vehicle_available=None)
        with self.assertRaises(ValueError):
            validate_eta_matrix(request, make_matrix(make_request()))


class TestIncidentCapabilityModel(unittest.TestCase):
    def test_capability_vocabulary_is_derived_from_vehicle_archetypes(self) -> None:
        self.assertEqual(
            CAPABILITIES,
            frozenset(
                {
                    "medical",
                    "transport",
                    "fire_suppression",
                    "rescue",
                    "extrication",
                }
            ),
        )
        self.assertEqual(
            set(VEHICLE_KINDS),
            {"ambulance", "fire_engine", "rescue_unit"},
        )

    def test_every_incident_type_is_coverable_by_an_archetype(self) -> None:
        for type_name, requirements in INCIDENT_TYPES.items():
            with self.subTest(type_name=type_name):
                self.assertTrue(requirements)
                self.assertTrue(set(requirements) <= CAPABILITIES)
                self.assertTrue(
                    any(
                        set(requirements) <= set(capabilities)
                        for capabilities in VEHICLE_KINDS.values()
                    )
                )

    def test_generated_records_use_the_published_mappings(self) -> None:
        for seed in (1, 7, 42):
            for record in generate_incidents(8, seed=seed):
                self.assertIn(record["incident_type"], INCIDENT_TYPES)
                self.assertEqual(
                    record["required_capabilities"],
                    INCIDENT_TYPES[record["incident_type"]],
                )
        for vehicle in SimulationEngine.from_config(
            SimulationConfig(seed=42, vehicle_count=3)
        ).vehicles:
            self.assertEqual(
                vehicle.capabilities, tuple(VEHICLE_KINDS[vehicle.kind])
            )

    def test_incident_entity_validates_new_capability_fields(self) -> None:
        self.assertEqual(valid_incident().required_capabilities, ("medical",))
        bad_incidents = (
            {"incident_type": "unknown_type"},
            {"required_capabilities": ("fire_suppression",)},
            {"required_capabilities": ("medical", "medical")},
            {"required_capabilities": ("unknown",)},
            {"status": "dispatched"},
            {"severity": 0},
            {"severity": 6},
            {"severity": True},
            {"required_units": 0},
            {"required_units": 4},
            {"time_reported_s": -1.0},
            {"time_reported_s": math.nan},
            {"location": (math.inf, 0.0)},
        )
        for kwargs in bad_incidents:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replace(valid_incident(), **kwargs)
        self.assertEqual(INCIDENT_STATUSES, frozenset({"pending", "assigned", "resolved"}))

    def test_vehicle_entity_validates_kind_capabilities_and_status(self) -> None:
        self.assertTrue(valid_vehicle().is_available)
        bad_vehicles = (
            {"kind": "helicopter"},
            {"capabilities": ()},
            {"capabilities": ("medical", "medical")},
            {"capabilities": ("unknown",)},
            {"location": [0.0, 0.0]},
            {"speed_units_per_s": 0.0},
            {"speed_units_per_s": math.nan},
            {"status": "maintenance"},
        )
        for kwargs in bad_vehicles:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replace(valid_vehicle(), **kwargs)
        busy = replace(valid_vehicle(), status="busy")
        self.assertFalse(busy.is_available)
        self.assertIn("busy", VEHICLE_STATUSES)

    def test_simulation_config_rejects_non_finite_and_boolean_inputs(self) -> None:
        for kwargs in (
            {"seed": 1.5},
            {"incident_count": True},
            {"vehicle_count": True},
            {"duration_s": math.nan},
            {"duration_s": math.inf},
            {"replan_interval_s": math.nan},
            {"replan_interval_s": -1.0},
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                SimulationConfig(**kwargs)

    def test_engine_materialises_incident_types_from_generator_records(self) -> None:
        engine = SimulationEngine.from_config(
            SimulationConfig(seed=42, incident_count=4)
        )
        generated = generate_incidents(4, seed=42)
        for incident, record in zip(engine.incidents, generated, strict=True):
            self.assertEqual(incident.incident_type, record["incident_type"])
            self.assertEqual(
                incident.required_capabilities,
                tuple(record["required_capabilities"]),
            )


class TestSeed42Regression(unittest.TestCase):
    def test_documented_anchors_are_unchanged(self) -> None:
        records = generate_incidents(6, seed=42)
        expected = {
            "INC-001": ((0.25, 2.75), 1, 228.0),
            "INC-002": ((7.365, 6.767), 2, 558.0),
            "INC-006": ((4.492, 2.782), 2, 6.0),
        }
        for incident_id, anchor in expected.items():
            record = next(r for r in records if r["incident_id"] == incident_id)
            self.assertEqual(
                (record["location"], record["severity"], record["time_reported_s"]),
                anchor,
            )

    def test_type_draws_follow_the_historical_draw_order(self) -> None:
        rng = random.Random(42)
        historical = []
        for index in range(6):
            severity = rng.randint(1, 5)
            x = round(rng.uniform(0.0, 10.0), 3)
            y = round(rng.uniform(0.0, 10.0), 3)
            reported = float(rng.randint(0, 600))
            historical.append((f"INC-{index + 1:03d}", (x, y), severity, reported))
        records = generate_incidents(6, seed=42)
        for record, expected in zip(records, historical, strict=True):
            self.assertEqual(
                (
                    record["incident_id"],
                    record["location"],
                    record["severity"],
                    record["time_reported_s"],
                ),
                expected,
            )

    def test_generator_does_not_touch_global_random_state(self) -> None:
        random.seed(7)
        before = random.getstate()
        generate_incidents(5, seed=99)
        self.assertEqual(random.getstate(), before)


if __name__ == "__main__":
    unittest.main(verbosity=2)
