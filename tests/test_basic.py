"""Smoke tests for the package surface, data validity, and remaining stubs.

Stage-1 coverage is extended by ``tests/test_routing.py`` for stage-2 routing.

Run with the standard library only (no third-party packages required):

    python -m unittest discover -s tests -v

These tests are written as ``unittest.TestCase`` classes on purpose. pytest is
not installed in this environment yet, and the project must not assume a
dependency it cannot verify; pytest will collect these same classes unchanged
once it is added.
"""

from __future__ import annotations

import io
import math
import unittest
from contextlib import redirect_stderr, redirect_stdout

from app import DISCLAIMER, __stage__, __version__
from app.allocation import (
    AllocationRequest,
    AllocationResult,
    Assignment,
    ConstraintSet,
    ObjectiveWeights,
    RankingContext,
    allocate,
    check_constraints,
    replan,
)
from app.data_generator import (
    SEVERITY_MAX,
    SEVERITY_MIN,
    generate_grid_network,
    generate_incidents,
    generate_scenario,
    generate_vehicles,
)
from app.main import EXIT_NOT_IMPLEMENTED, EXIT_OK, main as cli_main
from app.routing import RoadNetwork, RoutePlan, a_star, euclidean_distance
from app.simulation import SimulationConfig, SimulationEngine


class TestPackageMetadata(unittest.TestCase):
    def test_version_is_a_string(self) -> None:
        self.assertRegex(__version__, r"^\d+\.\d+\.\d+$")

    def test_stage_is_declared(self) -> None:
        self.assertIn("routing", __stage__)
        self.assertIn("2", __stage__)

    def test_disclaimer_forbids_real_dispatch_use(self) -> None:
        self.assertIn("not", DISCLAIMER.lower())
        self.assertIn("educational", DISCLAIMER.lower())


class TestDataGenerator(unittest.TestCase):
    def test_seeded_generation_is_reproducible(self) -> None:
        first = generate_incidents(count=5, seed=123)
        second = generate_incidents(count=5, seed=123)
        self.assertEqual(first, second)

    def test_different_seeds_differ(self) -> None:
        self.assertNotEqual(
            generate_incidents(count=5, seed=1),
            generate_incidents(count=5, seed=2),
        )

    def test_incidents_respect_documented_ranges(self) -> None:
        for incident in generate_incidents(count=20, seed=99):
            self.assertGreaterEqual(incident["severity"], SEVERITY_MIN)
            self.assertLessEqual(incident["severity"], SEVERITY_MAX)
            self.assertGreaterEqual(incident["required_units"], 1)
            self.assertGreaterEqual(incident["time_reported_s"], 0.0)

    def test_incident_ids_are_unique(self) -> None:
        ids = [incident["incident_id"] for incident in generate_incidents(count=8)]
        self.assertEqual(len(ids), len(set(ids)))

    def test_vehicles_always_have_a_capability(self) -> None:
        for vehicle in generate_vehicles(count=7):
            self.assertTrue(vehicle["capabilities"])
            self.assertEqual(vehicle["status"], "available")

    def test_grid_network_is_bidirectional_and_connected(self) -> None:
        network = generate_grid_network(rows=3, cols=3)
        self.assertEqual(len(network["nodes"]), 9)
        directed = {(a, b) for a, b, _ in network["edges"]}
        for a, b in list(directed):
            self.assertIn((b, a), directed)

    def test_generators_reject_invalid_input(self) -> None:
        with self.assertRaises(ValueError):
            generate_incidents(count=-1)
        with self.assertRaises(ValueError):
            generate_vehicles(count=-1)
        with self.assertRaises(ValueError):
            generate_grid_network(rows=1, cols=1)
        with self.assertRaises(ValueError):
            generate_grid_network(spacing=0)

    def test_scenario_bundles_all_three_parts(self) -> None:
        scenario = generate_scenario(incident_count=3, vehicle_count=2)
        self.assertEqual(len(scenario["incidents"]), 3)
        self.assertEqual(len(scenario["vehicles"]), 2)
        self.assertGreater(len(scenario["network"]["nodes"]), 0)


class TestRouting(unittest.TestCase):
    def setUp(self) -> None:
        self.network = RoadNetwork.from_records(
            generate_grid_network(rows=2, cols=2, spacing=1.0, base_travel_time_s=60.0)
        )

    def test_euclidean_distance(self) -> None:
        self.assertAlmostEqual(euclidean_distance((0.0, 0.0), (3.0, 4.0)), 5.0)

    def test_network_shape(self) -> None:
        self.assertEqual(len(self.network), 4)
        # A 2x2 grid has 4 undirected edges -> 8 directed ones.
        self.assertEqual(self.network.edge_count, 8)

    def test_neighbours_and_travel_time(self) -> None:
        neighbours = self.network.neighbours("N00")
        self.assertTrue(neighbours)
        self.assertEqual(self.network.travel_time("N00", "N01"), 60.0)
        self.assertEqual(self.network.travel_time("N00", "N11"), math.inf)

    def test_nearest_node_snaps_to_closest_grid_point(self) -> None:
        self.assertEqual(self.network.nearest_node((0.1, 0.1)), "N00")
        self.assertEqual(self.network.nearest_node((0.9, 0.9)), "N11")

    def test_edges_must_reference_known_nodes(self) -> None:
        with self.assertRaises(ValueError):
            RoadNetwork(nodes={"A": (0.0, 0.0)}, edges=[("A", "MISSING", 10.0)])

    def test_edges_must_have_positive_cost(self) -> None:
        with self.assertRaises(ValueError):
            RoadNetwork(
                nodes={"A": (0.0, 0.0), "B": (1.0, 0.0)},
                edges=[("A", "B", 0.0)],
            )

    def test_a_star_routes_on_the_scaffold_network(self) -> None:
        route = a_star(self.network, "N00", "N11")
        self.assertEqual(route.path[0], "N00")
        self.assertEqual(route.path[-1], "N11")
        self.assertEqual(route.travel_time_s, 120.0)

    def test_route_plan_hop_count(self) -> None:
        self.assertEqual(RoutePlan(path=("A", "B", "C"), travel_time_s=120.0).hop_count, 2)


class TestAllocation(unittest.TestCase):
    def test_constraint_defaults_are_valid(self) -> None:
        constraints = ConstraintSet()
        self.assertGreater(constraints.max_response_time_s, 0)
        self.assertGreaterEqual(constraints.max_incidents_per_vehicle, 1)

    def test_constraint_validation_rejects_impossible_rules(self) -> None:
        with self.assertRaises(ValueError):
            ConstraintSet(max_response_time_s=0)
        with self.assertRaises(ValueError):
            ConstraintSet(max_incidents_per_vehicle=0)

    def test_result_is_infeasible_when_demand_is_unmet(self) -> None:
        context = RankingContext(
            incident_count=1,
            total_severity_weight=2,
            constraints=ConstraintSet(),
            objective_weights=ObjectiveWeights(),
        )
        result = AllocationResult(
            csp_status="infeasible",
            full_coverage_status="impossible",
            ranking_context=context,
            unmet_incident_ids=["INC-001"],
            unmet_reasons={"INC-001": "no eligible vehicle"},
            response_term=0.0,
        )
        self.assertFalse(result.feasible)
        self.assertEqual(result.assigned_count, 0)
        self.assertTrue(result.coverage_optimality_proven)

    def test_result_is_feasible_with_assignments(self) -> None:
        context = RankingContext(
            incident_count=1,
            total_severity_weight=2,
            constraints=ConstraintSet(),
            objective_weights=ObjectiveWeights(),
        )
        result = AllocationResult(
            assignments=[
                Assignment(
                    "VEH-001",
                    "INC-001",
                    travel_time_s=210.0,
                    rationale="test",
                )
            ],
            csp_status="feasible",
            full_coverage_status="possible",
            ranking_context=context,
            assigned_severity_weight=2,
            response_term=210.0,
        )
        self.assertTrue(result.feasible)
        self.assertEqual(result.assigned_count, 1)
        self.assertEqual(result.objective_score, 210.0)

    def test_request_validation_requires_matching_keys(self) -> None:
        network = RoadNetwork.from_records(generate_grid_network())
        with self.assertRaises(ValueError):
            AllocationRequest(
                incident_locations={"INC-1": (0.0, 0.0)},
                incident_severity={"INC-1": 3},
                incident_requirements={},
                vehicle_locations={"VEH-1": (0.0, 0.0)},
                vehicle_capabilities={"VEH-1": ("medical",)},
                network=network,
            )

    def test_algorithm_seams_are_declared_but_unimplemented(self) -> None:
        network = RoadNetwork.from_records(generate_grid_network(rows=3, cols=3))
        request = AllocationRequest(
            incident_locations={"INC-1": (0.0, 0.0)},
            incident_severity={"INC-1": 4},
            incident_requirements={"INC-1": ("medical",)},
            vehicle_locations={"VEH-1": (2.0, 2.0)},
            vehicle_capabilities={"VEH-1": ("medical", "transport")},
            network=network,
            vehicle_speeds={"VEH-1": 1.0 / 60.0},
            vehicle_available={"VEH-1": True},
        )
        with self.assertRaises(NotImplementedError):
            check_constraints(request, [])
        with self.assertRaises(NotImplementedError):
            allocate(request)
        with self.assertRaises(NotImplementedError):
            replan(AllocationResult(), request, "new_incident:INC-002")


class TestSimulationEngine(unittest.TestCase):
    def test_engine_loads_the_synthetic_scenario(self) -> None:
        engine = SimulationEngine.from_config(
            SimulationConfig(seed=5, incident_count=4, vehicle_count=3)
        )
        self.assertEqual(len(engine.incidents), 4)
        self.assertEqual(len(engine.vehicles), 3)
        self.assertGreater(len(engine.network), 0)
        self.assertEqual(engine.clock_s, 0.0)

    def test_loading_is_reproducible(self) -> None:
        config = SimulationConfig(seed=77, incident_count=5, vehicle_count=3)
        first = SimulationEngine.from_config(config).snapshot()
        second = SimulationEngine.from_config(config).snapshot()
        self.assertEqual(first, second)

    def test_snapshot_reports_consistent_counts(self) -> None:
        engine = SimulationEngine.from_config(SimulationConfig())
        snapshot = engine.snapshot()
        incidents = snapshot["incidents"]
        self.assertEqual(sum(incidents["by_severity"].values()), incidents["total"])
        vehicles = snapshot["vehicles"]
        self.assertEqual(sum(vehicles["by_kind"].values()), vehicles["total"])
        self.assertEqual(vehicles["available"], vehicles["total"])

    def test_vehicle_status_updates_are_tracked(self) -> None:
        engine = SimulationEngine.from_config(SimulationConfig(vehicle_count=1))
        vehicle_id = engine.vehicles[0].vehicle_id
        updated = engine.set_vehicle_status(vehicle_id, "en_route")
        self.assertEqual(updated.status, "en_route")
        self.assertEqual(engine.available_vehicles, [])
        self.assertEqual(len(engine.event_log), 1)
        with self.assertRaises(KeyError):
            engine.set_vehicle_status("VEH-999", "en_route")

    def test_config_validation(self) -> None:
        for kwargs in (
            {"vehicle_count": 0},
            {"incident_count": -1},
            {"duration_s": 0},
            {"replan_interval_s": 0},
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                SimulationConfig(**kwargs)

    def test_forward_simulation_is_declared_but_unimplemented(self) -> None:
        engine = SimulationEngine.from_config(SimulationConfig())
        with self.assertRaises(NotImplementedError):
            engine.tick()
        with self.assertRaises(NotImplementedError):
            engine.run()
        with self.assertRaises(NotImplementedError):
            engine.explain()


class TestCli(unittest.TestCase):
    def test_about_prints_a_summary_and_exits_zero(self) -> None:
        buffer = io.StringIO()
        with redirect_stdout(buffer):
            code = cli_main(["--about"])
        self.assertEqual(code, EXIT_OK)
        output = buffer.getvalue()
        self.assertIn("RESQ-MIND", output)
        self.assertIn("road network", output)
        self.assertIn("incidents", output)

    def test_demo_refuses_to_pretend_it_works(self) -> None:
        error = io.StringIO()
        with redirect_stderr(error), redirect_stdout(io.StringIO()):
            code = cli_main(["--demo"])
        self.assertEqual(code, EXIT_NOT_IMPLEMENTED)
        self.assertIn("not implemented", error.getvalue().lower())


if __name__ == "__main__":
    unittest.main(verbosity=2)
