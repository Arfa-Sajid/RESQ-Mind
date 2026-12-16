"""Stage 2 tests: A* routing, speed-scaled ETAs, and the ETA matrix.

Every graph used here is small enough to verify by hand; expected costs are
computed from the edge weights in the test, not read back from the implementation.

Run with the standard library only:

    python -m unittest discover -s tests -v
"""

from __future__ import annotations

import math
import random
import unittest

from app.allocation import ConstraintSet
from app.data_generator import (
    DEFAULT_SPEED_UNITS_PER_S,
    generate_grid_network,
    generate_vehicles,
)
from app.routing import (
    STATUS_AVAILABLE,
    STATUS_NO_ROUTE,
    STATUS_VEHICLE_UNAVAILABLE,
    EtaEntry,
    RoadNetwork,
    RoutePlan,
    a_star,
    build_eta_matrix,
    remaining_time_lower_bound,
    route_between_points,
    scale_travel_time,
    shortest_route,
)
from app.simulation import Incident, SimulationConfig, SimulationEngine, Vehicle

REFERENCE_SPEED = DEFAULT_SPEED_UNITS_PER_S
FASTER_SPEED = 2 * DEFAULT_SPEED_UNITS_PER_S
SLOWER_SPEED = 0.5 * DEFAULT_SPEED_UNITS_PER_S


def grid_2x2(edge_time_s: float = 60.0) -> RoadNetwork:
    """N00(0,0) N01(1,0) / N10(0,1) N11(1,1), all edges bidirectional."""
    return RoadNetwork.from_records(
        generate_grid_network(rows=2, cols=2, spacing=1.0, base_travel_time_s=edge_time_s)
    )


def hand_built_network() -> RoadNetwork:
    """A unique-shortest-path graph:

    S --10--> X --10--> G          (total 20, the optimum)
    S --20--> Y --20--> Z --20--> G (total 60, the detour)
    """
    return RoadNetwork(
        nodes={
            "S": (0.0, 0.0),
            "X": (1.0, 0.0),
            "G": (2.0, 0.0),
            "Y": (0.0, 1.0),
            "Z": (1.0, 1.0),
        },
        edges=[
            ("S", "X", 10.0),
            ("X", "G", 10.0),
            ("S", "Y", 20.0),
            ("Y", "Z", 20.0),
            ("Z", "G", 20.0),
        ],
    )


def make_vehicle(
    vehicle_id: str,
    location: tuple[float, float],
    speed: float = REFERENCE_SPEED,
    status: str = "available",
) -> Vehicle:
    return Vehicle(
        vehicle_id=vehicle_id,
        kind="ambulance",
        capabilities=("medical", "transport"),
        location=location,
        speed_units_per_s=speed,
        status=status,
    )


def make_incident(
    incident_id: str,
    location: tuple[float, float],
) -> Incident:
    return Incident(
        incident_id=incident_id,
        location=location,
        severity=3,
        required_units=1,
        time_reported_s=0.0,
        incident_type="medical_emergency",
        required_capabilities=("medical",),
    )


class TestKnownOptimalRoutes(unittest.TestCase):
    """Requirement 1 and 2: hand-checkable optima on 2x2 and 3x3 grids."""

    def test_2x2_grid_optimum(self) -> None:
        network = grid_2x2(edge_time_s=60.0)
        route = a_star(network, "N00", "N11")

        # Two hops of 60 s each; the straight-line distance is sqrt(2) but the
        # road distance along either 2-hop path is exactly 2 map units.
        self.assertEqual(route.travel_time_s, 120.0)
        self.assertEqual(route.distance_units, 2.0)
        self.assertEqual(route.hop_count, 2)
        self.assertIn(
            route.path,
            {("N00", "N01", "N11"), ("N00", "N10", "N11")},
        )

    def test_3x3_grid_optimum(self) -> None:
        network = RoadNetwork.from_records(
            generate_grid_network(rows=3, cols=3, spacing=1.0, base_travel_time_s=30.0)
        )
        # shortest_route reports baseline cost; this grid's reference speed is
        # 1/30 units/s, so four 1-unit hops cost 4 * 30 s.
        route = shortest_route(network, "N00", "N22")

        # Four hops (Manhattan distance 2 + 2), 30 s each.
        self.assertEqual(route.travel_time_s, 120.0)
        self.assertEqual(route.distance_units, 4.0)
        self.assertEqual(route.hop_count, 4)
        self.assertEqual(route.path[0], "N00")
        self.assertEqual(route.path[-1], "N22")

    def test_3x3_grid_interior_shortcut(self) -> None:
        network = RoadNetwork.from_records(generate_grid_network(rows=3, cols=3))
        # N01(1,0) -> N21(1,2): two hops straight down.
        route = a_star(network, "N01", "N21")
        self.assertEqual(route.travel_time_s, 120.0)
        self.assertEqual(route.hop_count, 2)

    def test_parallel_zero_cost_route_is_not_taken(self) -> None:
        # The direct A->C edge (100 s) is deliberately worse than A->B->C (20 s).
        network = RoadNetwork(
            nodes={"A": (0.0, 0.0), "B": (1.0, 0.0), "C": (2.0, 0.0)},
            edges=[("A", "B", 10.0), ("B", "C", 10.0), ("A", "C", 100.0)],
        )
        self.assertEqual(shortest_route(network, "A", "C").path, ("A", "B", "C"))
        self.assertEqual(a_star(network, "A", "C").travel_time_s, 20.0)


class TestNetworkValidation(unittest.TestCase):
    """D1/D4: malformed numeric inputs fail at construction, not mid-search."""

    def test_non_finite_edge_travel_times_are_rejected(self) -> None:
        for bad in (math.nan, math.inf, -math.inf):
            with self.subTest(travel_time_s=bad), self.assertRaises(ValueError):
                RoadNetwork(
                    nodes={"A": (0.0, 0.0), "B": (1.0, 0.0)},
                    edges=[("A", "B", bad)],
                )

    def test_non_positive_edge_travel_times_are_rejected(self) -> None:
        for bad in (0.0, -1.0):
            with self.subTest(travel_time_s=bad), self.assertRaises(ValueError):
                RoadNetwork(
                    nodes={"A": (0.0, 0.0), "B": (1.0, 0.0)},
                    edges=[("A", "B", bad)],
                )

    def test_non_finite_node_coordinates_are_rejected(self) -> None:
        for point in ((math.nan, 0.0), (0.0, math.inf), (-math.inf, 0.0)):
            with self.subTest(point=point), self.assertRaises(ValueError):
                RoadNetwork(nodes={"A": point, "B": (1.0, 0.0)}, edges=[])

    def test_malformed_node_position_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            RoadNetwork(nodes={"A": (0.0,)}, edges=[])

    def test_non_finite_reference_speed_is_rejected(self) -> None:
        for bad in (0.0, -1.0, math.nan, math.inf):
            with self.subTest(reference_speed=bad), self.assertRaises(ValueError):
                RoadNetwork(
                    nodes={"A": (0.0, 0.0)},
                    edges=[],
                    reference_speed_units_per_s=bad,
                )

    def test_duplicate_edges_are_rejected(self) -> None:
        with self.assertRaises(ValueError):
            RoadNetwork(
                nodes={"A": (0.0, 0.0), "B": (1.0, 0.0)},
                edges=[("A", "B", 10.0), ("A", "B", 5.0)],
            )

    def test_generators_reject_non_finite_parameters(self) -> None:
        for kwargs in (
            {"spacing": math.nan},
            {"spacing": math.inf},
            {"base_travel_time_s": math.nan},
            {"base_travel_time_s": math.inf},
        ):
            with self.subTest(**kwargs), self.assertRaises(ValueError):
                generate_grid_network(**kwargs)
        for bad in (math.nan, math.inf):
            with self.subTest(speed_units_per_s=bad), self.assertRaises(ValueError):
                generate_vehicles(speed_units_per_s=bad)

    def test_has_edge_on_unknown_source_is_false(self) -> None:
        network = grid_2x2()
        self.assertFalse(network.has_edge("MISSING", "N00"))
        with self.assertRaises(KeyError):
            network.travel_time("MISSING", "N00")


class TestHeterogeneousNodeIds(unittest.TestCase):
    """D2: heap tie-breaking must never compare node ids."""

    def test_equal_cost_tie_with_mixed_id_types(self) -> None:
        # At f = 20 the open set holds "B" and 2 simultaneously. Before the
        # counter fix this raised TypeError while comparing the two ids.
        network = RoadNetwork(
            nodes={0: (0.0, 0.0), "B": (1.0, 0.0), 2: (2.0, 0.0)},
            edges=[(0, "B", 10.0), ("B", 2, 10.0), (0, 2, 20.0)],
        )
        first = a_star(network, 0, 2)
        second = a_star(network, 0, 2)

        self.assertEqual(first, second)
        self.assertEqual(first.travel_time_s, 20.0)
        self.assertEqual(first.path[0], 0)
        self.assertEqual(first.path[-1], 2)
        for source, target in zip(first.path, first.path[1:]):
            self.assertTrue(network.has_edge(source, target))

    def test_unique_shortest_path_with_mixed_id_types(self) -> None:
        network = RoadNetwork(
            nodes={0: (0.0, 0.0), "B": (1.0, 0.0), 2: (2.0, 0.0)},
            edges=[(0, "B", 5.0), ("B", 2, 5.0), (0, 2, 20.0)],
        )
        route = a_star(network, 0, 2)
        self.assertEqual(route.path, (0, "B", 2))
        self.assertEqual(route.travel_time_s, 10.0)




    def test_unique_shortest_path_is_reconstructed_exactly(self) -> None:
        network = hand_built_network()
        route = shortest_route(network, "S", "G")
        self.assertEqual(route.path, ("S", "X", "G"))
        self.assertEqual(route.travel_time_s, 20.0)
        self.assertEqual(route.distance_units, 2.0)

    def test_every_consecutive_pair_is_a_real_directed_edge(self) -> None:
        network = RoadNetwork.from_records(generate_grid_network(rows=3, cols=3))
        for start in network.node_ids:
            for goal in network.node_ids:
                route = a_star(network, start, goal)
                self.assertEqual(route.path[0], start)
                self.assertEqual(route.path[-1], goal)
                for source, target in zip(route.path, route.path[1:]):
                    self.assertTrue(
                        network.has_edge(source, target),
                        f"{source}->{target} is not an edge of the network",
                    )
                total = sum(
                    network.travel_time(source, target)
                    for source, target in zip(route.path, route.path[1:])
                )
                self.assertAlmostEqual(route.travel_time_s, total)

    def test_path_has_no_repeated_nodes(self) -> None:
        network = hand_built_network()
        route = shortest_route(network, "S", "G")
        self.assertEqual(len(route.path), len(set(route.path)))

    def test_blocked_road_changes_the_optimal_route(self) -> None:
        before = hand_built_network()
        route_before = shortest_route(before, "S", "G")
        self.assertEqual(route_before.path, ("S", "X", "G"))
        self.assertEqual(route_before.travel_time_s, 20.0)

        # The S->X road is closed: rebuild the same scenario without that edge.
        blocked = RoadNetwork(
            nodes={
                "S": (0.0, 0.0),
                "X": (1.0, 0.0),
                "G": (2.0, 0.0),
                "Y": (0.0, 1.0),
                "Z": (1.0, 1.0),
            },
            edges=[
                ("X", "G", 10.0),
                ("S", "Y", 20.0),
                ("Y", "Z", 20.0),
                ("Z", "G", 20.0),
            ],
        )
        route_after = shortest_route(blocked, "S", "G")
        self.assertEqual(route_after.path, ("S", "Y", "Z", "G"))
        self.assertEqual(route_after.travel_time_s, 60.0)
        self.assertNotEqual(route_before.path, route_after.path)

    def test_directed_edges_are_respected(self) -> None:
        network = RoadNetwork(
            nodes={"A": (0.0, 0.0), "B": (1.0, 0.0)},
            edges=[("A", "B", 5.0)],
        )
        self.assertEqual(shortest_route(network, "A", "B").travel_time_s, 5.0)
        with self.assertRaises(LookupError):
            shortest_route(network, "B", "A")

    def test_start_equals_goal(self) -> None:
        network = grid_2x2()
        route = a_star(network, "N11", "N11")
        self.assertEqual(route.path, ("N11",))
        self.assertEqual(route.travel_time_s, 0.0)
        self.assertEqual(route.distance_units, 0.0)
        self.assertEqual(route.hop_count, 0)

    def test_unknown_nodes_raise_value_error(self) -> None:
        network = grid_2x2()
        with self.assertRaises(ValueError):
            a_star(network, "NOPE", "N00")
        with self.assertRaises(ValueError):
            a_star(network, "N00", "NOPE")


class TestUnreachableDestinations(unittest.TestCase):
    """Requirement 6."""

    def test_disconnected_node_raises_lookup_error(self) -> None:
        network = RoadNetwork(
            nodes={"A": (0.0, 0.0), "B": (1.0, 0.0), "ISLAND": (9.0, 9.0)},
            edges=[("A", "B", 10.0), ("B", "A", 10.0)],
        )
        with self.assertRaises(LookupError):
            a_star(network, "A", "ISLAND")
        with self.assertRaises(LookupError):
            a_star(network, "ISLAND", "A")

    def test_point_wrapper_reports_unreachable(self) -> None:
        network = RoadNetwork(
            nodes={"A": (0.0, 0.0), "B": (1.0, 0.0), "ISLAND": (9.0, 9.0)},
            edges=[("A", "B", 10.0), ("B", "A", 10.0)],
        )
        self.assertEqual(route_between_points(network, (0.0, 0.0), (1.0, 0.0)).path, ("A", "B"))
        with self.assertRaises(LookupError):
            route_between_points(network, (0.0, 0.0), (9.0, 9.0))


class TestVehicleSpeeds(unittest.TestCase):
    """Requirement 8: the same route, correctly re-timed for each vehicle speed."""

    def test_speed_scales_time_but_not_distance(self) -> None:
        network = grid_2x2(edge_time_s=60.0)

        reference = a_star(network, "N00", "N11", REFERENCE_SPEED)
        faster = a_star(network, "N00", "N11", FASTER_SPEED)
        slower = a_star(network, "N00", "N11", SLOWER_SPEED)

        self.assertEqual(reference.travel_time_s, 120.0)
        self.assertEqual(faster.travel_time_s, 60.0)
        self.assertEqual(slower.travel_time_s, 240.0)

        # Geometry is speed-independent: only the clock changes.
        self.assertEqual(reference.distance_units, faster.distance_units)
        self.assertEqual(reference.distance_units, slower.distance_units)
        self.assertEqual(reference.path, faster.path)
        self.assertEqual(reference.path, slower.path)

        # On a uniform generated grid, ETA agrees with distance and speed.
        self.assertAlmostEqual(
            reference.travel_time_s, reference.distance_units / REFERENCE_SPEED
        )
        self.assertAlmostEqual(faster.travel_time_s, faster.distance_units / FASTER_SPEED)
        self.assertAlmostEqual(slower.travel_time_s, slower.distance_units / SLOWER_SPEED)

    def test_scale_travel_time_is_a_pure_conversion(self) -> None:
        self.assertAlmostEqual(scale_travel_time(120.0, REFERENCE_SPEED), 120.0)
        self.assertAlmostEqual(scale_travel_time(120.0, FASTER_SPEED), 60.0)
        self.assertAlmostEqual(scale_travel_time(120.0, SLOWER_SPEED), 240.0)

    def test_non_positive_or_non_finite_speed_is_rejected(self) -> None:
        network = grid_2x2()
        for bad_speed in (0.0, -1.0, math.inf, math.nan):
            with self.subTest(speed=bad_speed), self.assertRaises(ValueError):
                a_star(network, "N00", "N11", bad_speed)
            with self.subTest(speed=bad_speed), self.assertRaises(ValueError):
                scale_travel_time(60.0, bad_speed)

    def test_extreme_speed_that_overflows_eta_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            scale_travel_time(60.0, 5e-324)

    def test_vehicle_entity_rejects_invalid_speed(self) -> None:
        with self.assertRaises(ValueError):
            make_vehicle("VEH-X", (0.0, 0.0), speed=0.0)

    def test_route_plan_defaults_keep_distance_and_time_separate(self) -> None:
        plan = RoutePlan(path=("A", "B"), travel_time_s=42.0)
        self.assertEqual(plan.travel_time_s, 42.0)
        self.assertEqual(plan.distance_units, 0.0)


class TestReferenceSpeedConsistency(unittest.TestCase):
    """D3: ETAs use the network's reference speed, not a global assumption."""

    def test_default_grid_uses_the_map_reference_speed(self) -> None:
        network = RoadNetwork.from_records(generate_grid_network(rows=2, cols=2))
        self.assertEqual(
            network.reference_speed_units_per_s, DEFAULT_SPEED_UNITS_PER_S
        )
        route = a_star(network, "N00", "N11", DEFAULT_SPEED_UNITS_PER_S)
        self.assertEqual(route.travel_time_s, 120.0)
        self.assertAlmostEqual(
            route.travel_time_s, route.distance_units / DEFAULT_SPEED_UNITS_PER_S
        )

    def test_non_default_grid_eta_matches_declared_speed(self) -> None:
        record = generate_grid_network(
            rows=2, cols=2, spacing=1.0, base_travel_time_s=30.0
        )
        network = RoadNetwork.from_records(record)
        self.assertAlmostEqual(network.reference_speed_units_per_s, 1.0 / 30.0)

        # Baseline is still 30 s per 1-unit hop.
        baseline = shortest_route(network, "N00", "N11")
        self.assertEqual(baseline.travel_time_s, 60.0)

        # A vehicle at the network reference speed reproduces the baseline.
        at_reference = a_star(
            network, "N00", "N11", network.reference_speed_units_per_s
        )
        self.assertEqual(at_reference.travel_time_s, baseline.travel_time_s)

        # A vehicle at the global default speed is half as fast as this grid's
        # reference, so its ETA is twice the baseline — and equals d / v.
        at_default = a_star(network, "N00", "N11", DEFAULT_SPEED_UNITS_PER_S)
        self.assertEqual(at_default.travel_time_s, 120.0)
        self.assertAlmostEqual(
            at_default.travel_time_s, at_default.distance_units / DEFAULT_SPEED_UNITS_PER_S
        )

    def test_scale_travel_time_accepts_a_network_reference(self) -> None:
        self.assertAlmostEqual(
            scale_travel_time(60.0, DEFAULT_SPEED_UNITS_PER_S, 1.0 / 30.0), 120.0
        )

    def test_matrix_eta_matches_distance_and_speed_on_non_default_grid(self) -> None:
        network = RoadNetwork.from_records(
            generate_grid_network(rows=2, cols=2, base_travel_time_s=30.0)
        )
        vehicles = [
            make_vehicle("VEH-REF", (0.0, 0.0)),
            make_vehicle("VEH-FAST", (0.0, 0.0), speed=FASTER_SPEED),
        ]
        incidents = [make_incident("INC-001", (1.0, 1.0))]
        matrix = build_eta_matrix(network, vehicles, incidents)

        expected_speeds = {
            "VEH-REF": DEFAULT_SPEED_UNITS_PER_S,
            "VEH-FAST": FASTER_SPEED,
        }
        for vehicle_id, speed in expected_speeds.items():
            entry = matrix.entry(vehicle_id, "INC-001")
            self.assertIsNotNone(entry.travel_time_s)
            self.assertIsNotNone(entry.distance_units)
            self.assertAlmostEqual(
                entry.travel_time_s, entry.distance_units / speed  # type: ignore[operator]
            )


class TestHeuristic(unittest.TestCase):
    """Requirement 12: admissibility and consistency, checked numerically."""

    def assert_heuristic_is_sound(self, network: RoadNetwork) -> None:
        goals = network.node_ids
        for goal in goals:
            self.assertEqual(remaining_time_lower_bound(network, goal, goal), 0.0)
            for node in goals:
                estimate = remaining_time_lower_bound(network, node, goal)
                self.assertGreaterEqual(estimate, 0.0)
                try:
                    actual = shortest_route(network, node, goal).travel_time_s
                except LookupError:
                    continue
                # Admissible: never overestimates the true remaining cost.
                self.assertLessEqual(estimate, actual + 1e-9)
                # Consistent: h(n) <= cost(n->m) + h(m) for every outgoing edge.
                for edge in network.neighbours(node):
                    self.assertLessEqual(
                        estimate,
                        edge.travel_time_s
                        + remaining_time_lower_bound(network, edge.target, goal)
                        + 1e-9,
                    )

    def test_admissible_on_2x2_grid(self) -> None:
        self.assert_heuristic_is_sound(grid_2x2())

    def test_admissible_on_3x3_grid(self) -> None:
        self.assert_heuristic_is_sound(
            RoadNetwork.from_records(generate_grid_network(rows=3, cols=3))
        )

    def test_admissible_on_irregular_hand_built_graph(self) -> None:
        # B is a very fast road (10 units in 1 s): a fixed-speed heuristic would
        # overestimate here, so the bound must be derived from the graph.
        network = RoadNetwork(
            nodes={"A": (0.0, 0.0), "B": (10.0, 0.0), "C": (6.0, 8.0)},
            edges=[
                ("A", "B", 1.0),
                ("B", "C", 100.0),
                ("A", "C", 90.0),
                ("C", "A", 90.0),
            ],
        )
        self.assert_heuristic_is_sound(network)

    def test_admissible_on_asymmetric_network(self) -> None:
        network = RoadNetwork(
            nodes={"A": (0.0, 0.0), "B": (3.0, 0.0), "C": (3.0, 4.0)},
            edges=[
                ("A", "B", 7.0),
                ("B", "C", 11.0),
                ("A", "C", 50.0),
                ("C", "B", 3.0),
            ],
        )
        self.assert_heuristic_is_sound(network)

    def test_unknown_node_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            remaining_time_lower_bound(grid_2x2(), "MISSING", "N00")


class TestEtaMatrix(unittest.TestCase):
    """Requirements 9, 10 and 11, plus the per-round route cache."""

    def setUp(self) -> None:
        self.network = grid_2x2(edge_time_s=60.0)

    def test_dimensions_and_values(self) -> None:
        vehicles = [
            make_vehicle("VEH-001", (0.0, 0.0)),
            make_vehicle("VEH-002", (1.0, 0.0)),
        ]
        incidents = [
            make_incident("INC-001", (0.0, 0.0)),
            make_incident("INC-002", (1.0, 1.0)),
        ]
        matrix = build_eta_matrix(self.network, vehicles, incidents)

        self.assertEqual(matrix.vehicle_ids, ("VEH-001", "VEH-002"))
        self.assertEqual(matrix.incident_ids, ("INC-001", "INC-002"))
        self.assertEqual(len(matrix), 4)
        self.assertEqual(len(matrix.vehicle_ids) * len(matrix.incident_ids), 4)

        # VEH-001 starts on top of INC-001: zero seconds, zero distance.
        self.assertEqual(matrix.travel_time("VEH-001", "INC-001"), 0.0)
        self.assertEqual(matrix.entry("VEH-001", "INC-001").distance_units, 0.0)

        # VEH-001 at N00 to INC-002 at N11: two 60 s hops.
        self.assertEqual(matrix.travel_time("VEH-001", "INC-002"), 120.0)
        self.assertEqual(matrix.entry("VEH-001", "INC-002").distance_units, 2.0)

        # VEH-002 at N01 to INC-002 at N11: one 60 s hop.
        self.assertEqual(matrix.travel_time("VEH-002", "INC-002"), 60.0)
        self.assertEqual(matrix.entry("VEH-002", "INC-002").distance_units, 1.0)

        for entry in matrix:
            self.assertEqual(entry.status, STATUS_AVAILABLE)
            self.assertIsNotNone(entry.travel_time_s)
            self.assertIsNotNone(entry.route)
            self.assertTrue(entry.reason)

    def test_different_vehicle_speeds_give_different_etas(self) -> None:
        vehicles = [
            make_vehicle("VEH-FAST", (0.0, 0.0), speed=FASTER_SPEED),
            make_vehicle("VEH-SLOW", (0.0, 0.0), speed=SLOWER_SPEED),
        ]
        incidents = [make_incident("INC-001", (1.0, 1.0))]
        matrix = build_eta_matrix(self.network, vehicles, incidents)

        self.assertEqual(matrix.travel_time("VEH-FAST", "INC-001"), 60.0)
        self.assertEqual(matrix.travel_time("VEH-SLOW", "INC-001"), 240.0)
        # Same geometry for both vehicles.
        self.assertEqual(
            matrix.entry("VEH-FAST", "INC-001").distance_units,
            matrix.entry("VEH-SLOW", "INC-001").distance_units,
        )

    def test_unavailable_vehicle_is_flagged_not_given_a_fake_eta(self) -> None:
        vehicles = [
            make_vehicle("VEH-001", (0.0, 0.0)),
            make_vehicle("VEH-002", (0.0, 0.0), status="busy"),
        ]
        incidents = [make_incident("INC-001", (1.0, 1.0))]
        matrix = build_eta_matrix(self.network, vehicles, incidents)

        busy = matrix.entry("VEH-002", "INC-001")
        self.assertEqual(busy.status, STATUS_VEHICLE_UNAVAILABLE)
        self.assertIsNone(busy.travel_time_s)
        self.assertIsNone(busy.distance_units)
        self.assertIsNone(busy.route)
        self.assertEqual(
            matrix.pairs_with_status(STATUS_VEHICLE_UNAVAILABLE),
            (("VEH-002", "INC-001"),),
        )
        self.assertEqual(matrix.pairs_with_status(STATUS_AVAILABLE), (("VEH-001", "INC-001"),))

    def test_unreachable_incident_is_flagged_not_given_a_fake_eta(self) -> None:
        network = RoadNetwork(
            nodes={
                "A": (0.0, 0.0),
                "B": (1.0, 0.0),
                "ISLAND": (9.0, 9.0),
            },
            edges=[("A", "B", 10.0), ("B", "A", 10.0)],
        )
        vehicles = [make_vehicle("VEH-001", (0.0, 0.0))]
        incidents = [
            make_incident("INC-NEAR", (1.0, 0.0)),
            make_incident("INC-FAR", (9.0, 9.0)),
        ]
        matrix = build_eta_matrix(network, vehicles, incidents)

        self.assertEqual(matrix.travel_time("VEH-001", "INC-NEAR"), 10.0)
        unreachable = matrix.entry("VEH-001", "INC-FAR")
        self.assertEqual(unreachable.status, STATUS_NO_ROUTE)
        self.assertIsNone(unreachable.travel_time_s)
        self.assertIsNone(unreachable.route)
        self.assertIn("no directed route", unreachable.reason)

    def test_repeated_routes_are_searched_once(self) -> None:
        # Two vehicles on the same node, three distinct incident nodes.
        vehicles = [
            make_vehicle("VEH-001", (0.0, 0.0)),
            make_vehicle("VEH-002", (0.0, 0.0)),
        ]
        incidents = [
            make_incident("INC-001", (1.0, 0.0)),
            make_incident("INC-002", (0.0, 1.0)),
            make_incident("INC-003", (1.0, 1.0)),
        ]
        matrix = build_eta_matrix(self.network, vehicles, incidents)

        self.assertEqual(len(matrix), 6)
        self.assertEqual(matrix.route_searches, 3)

    def test_unavailable_vehicles_cost_no_searches(self) -> None:
        vehicles = [make_vehicle("VEH-001", (0.0, 0.0), status="offline")]
        incidents = [make_incident("INC-001", (1.0, 1.0))]
        matrix = build_eta_matrix(self.network, vehicles, incidents)
        self.assertEqual(matrix.route_searches, 0)
        self.assertEqual(len(matrix), 1)
        with self.assertRaises(KeyError):
            matrix.travel_time("VEH-001", "INC-UNKNOWN")

    def test_matrix_is_deterministic(self) -> None:
        vehicles = [
            make_vehicle("VEH-001", (0.2, 0.9)),
            make_vehicle("VEH-002", (0.8, 0.1), speed=SLOWER_SPEED),
        ]
        incidents = [
            make_incident("INC-001", (0.1, 0.2)),
            make_incident("INC-002", (0.9, 0.8)),
        ]
        first = build_eta_matrix(self.network, vehicles, incidents)
        second = build_eta_matrix(self.network, vehicles, incidents)
        self.assertEqual(first.to_dict(), second.to_dict())

    def test_rebuilding_reflects_a_changed_network(self) -> None:
        vehicles = [make_vehicle("VEH-001", (0.0, 0.0))]
        incidents = [make_incident("INC-001", (2.0, 0.0))]

        nodes = {"V0": (0.0, 0.0), "V1": (1.0, 0.0), "V2": (2.0, 0.0)}
        open_network = RoadNetwork(
            nodes=nodes,
            edges=[
                ("V0", "V1", 60.0),
                ("V1", "V2", 60.0),
                ("V0", "V2", 300.0),
                ("V2", "V0", 300.0),
            ],
        )
        before = build_eta_matrix(open_network, vehicles, incidents)
        self.assertEqual(before.travel_time("VEH-001", "INC-001"), 120.0)
        self.assertEqual(before.entry("VEH-001", "INC-001").route, ("V0", "V1", "V2"))

        # Same scenario, V0->V1 closed: a fresh matrix must not reuse the old ETA.
        blocked = RoadNetwork(
            nodes=nodes,
            edges=[
                ("V1", "V2", 60.0),
                ("V0", "V2", 300.0),
                ("V2", "V0", 300.0),
            ],
        )
        after = build_eta_matrix(blocked, vehicles, incidents)
        self.assertEqual(after.travel_time("VEH-001", "INC-001"), 300.0)
        self.assertEqual(after.entry("VEH-001", "INC-001").route, ("V0", "V2"))

    def test_empty_inputs_produce_an_empty_matrix(self) -> None:
        matrix = build_eta_matrix(self.network, [], [])
        self.assertEqual(len(matrix), 0)
        self.assertEqual(matrix.route_searches, 0)
        self.assertEqual(matrix.vehicle_ids, ())
        self.assertEqual(matrix.incident_ids, ())

    def test_duplicate_ids_are_rejected(self) -> None:
        vehicles = [
            make_vehicle("VEH-DUP", (0.0, 0.0)),
            make_vehicle("VEH-DUP", (0.0, 0.0)),
        ]
        with self.assertRaises(ValueError):
            build_eta_matrix(self.network, vehicles, [])

        incidents = [
            make_incident("INC-DUP", (0.0, 0.0)),
            make_incident("INC-DUP", (0.0, 0.0)),
        ]
        with self.assertRaises(ValueError):
            build_eta_matrix(self.network, [], incidents)

    def test_matrix_serialises_to_plain_data(self) -> None:
        vehicles = [make_vehicle("VEH-001", (0.0, 0.0))]
        incidents = [make_incident("INC-001", (1.0, 1.0))]
        data = build_eta_matrix(self.network, vehicles, incidents).to_dict()

        self.assertEqual(data["vehicles"], ["VEH-001"])
        self.assertEqual(data["incidents"], ["INC-001"])
        self.assertEqual(data["route_searches"], 1)
        entry = data["entries"][0]
        self.assertEqual(
            set(entry),
            {
                "vehicle_id",
                "incident_id",
                "status",
                "travel_time_s",
                "distance_units",
                "route",
                "reason",
            },
        )
        self.assertEqual(entry["status"], STATUS_AVAILABLE)
        self.assertEqual(entry["travel_time_s"], 120.0)


class TestEtaEntryInvariants(unittest.TestCase):
    """D5: an entry's status and its optional fields must agree."""

    @staticmethod
    def entry(**overrides: object) -> EtaEntry:
        values: dict[str, object] = {
            "vehicle_id": "VEH-001",
            "incident_id": "INC-001",
            "status": STATUS_AVAILABLE,
            "travel_time_s": 12.0,
            "distance_units": 1.0,
            "route": ("A", "B"),
            "reason": "test",
        }
        values.update(overrides)
        return EtaEntry(**values)  # type: ignore[arg-type]

    def test_available_entry_requires_time_distance_and_route(self) -> None:
        for field in ("travel_time_s", "distance_units", "route"):
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.entry(**{field: None})

    def test_unavailable_entries_forbid_time_distance_and_route(self) -> None:
        for status in (STATUS_NO_ROUTE, STATUS_VEHICLE_UNAVAILABLE):
            for field in ("travel_time_s", "distance_units", "route"):
                with self.subTest(status=status, field=field), self.assertRaises(ValueError):
                    self.entry(status=status, **{field: 1.0 if field != "route" else ("A",)})

    def test_unknown_status_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            self.entry(status="invented")

    def test_valid_entries_are_accepted(self) -> None:
        self.assertEqual(self.entry().status, STATUS_AVAILABLE)
        self.assertEqual(
            self.entry(
                status=STATUS_NO_ROUTE,
                travel_time_s=None,
                distance_units=None,
                route=None,
            ).status,
            STATUS_NO_ROUTE,
        )


class TestOptimalityAgainstReference(unittest.TestCase):
    """Cross-check A* against an independent, heuristic-free shortest-path search.

    Hand-checked cases prove specific answers; this proves the *general* claim on
    several graphs, including a seeded random one, by comparing every pair.
    """

    @staticmethod
    def reference_shortest_times(
        network: RoadNetwork, start: str
    ) -> dict[str, float]:
        """Plain Dijkstra with no heuristic and no early exit (test oracle)."""
        distances = {node: math.inf for node in network.node_ids}
        distances[start] = 0.0
        unvisited = set(network.node_ids)
        while unvisited:
            current = min(unvisited, key=lambda node: distances[node])
            if math.isinf(distances[current]):
                break
            unvisited.remove(current)
            for edge in network.neighbours(current):
                candidate = distances[current] + edge.travel_time_s
                if candidate < distances[edge.target]:
                    distances[edge.target] = candidate
        return distances

    def assert_matches_reference(self, network: RoadNetwork) -> None:
        for start in network.node_ids:
            expected = self.reference_shortest_times(network, start)
            for goal in network.node_ids:
                with self.subTest(start=start, goal=goal):
                    if math.isinf(expected[goal]):
                        with self.assertRaises(LookupError):
                            shortest_route(network, start, goal)
                        continue
                    route = shortest_route(network, start, goal)
                    self.assertAlmostEqual(route.travel_time_s, expected[goal], places=9)
                    self.assertEqual(route.distance_units, network.path_distance(route.path))

    def test_matches_reference_on_grid(self) -> None:
        self.assert_matches_reference(
            RoadNetwork.from_records(generate_grid_network(rows=3, cols=3))
        )

    def test_matches_reference_on_irregular_graph(self) -> None:
        self.assert_matches_reference(hand_built_network())

    def test_matches_reference_on_seeded_random_graph(self) -> None:
        rng = random.Random(2024)
        nodes = {f"R{index}": (float(index % 4), float(index // 4)) for index in range(8)}
        edges = []
        for source in nodes:
            for target in nodes:
                if source != target and rng.random() < 0.25:
                    edges.append((source, target, float(rng.randint(5, 120))))
        network = RoadNetwork(nodes=nodes, edges=edges)
        self.assert_matches_reference(network)


class TestScenarioIntegration(unittest.TestCase):
    """The matrix must work on the real generated scenario, not just fixtures."""

    def test_matrix_over_a_generated_scenario(self) -> None:
        engine = SimulationEngine.from_config(
            SimulationConfig(seed=3, incident_count=4, vehicle_count=3)
        )
        matrix = build_eta_matrix(engine.network, engine.vehicles, engine.incidents)

        self.assertEqual(
            len(matrix), len(engine.vehicles) * len(engine.incidents)
        )
        self.assertEqual(len(matrix), 12)
        for entry in matrix:
            self.assertEqual(entry.status, STATUS_AVAILABLE)
            self.assertIsNotNone(entry.travel_time_s)
            self.assertGreaterEqual(entry.travel_time_s, 0.0)

    def test_generated_vehicles_use_the_reference_speed(self) -> None:
        engine = SimulationEngine.from_config(SimulationConfig(vehicle_count=3))
        for vehicle in engine.vehicles:
            self.assertEqual(vehicle.speed_units_per_s, DEFAULT_SPEED_UNITS_PER_S)

    def test_constraint_defaults_still_validate(self) -> None:
        # Guard against accidental cross-stage edits in this file's imports.
        self.assertGreater(ConstraintSet().max_response_time_s, 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
