# RESQ-MIND

**An Explainable, Constraint-Aware AI Framework for Dynamic Multi-Incident Emergency Resource Allocation**

> ## ⚠️ Educational simulation only
>
> RESQ-MIND is a teaching and research prototype built on **synthetic** data.
> It is **not** a dispatch system and must **not** be used for real emergency
> response, clinical triage, or any safety-of-life decision. It processes no real
> patient, caller, crew, or incident records, and makes no claim of real-world
> safety, efficacy, or regulatory fitness.

---

## What it does

RESQ-MIND simulates several emergencies occurring at once and explores how an
autonomous planner should respond:

- **Allocate** a limited fleet of vehicles to simultaneous incidents.
- **Route** units over a road network with A\*, respecting travel-time budgets.
- **Respect hard constraints** — capability match, no double-booking, maximum
  response time — using constraint satisfaction.
- **Optimise** the remaining choices with a genetic algorithm (weighted mean
  and worst-case response time, inside the proven coverage class).
- **Replan** when conditions change: new incidents, breakdowns, road closures.
- **Explain** every decision from the numbers that produced it.

## Status: stage 2 of 5 — routing

| Stage | Content | State |
|---|---|---|
| 1 | Structure, docs, synthetic data, validated interfaces | ✅ complete |
| 2 | A\* routing and ETA matrix | ✅ complete |
| 3 | CSP feasibility + GA optimisation | 🟨 design frozen; data model hardened in 3.1; algorithms not implemented |
| 4 | Dynamic replanning + explanation layer | ⬜ planned |
| 5 | End-to-end regression and benchmarking | ⬜ planned |

Routing is implemented and tested. Allocation (CSP, GA), replanning and the
explanation layer are still **declared but not implemented**: calling them raises
`NotImplementedError`. The project does not fake results. The stage 3 design is
approved and documented below; no allocation algorithm exists yet.

## Requirements

- Python **3.12+** (verified on **3.12.10** in `.venv` on Windows 11)
- No third-party runtime packages yet — standard library only

## Quick start

```bash
# from the project root
.venv\Scripts\activate          # PowerShell: .venv\Scripts\Activate.ps1
python -m app.main --about
```

Expected output:

```
RESQ-MIND 0.2.0 (stage 2 - routing)
RESQ-MIND is an educational simulation. ...
seed            : 42
road network    : 16 nodes, 48 directed edges
incidents       : 6 total, 6 open
  by severity   : 1=2, 2=4
vehicles        : 4 total, 4 available
  by kind       : ambulance=2, fire_engine=1, rescue_unit=1

Stage 2: A* routing and the ETA matrix are implemented.
CSP allocation, the genetic algorithm and replanning are not.
```

Run the tests (standard library only, so it works on a bare Python install):

```bash
python -m unittest discover -s tests -v
```

## Project layout

```
app/
  data_generator.py   synthetic incidents, vehicles, grid road network
  routing.py          road-network graph, A* search, ETA matrix
  allocation.py       constraint satisfaction, genetic algorithm, replanning
  simulation.py       clock, state, event log, orchestration
  main.py             CLI entry point
tests/test_basic.py           stage-1 smoke tests
tests/test_routing.py         stage-2 routing and ETA tests
tests/test_allocation_model.py stage-3.1 model and validation tests
docs/project_architecture.md   full design, algorithm plans, testing plan
AGENTS.md             contributor and automation rules
```

Dependency direction is one-way:
`main → simulation → allocation → routing → data_generator`.

## Routing and ETA (stage 2)

```python
from app.routing import a_star, build_eta_matrix
from app.simulation import SimulationConfig, SimulationEngine

engine = SimulationEngine.from_config(SimulationConfig())
route = a_star(engine.network, "N00", "N11")        # reference speed
print(route.path, route.travel_time_s, route.distance_units)  # 120.0 s, 2.0 units

matrix = build_eta_matrix(engine.network, engine.vehicles, engine.incidents)
matrix.travel_time("VEH-001", "INC-001")            # seconds, or None
```

Units are explicit: positions and edge lengths are **map units**, edge weights are
**baseline seconds at the network reference speed**, vehicle speed is **map units
per second**. A generated grid records its reference speed as
`spacing / base_travel_time_s`, so a non-default grid still reports
`ETA = distance / speed`. The formula is
`baseline time × network reference speed / vehicle speed`, so a slower vehicle
gets a longer ETA over the same geometry. Pairs are classified (`available`,
`no_route`, `vehicle_unavailable`) rather than given a made-up travel time, and
the matrix is rebuilt for every planning round — no stale cache across network
changes. Non-finite coordinates, edge times and duplicate edges are rejected at
construction.

## Allocation design (stage 3, frozen)

The stage 3 design is approved and documented; Milestone 3.1 added the hardened
data model and validation. The algorithms are **not yet implemented** —
`check_constraints`, `allocate` and `replan` still raise `NotImplementedError`.
The full contract lives in
[`docs/project_architecture.md`](docs/project_architecture.md) §6.3–6.5, §6.8
and §10.

- **CSP decides feasibility.** Variables are incidents; domains are vehicles
  that pass capability matching, availability and the response-time bound.
  Backtracking with forward checking runs under a fixed node budget (200 000)
  and returns one of four honest outcomes: `feasible`, `partial`, `infeasible`
  or `unknown`. A budget-exhausted search never claims infeasibility, and never
  labels its best partial witness as proven optimal.
- **GA optimises among feasible plans.** Chromosomes are assignment vectors —
  one gene per incident, holding a vehicle id or an explicit "unassigned" —
  repaired to feasibility before every evaluation. Hard constraints are never
  traded against the objective.
- **Coverage is lexicographic.** Plans are ranked by
  `(−assigned_count, −assigned_severity_weight, response_term)`. More incidents served
  always beats fewer; among equal counts, more assigned severity weight wins;
  only then does response time decide. No penalty constant is tuned, so serving
  one extra incident cannot be traded for a shorter ETA.
- **Proofs are not assertions.** `full_coverage_status = "impossible"` is set
  only when exhaustive search or a sound argument proves it — never because a
  budget-limited search failed to find a complete plan. An `unknown` result
  reports which phase exhausted its budget instead of implying infeasibility.
- **Result fields are honest lifecycle values.** `csp_status=None` means the
  allocator has not run; otherwise one of `feasible`, `partial`, `infeasible`
  or `unknown`. `coverage_optimality_proven` (alias `optimality_proven`) refers
  only to the proven coverage/severity class, never to GA response-time
  optimality. Rejected-candidate violations stay in `check_constraints`, not in
  an accepted `AllocationResult`.
- **One vehicle per incident, one active assignment per vehicle.** Stage 3
  rejects `max_incidents_per_vehicle > 1`. `required_units` (multi-responder
  demand) and `max_shift_s` (cumulative busy time) are declared and deferred,
  not silently ignored.
- **Incident capabilities.** Incidents carry a synthetic `incident_type` and a
  `required_capabilities` set derived from it, drawn in a second seeded pass so
  the existing severity, location and report-time draws are unchanged.
  Eligibility is `required_capabilities ⊆ vehicle_capabilities`, using the
  five-capability vocabulary the vehicle archetypes already declare.
- **Derived score.** `objective_score` is a read-only scalar encoding of the
  lexicographic key, computed from the request's ranking context. It cannot be
  supplied independently and is comparable only within one request.

## Design principles

1. **Honest stubs.** Unimplemented work raises; it never returns plausible-looking guesses.
2. **Seeded determinism.** Every stochastic component takes an explicit seed, so runs replay exactly.
3. **One responsibility per module.** Data, space, decisions, and time are separate.
4. **Explainability from numbers.** Rationales are generated from constraints and
   metrics, never invented by a language model.
5. **No unnecessary complexity.** A 16-node grid and the standard library are
   enough to demonstrate the ideas; scale comes later if a research question needs it.

## Roadmap

- **Stage 2 (done):** A\* routing, speed-scaled ETAs, per-round ETA matrix,
  hand-verified routes and a brute-force optimality cross-check.
- **Stage 3.1 (done):** incident types and capability subsets, authoritative
  snapshot and config validation, proof-aware result fields, derived ranking
  score, and seed-42 regression coverage.
- **Stage 3 (design frozen):** backtracking CSP with forward checking and
  proof-aware outcomes; seeded assignment-vector GA with feasibility repair;
  lexicographic coverage objective (count, then severity weight, then response
  time); one seeded demo round that reports partial coverage honestly.
- **Stage 4:** disturbance injection, commitment-preserving replanning, rationale rendering.
- **Stage 5:** regression suite, fixed-seed replay, small benchmark set.

See [`docs/project_architecture.md`](docs/project_architecture.md) for the full design
and [`AGENTS.md`](AGENTS.md) for contribution rules.
