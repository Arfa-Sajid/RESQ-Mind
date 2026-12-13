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
- **Optimise** the remaining choices with a genetic algorithm (travel time and
  worst-case response time).
- **Replan** when conditions change: new incidents, breakdowns, road closures.
- **Explain** every decision from the numbers that produced it.

## Status: stage 2 of 5 — routing

| Stage | Content | State |
|---|---|---|
| 1 | Structure, docs, synthetic data, validated interfaces | ✅ complete |
| 2 | A\* routing and ETA matrix | ✅ complete |
| 3 | CSP feasibility + GA optimisation | ⬜ next |
| 4 | Dynamic replanning + explanation layer | ⬜ planned |
| 5 | End-to-end regression and benchmarking | ⬜ planned |

Routing is implemented and tested. Allocation (CSP, GA), replanning and the
explanation layer are still **declared but not implemented**: calling them raises
`NotImplementedError`. The project does not fake results.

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
tests/test_basic.py   stage-1 smoke tests
tests/test_routing.py stage-2 routing and ETA tests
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
- **Stage 3:** backtracking CSP with forward checking; seeded GA with CSP repair.
- **Stage 4:** disturbance injection, commitment-preserving replanning, rationale rendering.
- **Stage 5:** regression suite, fixed-seed replay, small benchmark set.

See [`docs/project_architecture.md`](docs/project_architecture.md) for the full design
and [`AGENTS.md`](AGENTS.md) for contribution rules.
