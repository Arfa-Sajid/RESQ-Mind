# RESQ-MIND — Project Architecture

**Version:** 0.2.0 · **Stage:** 2 of 5 (routing) · **Status:** A\* routing + ETA matrix implemented; allocation and replanning are stubs

> ## ⚠️ Educational simulation — not a dispatch system
>
> RESQ-MIND allocates *synthetic* vehicles to *synthetic* incidents on a
> *synthetic* road grid. It is a teaching and research prototype.
>
> - It **must not** be used to dispatch real emergency services.
> - It **must not** be used for clinical triage or patient-care decisions.
> - It **must not** ingest real patient, caller, crew, or incident data.
> - It makes **no claims** of real-world safety, efficacy, or regulatory fitness.
>
> Any output it produces is a demonstration of algorithms, not operational advice.

---

## 1. What the project is

RESQ-MIND is a small, honest testbed for one question:

> *Given several incidents happening at once, a finite fleet of vehicles, and
> operational rules that cannot be broken, how should units be assigned — and can
> the machine explain why it chose that answer?*

Three claims structure the design:

1. **Constraint awareness.** Feasibility is decided by hard rules (capability,
   exclusivity, response-time limits), not by a score that can be traded away.
2. **Optimisation.** Among feasible plans, a genetic algorithm minimises travel
   time and worst-case response time.
3. **Explainability.** Every assignment carries the numbers and the binding
   constraint that justify it.

## 2. What the project is not

- Not a geographic information system: the "map" is a 4×4 abstract grid.
- Not a traffic simulator: edge costs are static until stage 4 adds disturbances.
- Not a clinical model: `severity` is an integer 1–5 with no medical meaning.
- Not a production service: no database, no auth, no concurrency, no deployment target.

---

## 3. Repository layout

```
RESQ-MIND/
├── app/
│   ├── __init__.py        package metadata, version, safety disclaimer
│   ├── main.py            CLI entry point (argparse)
│   ├── data_generator.py  synthetic incidents, vehicles, road network
│   ├── routing.py         road-network graph + A* route planning
│   ├── allocation.py      CSP feasibility + GA optimisation + replanning
│   └── simulation.py      clock, state, orchestration, event log
├── tests/
│   ├── test_basic.py      stage-1 smoke tests (stdlib unittest)
│   └── test_routing.py    stage-2 A* / ETA matrix tests
├── docs/
│   └── project_architecture.md
├── .gitignore
├── AGENTS.md              conventions for AI/automated contributors
├── README.md
└── requirements.txt
```

## 4. Module responsibilities

| Module | Owns | Must not contain | Depends on |
|---|---|---|---|
| `data_generator` | Synthetic **inputs**: incident records, vehicle records, grid network | Routing, optimisation, scheduling | stdlib only |
| `routing` | **Space**: graph container, distance metric, A* search, ETA | Fleet policy, fairness, clocks | `data_generator` (types) |
| `allocation` | **Decisions**: constraint model, CSP check, GA objective, replan policy, rationale strings | Map geometry, clock advance, printing | `routing`, `data_generator` |
| `simulation` | **Time**: domain state, clock, event log, orchestration | Search internals, CLI formatting | `data_generator`, `routing`, `allocation` |
| `main` | **Presentation**: argument parsing, human-readable output, exit codes | Any domain logic | `simulation` |

**Dependency direction is strictly one-way:**

```
main → simulation → allocation → routing → data_generator
```

`data_generator` imports nothing from the package, which is what keeps the graph
acyclic and makes every module testable in isolation. Domain entities
(`Incident`, `Vehicle`) live in `simulation` because that is where their
lifecycle lives; `data_generator` returns plain `TypedDict` records so it never
needs to import them back.

### Design decisions worth knowing

- **Records, not objects, at the data boundary.** `TypedDict` records are
  JSON-serialisable, so future stages can persist scenarios as fixtures and
  replay a run exactly.
- **Directed graph from day one.** One-way streets and closures are realistic
  constraints; retrofitting direction later would touch every routing call.
- **`unittest`, not pytest, for stage-1 tests.** pytest is not installed in this
  environment. The tests therefore run on the standard library today and are
  still collected by pytest later, so no test has to be rewritten.
- **Stubs raise `NotImplementedError`, never return fake results.** A stub that
  returned "a plausible allocation" would be worse than useless in an
  educational project — it would teach the wrong thing.
- **Config validation at construction.** `SimulationConfig` and `ConstraintSet`
  reject impossible values immediately, so failures surface at the boundary
  rather than as nonsense deep in a search.

---

## 5. Data flow of one episode (target design)

```
seed ──► data_generator.generate_scenario()
             │
             ▼
     records ──► SimulationEngine.from_config()   (domain objects + RoadNetwork)
             │
             ▼
   ┌──────── loop until duration_s ────────┐
   │  tick(dt):                            │
   │    • advance vehicle positions        │
   │    • resolve arrivals                 │
   │    • inject disturbances              │
   │    • if replan due:                   │
   │        routing.a_star  → ETA matrix   │
   │        allocation.check_constraints   │
   │        allocation.allocate  (CSP+GA)  │
   │        allocation.replan    (events)  │
   │    • append to event_log              │
   └───────────────────────────────────────┘
             │
             ▼
     snapshot() / explain() ──► CLI or future UI
```

The ETA matrix is computed **once per replan round**, not per objective
evaluation: routing is the expensive part, and the GA only needs to re-read a
table of pre-computed travel times.

---

## 6. Algorithm designs

### 6.1 A* route planning — `app/routing.py` (implemented, stage 2)

**Units first.** Three quantities are kept conceptually separate:

| Quantity | Unit | Where |
|---|---|---|
| Node position, path distance | map units (abstract) | `RoadNetwork.position`, `RoutePlan.distance_units` |
| Edge weight = baseline travel time | seconds at the network reference speed | `RoadNetwork` edges |
| Vehicle speed | map units per second | `Vehicle.speed_units_per_s` |

Each network declares the **reference speed** at which its edge weights are
expressed. A directly built `RoadNetwork` defaults to
`DEFAULT_SPEED_UNITS_PER_S = 1/60` (one map unit per minute); a generated grid
records `spacing / base_travel_time_s`, so a non-default grid stays physically
consistent. A vehicle's ETA is
`baseline_time × network_reference_speed / vehicle_speed`. For any network whose
edges use one uniform reference speed — including every generated grid — this
reduces to `distance_units / vehicle_speed`. A uniform speed factor multiplies
every edge cost by the same positive constant, so it **cannot change which path
is cheapest**: the search runs once in baseline units and only the reported ETA
is scaled (`shortest_route` then `a_star`).

**Search**

- **State:** node id. **Cost `g`:** accumulated baseline seconds.
- **Open set:** `heapq` of `(f, counter, node)`. The monotonic counter breaks
  equal-`f` ties in discovery order; node ids are never compared, so
  heterogeneous id types are safe and a fixed scenario is reproducible.
- **Bookkeeping:** `g_score` dict (lowest known cost), `came_from` dict for path
  reconstruction, and a `closed` set so no node is expanded twice.
- **Termination:** goal popped → reconstruct path; open set exhausted → no route.

**Input validation.** `RoadNetwork` rejects non-finite node coordinates,
non-finite or non-positive edge travel times, duplicate directed edges, and a
non-positive/non-finite reference speed. Network construction fails with
`ValueError`, so a bad graph cannot silently become `no_route` or a `NaN` ETA
later.

**Heuristic.** `h(n) = euclidean(n, goal) / v_max`, where `v_max` is the fastest
speed implied by any edge of *this* network (`max distance / time`), not a global
constant. Because no edge is faster than `v_max`, any real path takes at least
`path_length / v_max`, and `path_length ≥ straight-line distance`:

- **Admissible:** `h(n) ≤` true remaining cost.
- **Consistent:** `h(a) − h(b) ≤ cost(a, b)` by the triangle inequality, so
  closing a popped node is safe and A* stays optimal.
- Deriving `v_max` from the graph keeps the bound valid for hand-built or
  externally supplied graphs; a fixed `d / default_speed` heuristic would
  overestimate on any graph with faster-than-default edges. `h` is exposed as
  `remaining_time_lower_bound` for tests and future explanations.

**Errors.** `ValueError` for unknown nodes or a non-positive/non-finite speed;
`LookupError` when no directed path exists. `start == goal` returns
`RoutePlan((start,), 0.0, 0.0)`.

**Blocked roads** are modelled as absent edges. The graph is immutable, so a
closure is expressed by building the next round's network without those edges;
this is why the ETA matrix is per-round rather than cached across rounds.

**Complexity:** `O(E log V)` worst case, `O(V + E)` space.

**Optimality evidence.** Tests assert hand-computed costs on 2×2 and 3×3 grids,
and cross-check every node pair against an independent heuristic-free Dijkstra on
a grid, an irregular graph and a seeded random graph. Optimality is claimed only
for the implemented cost model (static, deterministic edge times).

### 6.2 ETA matrix — `app/routing.py` (implemented, stage 2)

`build_eta_matrix(network, vehicles, incidents)` returns an `EtaMatrix` with one
`EtaEntry` per vehicle/incident pair:

| Field | Meaning |
|---|---|
| `status` | `available` · `no_route` · `vehicle_unavailable` |
| `travel_time_s` | ETA in seconds for *that* vehicle, or `None` |
| `distance_units` | geometric path length in map units, or `None` |
| `route` | tuple of node ids used, or `None` |
| `reason` | short machine-generated justification |

Properties:

- **No fabricated ETAs.** An unreachable or unavailable pair carries `None`, never
  0, `inf` or a guessed value. `travel_time()` returns `None`; callers must handle it.
- **Per-round only.** The matrix is built fresh for each planning round; nothing
  survives a network change, so a closed road cannot be answered with a stale ETA.
- **Route reuse.** Searches are memoised by snapped `(start_node, goal_node)`
  inside one build; two vehicles at the same node share one A* search.
  `matrix.route_searches` exposes how many searches actually ran (cache misses).
- **Deterministic.** Input order is preserved and equal-cost ties use a monotonic
  counter, never id comparison, so identical inputs produce an identical matrix
  even with heterogeneous id types.
- **Allocation-ready.** `matrix.travel_time(vehicle_id, incident_id)` is the lookup
  the CSP/GA layers will use; `to_dict()` provides a JSON-friendly snapshot for
  logs and future UIs. `status` is a constrained `EtaStatus` literal, and an
  `EtaEntry` rejects a status whose optional fields disagree with it.
- **Snapping caveat.** Points are snapped to their nearest node, so an ETA is
  between nodes, not exact door-to-door. Unavailable vehicles are skipped without
  a search, so their ETA is *unknown* rather than zero. Stage 3's response-time
  constraints are therefore node-to-node and optimistic by the snapping offset;
  treat that as an explicit modelling assumption.

### 6.3 CSP feasibility — `app/allocation.py` (stage 3)

- **Variables:** open incidents. **Domains:** vehicles that satisfy the
  capability requirement and the response-time bound.
- **Search:** backtracking with **forward checking** — when incident *i* takes
  vehicle *v*, remove *v* from the domains of all other incidents immediately.
- **Variable ordering:** most-constrained-first (smallest remaining domain), then
  highest severity.
- **Value ordering:** nearest vehicles first (least-constraining value heuristic).
- **Outcome:** a proven-feasible partial or complete assignment, or `UNSAT` with
  the *conflicting set* recorded. The conflicting set is the explanation: it
  names exactly which incidents cannot be covered and which constraint excluded
  each vehicle.

**Why CSP at all:** a GA can only tell you "no good plan was found", which is
indistinguishable from "no plan exists". The CSP turns that into a proven
statement, which is both a stronger result and a better teaching artefact.

### 6.4 Genetic algorithm — `app/allocation.py` (stage 3)

- **Encoding:** permutation of open incidents (order = priority), decoded
  greedily into assignments. A repair step drops any gene that would violate a
  hard constraint, so **every chromosome is feasible** — the search space
  contains only valid plans.
- **Fitness (lower is better):**
  `w1 · mean_travel_time + w2 · max_travel_time + w3 · severity_weighted_unmet`
- **Selection:** tournament (size 3). **Crossover:** order crossover (OX) to
  preserve permutation validity. **Mutation:** swap two genes.
- **Elitism:** top 2 chromosomes survive unchanged, so the best plan never
  degrades between generations.
- **Stopping:** fixed generations *and* a wall-clock cap, both configurable;
  random seed threaded from `SimulationConfig` for reproducibility.
- **Determinism:** the RNG is seeded per run; identical inputs must produce
  identical output, or the results cannot be compared across experiments.

### 6.5 Dynamic replanning — `app/allocation.py` + `app/simulation.py` (stage 4)

Triggers:

| Disturbance | Handling |
|---|---|
| New incident arrives | Add variable, re-solve remaining fleet |
| Vehicle breaks down | Remove vehicle, invalidate its assignments, re-solve |
| Road closed | Remove edge(s), recompute affected ETAs, re-solve |
| Incident cancelled | Remove variable, free the vehicle |
| Replan interval elapsed | Periodic re-optimisation checkpoint |

Policy: **commitments already in progress are frozen** — a unit that is
en-route stays en-route. Replanning churn is itself harmful (dispatch
oscillation), so the objective gains a small penalty for changing an
already-announced assignment. Each replan writes a `(time, event, detail)` entry
to `event_log`, which is what the explanation layer later narrates.

### 6.6 Explanation layer — `app/simulation.py` / `main.py` (stage 4)

Not an LLM and not free text: explanations are **template-generated from the
numbers**. Examples of the intended output shape:

```
INC-003 (severity 5) → VEH-002 (ambulance)
  capability: medical ✓        ETA 214 s ≤ 900 s limit ✓
  chosen over VEH-004 (ETA 361 s) — lower travel time, same constraint cost
INC-007 (severity 4) unassigned
  no capability-compatible unit has ETA ≤ 900 s (closest: VEH-001, 1 240 s)
```

This is the honest version of "explainable AI" for this project: the system
reports the binding constraint and the margin, and never invents a rationale it
cannot derive from state.

---

## 7. Testing plan

| Stage | Scope | What is asserted |
|---|---|---|
| **1 (done)** | Structure & data | modules import; seeded generation is reproducible; IDs unique; severities in range; grid is bidirectional; graph rejects bad edges; nearest-node snapping; config/constraint validation; stubs raise `NotImplementedError`; CLI exit codes |
| **2 (done)** | Routing & ETA | hand-computed optima on 2×2/3×3 grids; exact path reconstruction; every hop is a real directed edge; blocked edge changes the route; unreachable → `LookupError`; `start == goal`; speed scaling (2×, 0.5×) with distance unchanged; non-default grid reference speed keeps ETA = distance / speed; non-finite coordinates/edge times/duplicate edges rejected; heterogeneous id tie-breaking; matrix dimensions, values and per-status `None`s; per-round route reuse; determinism; heuristic admissibility/consistency; all-pairs cross-check against reference Dijkstra |
| **3** | Allocation | every returned plan passes `check_constraints`; no vehicle double-booked; capability mismatches never assigned; `UNSAT` cases are genuinely unsatisfiable; GA fitness never worsens across generations with elitism; fixed seed → fixed output |
| **4** | Replanning | in-progress commitments survive replans; breakdowns free the right units; new incident appears in the next allocation round; event log is chronological and complete |
| **5** | Regression | end-to-end episode on a fixed seed reproduces the recorded metrics; a small benchmark set of scenarios runs under a time budget |

**Invariant tests to keep forever**

- Assignment results are always constraint-feasible.
- A vehicle appears at most once per tick.
- `sum(by_severity) == total` and `sum(by_kind) == total`.
- Two runs with the same seed produce identical snapshots.

**Commands**

```bash
# Tests (full stdlib suite: test_basic + test_routing)
.venv\Scripts\python.exe -m unittest discover -s tests -v

# CLI smoke check
.venv\Scripts\python.exe -m app.main --about

# Syntax check every module
.venv\Scripts\python.exe -m compileall app tests
```

---

## 8. Extension points for future research

- **Richer networks:** swap `generate_grid_network` for OSM-derived graphs; the
  `RoadNetwork` container is already directed and weighted.
- **Stochastic travel times:** make edge costs sampled from a distribution;
  A* then needs a risk-aware cost function (expected time, or CVaR of the tail).
- **Multi-objective optimisation:** replace the weighted sum with NSGA-II and
  return a Pareto front of plans (speed vs. equity vs. cost).
- **RL comparison:** treat allocation as a sequential decision process and
  benchmark against the CSP+GA pipeline as a strong classical baseline.
- **Human-in-the-loop:** expose the rationale strings as a review UI where a
  synthetic dispatcher accepts or overrides a plan, and log overrides as data.

## 9. Known limitations (after stage 2)

- Travel times are deterministic; there is no congestion, weather or rush-hour model.
- All vehicles share one reference speed unless a caller sets otherwise; speed does
  not vary by road class, direction, or vehicle kind.
- A network declares one reference speed for all its edges. Edge times that are
  intentionally non-uniform (mixed road classes) still route correctly, but ETA
  scaling uses the declared reference rather than a per-edge physical speed.
- Points are snapped to the nearest graph node, so ETAs are node-to-node and close
  points collapse to a zero-second trip; response-time bounds are optimistic by
  that offset.
- Closures are modelled by rebuilding the network without the edge; there is no
  partial-capacity or time-window closure model yet.
- Severity is a plain integer; there is no triage model, by design.
- No persistence layer; scenarios are regenerated from a seed.
- Single-process, no concurrency; nothing is written to disk at runtime.
- CSP allocation, the genetic algorithm, dynamic replanning and the explanation
  layer remain unimplemented; calling them raises `NotImplementedError` rather
  than returning placeholder answers.
