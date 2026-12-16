# RESQ-MIND — Project Architecture

**Version:** 0.2.0 · **Stage:** 2 of 5 complete; stage 3 design frozen (Milestone 3.0); Milestone 3.1 data model complete · **Status:** A\* routing + ETA matrix implemented; allocation algorithms designed but not implemented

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
2. **Coverage-aware optimisation.** Among feasible plans, the count of served
   incidents dominates total served severity weight, and both dominate response
   time (weighted mean and worst case). A genetic algorithm optimises the last
   tier only inside the coverage class the CSP has proven.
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
│   ├── test_basic.py            stage-1 smoke tests (stdlib unittest)
│   ├── test_routing.py          stage-2 A* / ETA matrix tests
│   └── test_allocation_model.py stage-3.1 model and validation tests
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

Stage 3 fixes that boundary. The allocation request carries the fleet snapshot
(positions, capabilities, speeds, availability) and the road network.
`allocate` either receives this round's ETA matrix or builds it exactly once,
then hands the same matrix to the CSP and the GA. Nothing inside the allocation
search calls A\*.

---

## 6. Algorithm designs

> **Implementation status.** §6.1–6.2 are implemented and tested (stage 2).
> §6.3–6.5 are the **frozen stage 3 design** (Milestone 3.0): they state the
> contract the code must meet and are not yet implemented. §6.6–6.7 remain
> stage 4 plans.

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

### 6.3 CSP feasibility — `app/allocation.py` (stage 3, designed not implemented)

**Input contract.** `AllocationRequest` is an immutable snapshot for one decision
round. Alongside incident and vehicle positions and capabilities it carries
`vehicle_speeds`, `vehicle_available`, `constraints`, `objective_weights`,
`csp_config` and `ga_config`. `allocate` validates the snapshot:
keys must match `vehicle_locations`, speeds must be finite and positive, and
every vehicle must have an availability flag. Missing snapshot data raises
`ValueError` — the allocator never falls back to a default speed or assumes a
vehicle is free. When a prebuilt `EtaMatrix` is supplied it must cover exactly
the request's vehicle and incident ids, contain every pair, and agree with the
request's availability flags; disagreement is a contract violation, not an
"unassigned" outcome.

The request is authoritative; the matrix is a derived, per-round cache. One
adapter converts the request into the vehicle and incident views that
`build_eta_matrix` consumes, so speed and availability are read in exactly one
place.

**Model**

| Element | Definition |
|---|---|
| Variables | one per incident in the request (the caller supplies open incidents; the request carries no incident status) |
| Domain of incident *i* | vehicles *v* where `required_capabilities ⊆ vehicle_capabilities` (when `require_capability_match`), *v* is available, the matrix entry is `available`, and `travel_time_s ≤ max_response_time_s` |
| Assignment | *i → v*, each incident assigned at most once, each vehicle holding at most one active incident |
| Hard constraints | C1 capability, C2 exclusivity (one active assignment per vehicle), C3 one vehicle per incident, C4 response bound |
| Deliberately not modelled | C5 shift, multi-unit demand, hospital capacity, time windows, vehicle relocation between rounds |

**One vehicle per incident and per vehicle.** Stage 3 rejects
`max_incidents_per_vehicle != 1` in the allocation pipeline. `ConstraintSet`
keeps the field (and its `≥ 1` validation) for compatibility, but a request that
asks for more than one concurrent call is refused rather than silently relaxed.
`required_units` (1–3 in generated data) is not a demand target in stage 3: it is
recorded and ignored, and the documentation says so instead of pretending that
one vehicle satisfies a three-unit incident.

**Search.** Backtracking with forward checking:

- **Variable ordering:** smallest remaining domain first (MRV), then highest
  severity, then incident id for determinism.
- **Value ordering:** lowest ETA first (least-constraining value), then vehicle
  id.
- **Propagation:** assigning *i → v* removes *v* from every other domain, since
  capacity is exactly one. Full arc consistency is unnecessary at this scale.
- **Determinism:** every ordering ends in a stable id tie-break; no hash-order
  or wall-clock dependence.
- **Work budget:** at most 200 000 node expansions by default, counted
  deterministically (expansions, never seconds), so a fixed seed replays exactly.

**Two phases, one budget.** Phase A searches for any complete assignment. Only
if Phase A is *concluded* does Phase B maximise
`(assigned_count, assigned_severity_weight)` by branch and bound, using the sound optimistic bound
`(n + remaining_incidents, w + remaining_severity_weight)` to prune. Both phases
draw from the same expansion budget, and the phase that exhausts it decides the
status: exhausting Phase A leaves full-coverage status unknown; exhausting Phase B
leaves partial-plan optimality unknown. A budget may not be quietly reset
between phases, because that would double the advertised work.

**Outcomes and proof obligations.** The four statuses are disjoint, and each
carries a specific claim. Write `c = |I|` for the number of incidents, `n(π)`
and `w(π)` for a plan's assigned count and assigned severity weight, and
`(n*, w*)` for the true lexicographic optimum defined in §6.5.

| Status | Permitted only when | `coverage_optimality_proven` | `full_coverage_status` |
|---|---|---|---|
| `feasible` | a complete assignment has been **found**: `n = c`, and the plan passes `check_constraints` | `True` | `possible` |
| `partial` | `1 ≤ n < c`, and exhaustive search (completed inside the budget) or a sound proof establishes both that no complete assignment exists and that no feasible plan has `(n', w')` lexicographically greater than `(n, w)` | `True` | `impossible` |
| `infeasible` | `n = 0` and no feasible assignment exists at all — proven by empty domains or by exhaustive search | `True` | `impossible` |
| `unknown` | the budget expired before the relevant conclusion was established | `False` | `impossible` or `unknown` |

`coverage_optimality_proven` means only that the lexicographic
`(assigned_count, assigned_severity_weight)` class is proven. It says nothing
about response-time optimality and is never supplied by the GA. The compatibility
alias `optimality_proven` returns the same value; neither property is a stored
field, so a result cannot contradict its status. `csp_status=None` is the unrun
lifecycle state, not a fifth outcome.

Three distinctions carry the weight of this section:

- **Finding is not proving.** A valid partial witness discovered before the
  budget expired is **not** `partial`. Unless the optimality obligation above is
  complete, the result is `unknown` with the witness reported as best-found.
  Labeling an arbitrary partial witness as proven optimal is forbidden.
- **`feasible` proves existence, not optimality.** A complete assignment is its
  own witness; the status makes no claim about response times and none about
  whether a better complete plan exists.
- **`unknown` claims nothing about the frontier.** It must not be read as
  "almost infeasible", and its `unmet_incident_ids` are not a proof that those
  incidents cannot be served.

The partition is total, including the empty request: `feasible` iff `n = c`
(so `c = 0` is trivially feasible); `infeasible` iff `c > 0`, `n = 0` and
proven; `partial` iff the proven best satisfies `0 < n < c`; `unknown`
otherwise.

**`full_coverage_status = "impossible"` is a separate verdict, never inferred
from failure.** It may be set only when

1. the full-coverage phase **exhausted its search space inside the budget** and
   found no complete assignment; or
2. an independent, sound argument establishes the same fact — for example a
   counting bound (after filtering every domain by capability, availability,
   reachability and the response limit, fewer eligible vehicles remain than
   incidents), or an empty domain for any incident, or a proven `infeasible`
   verdict.

A search that stops because the budget ran out during the full-coverage phase
must leave the status `unknown`, even if it found nothing. Conversely, `partial`
and `infeasible` always imply `impossible`, because both require a completed
proof. The valid lifecycle and result combinations are exactly these:

| Situation | `csp_status` | `coverage_optimality_proven` | `full_coverage_status` | `budget_exhausted_phase` | `csp_nodes_explored` |
|---|---|---|---|---|---|
| allocator has not run | `None` | `False` | `unknown` | `none` | `0` |
| complete plan found | `feasible` | `True` | `possible` | `none` | `≥ 0` |
| full coverage exhausted; best partial proven | `partial` | `True` | `impossible` | `none` | `≥ 0` |
| no feasible plan exists | `infeasible` | `True` | `impossible` | `none` | `≥ 0` |
| Phase A out of budget | `unknown` | `False` | `unknown` | `full_coverage` | `> 0` |
| Phase B out of budget | `unknown` | `False` | `impossible` | `partial_optimisation` | `> 0` |

Any other combination is rejected by `AllocationResult`. A proven status may
report completed search work, but must not claim a phase exhausted its budget;
an `unknown` status must name exactly one exhausted phase and report at least
one expansion. `AllocationResult` stores accepted plans only, so
`constraint_violations` must be empty; rejected-candidate violations are
returned by `check_constraints`.

An `unknown` result is therefore represented as `csp_status = "unknown"`,
`coverage_optimality_proven = False`, an explicit `full_coverage_status`, and
the best-known plan. It is never presented as `partial` or `infeasible`, and its
explanation must name which conclusion is missing — "full coverage status
unknown" or "partial plan optimality unknown".

Every unassigned incident is reported with its binding reason: no available
vehicle, no capability-compatible vehicle, no directed route, ETA above the
response limit, or no vehicle left. Those reasons are diagnostic, not a proof of
infeasibility, and a minimal conflicting set is not claimed unless it is
actually computed.

**Why CSP at all:** a GA can only tell you "no good plan was found", which is
indistinguishable from "no plan exists". The CSP turns that into a proven
statement, which is both a stronger result and a better teaching artefact.

### 6.4 Genetic algorithm — `app/allocation.py` (stage 3, designed not implemented)

- **Encoding:** an **assignment vector**, not a permutation. Incidents are put
  in a canonical order (severity descending, then incident id). One gene per
  incident, holding either a vehicle id from that incident's CSP domain or an
  explicit `None` meaning "unassigned". This can represent the CSP witness
  exactly, so a proven feasible plan is never lost by the decoder.
- **Repair:** every chromosome is repaired before evaluation — genes outside the
  domain become `None`, and a vehicle used twice has the later gene re-pointed
  to another in-domain vehicle with spare capacity, or to `None`. Repair only
  removes or redirects assignments; it cannot invent one. Every chromosome is
  feasible by construction, so hard constraints never appear as fitness
  penalties.
- **Initial population:** the CSP witness when one exists, a greedy
  severity-order plan, a global lowest-ETA plan, a scarcity-first plan, and
  seeded random or perturbed plans — all deterministic for a given seed.
- **Fitness:** the lexicographic key of §6.5, compared as a tuple
  `(−assigned_count, −assigned_severity_weight, response_term)`. The CSP has
  already fixed the optimal `(n*, w*)` class, so in practice the GA minimises
  the response term; keeping the tuple means a child can never be ranked above a
  plan with better coverage.
- **Selection and variation:** tournament of 3; uniform crossover per gene;
  per-gene resampling from the incident's domain plus `None`; elitism keeps the
  best 2 chromosomes unchanged, so the best key never degrades between
  generations.
- **Coverage guard:** a child with fewer assigned incidents, or with equal
  count but less severity weight, than the CSP's proven optimum is rejected.
  Optimisation may not quietly undo feasibility or coverage. When the CSP
  returned `unknown`, the GA searches only inside the best-known class and the
  final status remains `unknown`.
- **Termination:** fixed generations plus optional no-improvement patience. No
  wall-clock cap: a time-based stop makes output depend on machine load and
  destroys fixed-seed comparability.
- **Determinism:** one `random.Random(seed)` for the whole run, seeded per call;
  the global `random` module is never used.
- **Claim discipline:** the GA is a heuristic. Results are "best plan found
  under the configured budget", never "the optimum".

### 6.5 Lexicographic objective — `app/allocation.py` (stage 3)

The plan ranking is **lexicographic**, not a weighted sum. For a plan π define

- `n(π)` — number of incidents assigned;
- `w(π)` — total assigned severity weight, `Σ_{i∈A} s_i`, with `s_i` in 1–5;
- `R(π)` — the response term, in seconds:
  `(Σ_{i∈A} s_i · t_i) / W + λ · max_{i∈A} t_i`, where `W = Σ_{i∈I} s_i` and
  `λ = worst_response_weight`.

The comparison key is

```
K(π) = ( −n(π), −w(π), R(π) )
```

and plans are ordered lexicographically, lowest first. That encodes exactly the
approved hierarchy:

1. **More assigned incidents is better.** `n` dominates everything else.
2. **Among equal counts, more assigned severity weight is better.** `w`
   dominates response time.
3. **Among equal count and weight, lower response time is better.** `R` is the
   only tie-break, and `λ` only shapes the mean-versus-worst-case emphasis
   *inside* this third tier.

No constant crosses a tier, so nothing is tuned.

**Why the previous formulation was insufficient.** A single penalty on
unassigned severity weight cannot express "count first, weight second". Take a
request with exactly three incidents, severities 1, 2 and 3, and consider two
feasible plans that cover different subsets:

- **Plan A:** one assigned incident, severity 3 → `n = 1`, `w = 3`.
- **Plan B:** two assigned incidents, severities 1 and 2 → `n = 2`, `w = 3`.

Both plans leave severity weight 3 unassigned, so a weight-only penalty scores
them identically on coverage and lets response time decide — meaning the faster
plan can win even though it serves one fewer incident. Under `K`, both weights
are equal but `n = 2 > n = 1`, so **Plan B is strictly better by priority 1**,
regardless of ETA. The revised objective therefore prefers Plan B, as required;
the prior formulation did not.

**Consistency across CSP and GA.** The hierarchy is split at the same seam as the
rest of the design, and both layers use the identical ordering:

- the **CSP** maximises `(n, w)` lexicographically. Phase A looks for a complete
  assignment (`n = c`). If that is proven impossible, Phase B maximises `n`
  first and `w` second by branch and bound, with the sound upper bound
  `(n + remaining_incidents, w + remaining_severity_weight)`. The proven optimum
  is `(n*, w*)`.
- the **GA** minimises `R` inside the class of plans with `(n, w) = (n*, w*)`,
  comparing the full key `K` so elitism, tournament and the coverage guard can
  never accept a plan that loses an incident or severity weight for a shorter
  ETA. If the CSP returned `unknown`, the GA searches only inside the
  best-known class and the result stays `unknown`.

Neither layer may invent a scalar exchange rate between tiers.

**Scalar encoding for `objective_score: float`.** The public result value is a
read-only property, so the key is encoded exactly with derived, not tuned,
constants. Let `T_max = max_response_time_s` and observe that every
assigned ETA is `≤ T_max`, hence `0 ≤ R(π) ≤ T_max · (1 + λ)`. Define

```
B = T_max · (1 + λ) + 1 s              # one second above the largest possible R
C = (W + 1) · B                        # one incident outweighs any weight+R swing
S(π) = (c − n(π)) · C + (W − w(π)) · B + R(π)
```

Then `S` is order-equivalent to `K`: one lost incident costs `C`, which exceeds
the largest possible combined loss from weight and response (`W·B + R < C`),
and one lost severity unit costs `B`, which exceeds any response difference
(`R ≤ B − 1 s`). `B` and `C` depend only on `T_max`, `λ`, and the instance's
`W`. `S` is a **ranking score, not a duration**, and must not be presented as
one; `assigned_count` and the severity weight remain the interpretable numbers.
Because `B` and `C` are instance-derived, `S` is comparable only between plans for
the same request — it is not a cross-scenario or leaderboard metric, and the
unrun result returns `inf`, meaning "not computed", not "worst possible plan".

Milestone 3.1 makes this derived rather than caller-supplied. An
`AllocationResult` carries an immutable `RankingContext` (incident count, total
severity weight, constraints and objective weights), and `objective_score` calls
`ranking_score(...)` from that context plus the stored plan fields. A score
therefore cannot disagree with the plan it describes; an evaluated result must
carry the context, and `ranking_score` enforces the response-term bound before
the encoding is returned.

**Stated limit.** Priority 2 compares total severity weight, so two plans with
equal `n` and equal `w` but different incidents — `{severity 5}` versus
`{severity 2, severity 3}` — are separated by response time. That is intended:
beyond count and total weight the model has no basis for ranking incidents
against each other.

### 6.6 Dynamic replanning — `app/allocation.py` + `app/simulation.py` (stage 4)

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

### 6.7 Explanation layer — `app/simulation.py` / `main.py` (stage 4)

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

### 6.8 Milestone 3.1 interface contract (implemented)

The data model is now explicit enough that later algorithm work cannot invent
missing facts:

- `generate_incidents` draws `incident_type` in a second pass after the
  historical severity, location and report-time draws. `INCIDENT_TYPES` maps six
  synthetic labels to subsets of the five capabilities derived from
  `VEHICLE_KINDS`; every type is coverable by at least one archetype.
- `AllocationRequest` carries the authoritative `vehicle_speeds`,
  `vehicle_available`, `constraints`, `objective_weights`, `csp_config` and
  `ga_config`. Missing speeds/availability, non-finite values, invalid ids,
  invalid capabilities and unsupported fleet policy fail before any search.
- `ConstraintSet`, `ObjectiveWeights`, `CspConfig`, `GaConfig`, `Assignment`,
  `RankingContext`, `Incident`, `Vehicle` and `SimulationConfig` validate their
  own invariants at construction. `GaConfig` defaults (population 40, 50
  generations, tournament 3, elitism 2, crossover 0.9, mutation 0.1, no
  patience limit, seed 0) are illustrative, not tuned.
- `AllocationResult` is immutable and stores accepted plans only. Derived
  properties (`assigned_count`, `coverage_optimality_proven`/`optimality_proven`
  and `objective_score`) cannot contradict the stored status or assignments.
- `validate_eta_matrix` requires exact id sets, every pair, agreement with the
  request's availability flags and finite non-negative available ETAs. Exact
  equality is the Stage 3 rule; a future subset-fleet replan needs an explicit,
  documented relaxation.

No algorithm code was added in Milestone 3.1. Matrix construction, CSP search,
branch and bound, GA operations, dynamic replanning and explanation rendering
remain later milestones and still raise `NotImplementedError` where called.

---

## 7. Testing plan

| Stage | Scope | What is asserted |
|---|---|---|
| **1 (done)** | Structure & data | modules import; seeded generation is reproducible; IDs unique; severities in range; grid is bidirectional; graph rejects bad edges; nearest-node snapping; config/constraint validation; stubs raise `NotImplementedError`; CLI exit codes |
| **2 (done)** | Routing & ETA | hand-computed optima on 2×2/3×3 grids; exact path reconstruction; every hop is a real directed edge; blocked edge changes the route; unreachable → `LookupError`; `start == goal`; speed scaling (2×, 0.5×) with distance unchanged; non-default grid reference speed keeps ETA = distance / speed; non-finite coordinates/edge times/duplicate edges rejected; heterogeneous id tie-breaking; matrix dimensions, values and per-status `None`s; per-round route reuse; determinism; heuristic admissibility/consistency; all-pairs cross-check against reference Dijkstra |
| **3.1 (done)** | Data model & validation | every new validation rule and result invariant; objective ranking and the severity-3 versus severity-1-plus-severity-2 counterexample; invalid proof/status/phase/node combinations; ETA id and pair completeness and availability agreement; incident capability compatibility; seed-42 anchors and unchanged historical draw order |
| **3** | Allocation | every returned plan passes `check_constraints`; one active assignment per vehicle; capability mismatches never assigned; feasibility and coverage match a brute-force oracle on small instances; the count-before-weight counterexample (`{s3}` loses to `{s1, s2}` at equal weight) is asserted; `infeasible` appears only when proven; node-budget exhaustion yields `unknown`, never `infeasible`, and never sets `full_coverage_status = "impossible"` unless it was proven; a returned partial witness without a completed optimality proof is reported as `unknown`; coverage is never traded for a lower ETA; GA fitness never worsens across generations with elitism; fixed seed → identical plan and history; global RNG state untouched |
| **4** | Replanning | in-progress commitments survive replans; breakdowns free the right units; new incident appears in the next allocation round; event log is chronological and complete |
| **5** | Regression | end-to-end episode on a fixed seed reproduces the recorded metrics; a small benchmark set of scenarios runs under a time budget |

**Invariant tests to keep forever**

- Assignment results are always constraint-feasible.
- A vehicle holds at most one active assignment; stage 3 rejects
  `max_incidents_per_vehicle > 1`.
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
- **Multi-objective optimisation:** replace the lexicographic key with NSGA-II
  and return a Pareto front of plans (count vs. severity weight vs. response
  time), making the priority order an explicit decision for the reader.
- **RL comparison:** treat allocation as a sequential decision process and
  benchmark against the CSP+GA pipeline as a strong classical baseline.
- **Human-in-the-loop:** expose the rationale strings as a review UI where a
  synthetic dispatcher accepts or overrides a plan, and log overrides as data.

## 9. Known limitations (stage 2 complete; stage 3 design frozen)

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

Stage 3 (designed, not yet implemented) adds its own declared limits:

- **One static round.** Allocation sees the fleet's positions at one instant.
  There is no travel, arrival, on-scene service or incident-resolution
  progression until stage 4, so an assignment is a plan, not a simulation.
- **One responder per incident.** `required_units` (1–3) is generated and
  ignored; multi-unit demand is deferred, never silently declared satisfied.
- **No shift accounting.** `max_shift_s` is declared and not enforced: there is
  no cumulative busy-time, service-time or shift-usage field to check it
  against.
- **Synthetic capabilities.** `required_capabilities` is derived from a
  synthetic incident type drawn by the seeded generator. The vocabulary carries
  no clinical meaning, and eligibility is the subset rule
  `required_capabilities ⊆ vehicle_capabilities` over the capability strings the
  vehicle archetypes already declare.
- **No hospital or destination model.** There is no facility entity, capacity
  field or patient-transport lifecycle anywhere in the project, so transfer
  capacity cannot be a constraint.
- **Severity is a count-and-weight model.** Coverage compares incident count
  first, then total assigned severity weight; two plans with equal count and
  weight but a different incident composition are ranked by response time
  (§6.5). Severity is not used to rank incidents against each other beyond that
  sum.
- **Heuristic optimisation.** The GA returns the best plan found under its
  budget. It never claims a global optimum, even where a test happens to match a
  brute-force result on a tiny instance. The CSP's `(n*, w*)` class is proven;
  the response time inside it is not.
- **Finite search budget.** The CSP can return `unknown` on a large scenario.
  That is a truthful outcome, not a failure, and it must not be reported as
  infeasibility. An `unknown` result proves nothing about the incidents it left
  unassigned.
- CSP allocation, the genetic algorithm, dynamic replanning and the explanation
  layer remain unimplemented; calling them raises `NotImplementedError` rather
  than returning placeholder answers.

---

## 10. Stage 3 milestones (frozen)

Each milestone leaves the suite green. Algorithm code does not start before the
data model exists, and no milestone claims more than it implements.

| Milestone | Scope | Exit criterion |
|---|---|---|
| **3.0 (this document)** | Design freeze: documentation only, no behaviour change | decisions recorded here; the existing tests and `compileall` pass; the diff touches documentation only |
| **3.1 (done)** | Data model and interface hardening: synthetic `incident_type` and `required_capabilities` (drawn after the existing RNG draws); authoritative request snapshot fields, configs and result fields `csp_status`, `full_coverage_status`, `coverage_optimality_proven`, node accounting and derived `objective_score` | invalid input fails at construction or in `allocate` with a named reason; the seed-42 severity, location and report-time sequence is unchanged; capability subsets are validated; no result value can disagree with its status, context or plan |
| **3.2** | ETA integration: request-to-view adapter, build-or-accept matrix, id and availability agreement, per-pair status handling | no missing or `None` ETA is ever used as a number; every matrix status has a defined allocation treatment |
| **3.3** | CSP full coverage: `check_constraints` (with optional matrix), domain construction, backtracking with forward checking, MRV/LCV ordering, node-budget accounting | every returned plan passes `check_constraints`; `feasible` and `infeasible` verdicts match a brute-force oracle on all small test instances |
| **3.4** | Partial coverage, infeasibility and `unknown`: branch and bound on `(assigned_count, assigned_severity_weight)`, the sound `(n + remaining, w + remaining)` bound, exclusion reasons, status mapping, proof obligations | `partial` is emitted only with a completed optimality proof; a budget-exhausted witness is `unknown` with `coverage_optimality_proven = False`; `full_coverage_status = "impossible"` only after exhaustive or sound proof; `infeasible` only when no feasible assignment exists; every unassigned incident carries a reason |
| **3.5** | Genetic algorithm: encoding, repair, seeded initial population, lexicographic key, tournament, uniform crossover, mutation, elitism, coverage guard | fixed seed → identical plan and fitness history; every emitted plan is feasible; the best key never degrades; the count-before-weight counterexample ranks `{s1, s2}` above `{s3}`; global RNG state untouched |
| **3.6** | Orchestration, explanations and CLI: `allocate` pipeline, rationale strings, engine request builder, `--demo` running one seeded round and reporting partial coverage | full suite passes; `--about` and `--demo` output are truthful; no unsupported claim appears in output |
| **3.7** | Final audit: full suite, `compileall`, CLI checks, `git diff --check`, manual constraint review | only intended files changed; human approves staging |

**Definition of done for stage 3:** every returned plan passes
`check_constraints`; each vehicle holds at most one active assignment; plans are
ranked `(assigned_count, assigned_severity_weight, response_term)` with no
cross-tier trade; `unknown` is never reported as `infeasible`; `partial` is never
emitted without a completed optimality proof;
`full_coverage_status = "impossible"` is never set on a budget-exhausted search;
a fixed seed replays exactly; and the documentation states the deferred
constraints rather than implying they are enforced.
