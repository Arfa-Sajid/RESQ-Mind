# AGENTS.md — working rules for RESQ-MIND

Operational guide for automated and human contributors. Read
`docs/project_architecture.md` before changing behaviour.

## Project in one paragraph

RESQ-MIND is an **educational simulation** that allocates synthetic emergency
vehicles to synthetic simultaneous incidents, routes them over an abstract road
grid, respects hard operational constraints, and explains its decisions. It is
**not** a dispatch system, **not** a triage tool, and **not** fit for any
real-world emergency or clinical use. Never present it otherwise.

## Non-negotiable rules

1. **Synthetic data only.** Never add real patient, caller, crew, address, or
   incident data — not in code, tests, docs, fixtures, or examples. Never add a
   loader for real dispatch exports.
2. **Never claim operational suitability.** Do not add wording such as
   "production-ready", "dispatch-grade", "clinically validated", or benchmark
   claims against real response outcomes.
3. **Every stub raises `NotImplementedError`.** Never substitute fake results,
   placeholder allocations, or silently degraded behaviour for an unimplemented
   algorithm. A wrong answer is worse than an honest refusal.
4. **Stay inside the repository.** All work happens under
   `C:\Users\User\Documents\RESQ-MIND`. Do not touch paths outside it.
5. **Do not install dependencies without being asked.** Verify what is actually
   installed before assuming a package is available.
6. **Do not delete or overwrite user files.** Ask first.
7. **Tests must pass before a stage is called complete.**

## Architecture boundaries

Dependencies flow one way only:

```
main → simulation → allocation → routing → data_generator
```

| Layer | May do | Must not do |
|---|---|---|
| `data_generator` | produce seeded synthetic records | import other `app` modules, optimise, route |
| `routing` | graph, distances, A*, ETAs | know about fleet policy or time |
| `allocation` | constraints, GA, replan policy, rationale | know about the clock or print output |
| `simulation` | own state, clock, event log | contain search internals |
| `main` | parse args, format output | contain domain logic |

Adding an import that points against this arrow is a design bug. Use
`TYPE_CHECKING` imports or plain data records to break a cycle rather than
inverting a layer.

## Conventions

- **Python:** 3.12+ language features are acceptable. Verified on **3.12.10** in
  `.venv` (the global interpreter on this machine is 3.14.10; the project targets
  the virtual environment). Use `from __future__ import annotations` and modern
  typing (`X | None`, built-in generics).
- **Style:** 4-space indent, ≤ 100 columns, module/class/function docstrings that
  state *responsibility*, not restate the name. Type-hint all public functions.
- **Immutability:** prefer `@dataclass(frozen=True)` for values; mutable state
  only where a lifecycle genuinely exists (`Vehicle`).
- **Errors:** raise `ValueError` for bad input, `KeyError`/`LookupError` for
  unknown entities, `NotImplementedError` for unimplemented stages.
- **Determinism:** every stochastic component takes an explicit `seed`.
  No bare `random` calls without a seeded `random.Random`.
- **Printing:** only `main` prints. Libraries return data.
- **Units:** suffixes carry units — `_s` seconds, `travel_time_s`, `clock_s`.
  Coordinates are abstract map units, never latitude/longitude.

## Commands

```bash
# Tests (stdlib unittest — no third-party install required)
# Note: `-t .` is NOT used; tests/ is intentionally not a package, so discovery
# must run with tests/ as the top-level directory.
.venv\Scripts\python.exe -m unittest discover -s tests -v

# Single test module
.venv\Scripts\python.exe -m unittest discover -s tests -p "test_routing.py" -v

# CLI smoke check
.venv\Scripts\python.exe -m app.main --about

# Syntax check everything
.venv\Scripts\python.exe -m compileall app tests
```

When pytest becomes available, `python -m pytest -q` collects the same tests
unchanged (they are `unittest.TestCase` classes).

## Before committing / finishing a task

- [ ] Tests pass and no new test was skipped to make them pass.
- [ ] New public functions have docstrings and type hints.
- [ ] No real data, secrets, or generated output added.
- [ ] No new third-party dependency without updating `requirements.txt` and
      explaining why the standard library is insufficient.
- [ ] Docs updated if behaviour, structure, or design assumptions changed.
- [ ] Any new stub raises `NotImplementedError` rather than returning a guess.

## Current stage

**Stage 2 (routing) is complete:** A\* shortest-path search, speed-scaled ETAs,
and the per-round ETA matrix are implemented and tested. Allocation (CSP + GA),
replanning and the explanation layer are still stubs that raise
`NotImplementedError`.

**Stage 3 design is frozen (Milestone 3.0), and Milestone 3.1 is complete:**
the synthetic incident-type/capability model, authoritative request snapshot,
config objects, result truth fields and validation rules exist. No CSP search,
GA operation or dynamic replanning has started. The implementation must meet the
rules below; they are recorded in `docs/project_architecture.md` §6.3–6.5,
§6.8 and §10.

1. **One vehicle per incident, one active assignment per vehicle.** Stage 3
   rejects `max_incidents_per_vehicle != 1` in the allocation pipeline. The
   `ConstraintSet` default stays 1; no multi-responder or simultaneous-service
   model is introduced.
2. **The allocation request is authoritative.** It carries vehicle positions,
   capabilities, speeds and availability, plus CSP/GA budgets and seeds.
   `allocate()` validates the snapshot and raises on missing data; it never
   falls back to default speeds or assumed availability. A prebuilt `EtaMatrix`
   must agree with the request's vehicle and incident ids and its availability
   flags.
3. **The ETA matrix is per round.** Never cache it across network or fleet
   changes, and never call A\* inside the GA.
4. **`unknown` is not `infeasible`.** CSP node-budget exhaustion (default
   200 000 expansions) yields `unknown`; its proof property is `False`. Never
   claim a proof that was not computed. `csp_status=None` is only the unrun
   lifecycle state, not a fifth outcome.
5. **Coverage is lexicographic, not a trade.** Rank plans by
   `(−assigned_count, −assigned_severity_weight, response_term)`: more incidents
   always beats fewer, then more assigned severity weight, then lower response
   time. `objective_score` is a read-only scalar encoding of that key, not an
   independent objective.
6. **`full_coverage_status = "impossible"` needs a proof.** Set it only when
   exhaustive search inside the budget, or a sound independent argument,
   establishes that no complete assignment exists. A budget-exhausted search
   that merely found nothing leaves it `unknown`.
7. **A found witness is not a proof of optimality.** `partial` requires the
   coverage search to exhaust its space or otherwise prove no better
   `(count, severity)` class exists. Otherwise report `unknown` and name the
   exhausted phase. `coverage_optimality_proven` (alias `optimality_proven`)
   refers only to that coverage/severity class, never GA response-time
   optimality.
8. **The shift constraint is deferred.** `max_shift_s` stays in
   `ConstraintSet` for compatibility, but Stage 3 must not claim to enforce it
   — there is no cumulative busy-time data.
9. **Search terminates deterministically.** Budget work in node expansions,
   never wall-clock, so a fixed seed replays exactly.
10. **Stage 2 routing stays unchanged.** No edits to `app/routing.py` in stage 3.
11. **Results store accepted plans only.** Rejected-candidate violations are
    returned by `check_constraints`; `AllocationResult.constraint_violations`
    must be empty.

Next: **Milestone 3.2 — ETA integration** (request-to-view adapter, build-or-
accept matrix, pair status handling). No algorithm code starts before that
interface is complete.
