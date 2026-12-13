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
`NotImplementedError`. Next: **stage 3 — CSP feasibility and GA optimisation**.
