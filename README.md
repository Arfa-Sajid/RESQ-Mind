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

## Status: stage 1 of 5 — scaffold

| Stage | Content | State |
|---|---|---|
| 1 | Structure, docs, synthetic data, validated interfaces | ✅ complete |
| 2 | A\* routing and ETA matrix | ⬜ next |
| 3 | CSP feasibility + GA optimisation | ⬜ planned |
| 4 | Dynamic replanning + explanation layer | ⬜ planned |
| 5 | End-to-end regression and benchmarking | ⬜ planned |

The algorithms are **declared but not implemented**. Calling them raises
`NotImplementedError` — the project does not fake results.

## Requirements

- Python **3.12+** (verified on **3.14.10**, Windows 11)
- No third-party runtime packages in stage 1 — standard library only

## Quick start

```bash
# from the project root
python -m app.main --about
```

Expected output:

```
RESQ-MIND 0.1.0 (stage 1 - scaffold)
RESQ-MIND is an educational simulation. ...
seed            : 42
road network    : 16 nodes, 48 directed edges
incidents       : 6 total, 6 open
  by severity   : 1=..., 2=..., ...
vehicles        : 4 total, 4 available
  by kind       : ambulance=..., fire_engine=..., rescue_unit=...
```

Run the tests (standard library only, so it works on a bare Python install):

```bash
python -m unittest discover -s tests -v
```

## Project layout

```
app/
  data_generator.py   synthetic incidents, vehicles, grid road network
  routing.py          road-network graph + A* route planning
  allocation.py       constraint satisfaction, genetic algorithm, replanning
  simulation.py       clock, state, event log, orchestration
  main.py             CLI entry point
tests/test_basic.py   stage-1 smoke tests
docs/project_architecture.md   full design, algorithm plans, testing plan
AGENTS.md             contributor and automation rules
```

Dependency direction is one-way:
`main → simulation → allocation → routing → data_generator`.

## Design principles

1. **Honest stubs.** Unimplemented work raises; it never returns plausible-looking guesses.
2. **Seeded determinism.** Every stochastic component takes an explicit seed, so runs replay exactly.
3. **One responsibility per module.** Data, space, decisions, and time are separate.
4. **Explainability from numbers.** Rationales are generated from constraints and
   metrics, never invented by a language model.
5. **No unnecessary complexity.** A 16-node grid and the standard library are
   enough to demonstrate the ideas; scale comes later if a research question needs it.

## Roadmap

- **Stage 2:** implement A\* + ETA matrix; hand-verified route tests.
- **Stage 3:** backtracking CSP with forward checking; seeded GA with CSP repair.
- **Stage 4:** disturbance injection, commitment-preserving replanning, rationale rendering.
- **Stage 5:** regression suite, fixed-seed replay, small benchmark set.

See [`docs/project_architecture.md`](docs/project_architecture.md) for the full design
and [`AGENTS.md`](AGENTS.md) for contribution rules.
