"""Command-line entry point for RESQ-MIND.

Run as a module so the package root is importable:

    python -m app.main --about
    python -m app.main --demo

Stage 1 only reports on the loaded scaffold scenario. ``--demo`` deliberately
exits with a "not implemented" status instead of pretending to dispatch units.
"""

from __future__ import annotations

import argparse
import sys
from typing import Sequence

from app import DISCLAIMER, __stage__, __version__
from app.simulation import SimulationConfig, SimulationEngine

EXIT_OK = 0
EXIT_NOT_IMPLEMENTED = 3


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="resq-mind",
        description=(
            "RESQ-MIND — educational simulation of constraint-aware emergency "
            "resource allocation. NOT for real dispatch or clinical use."
        ),
    )
    parser.add_argument("--about", action="store_true", help="show build info and scenario summary")
    parser.add_argument("--demo", action="store_true", help="run the demo episode (stage 2+)")
    parser.add_argument("--seed", type=int, default=42, help="scenario seed (default: 42)")
    return parser


def describe_scenario(config: SimulationConfig) -> str:
    """Load a scenario and render its summary — the stage 1 smoke check."""
    engine = SimulationEngine.from_config(config)
    snapshot = engine.snapshot()
    incidents = snapshot["incidents"]
    vehicles = snapshot["vehicles"]
    network = snapshot["network"]

    lines = [
        f"RESQ-MIND {__version__} (stage {__stage__})",
        DISCLAIMER,
        "",
        f"seed            : {snapshot['seed']}",
        f"road network    : {network['nodes']} nodes, {network['edges']} directed edges",
        f"incidents       : {incidents['total']} total, {incidents['open']} open",
        f"  by severity   : {_format_counts(incidents['by_severity'])}",
        f"vehicles        : {vehicles['total']} total, {vehicles['available']} available",
        f"  by kind       : {_format_counts(vehicles['by_kind'])}",
        "",
        "Stage 2: A* routing and the ETA matrix are implemented.",
        "CSP allocation, the genetic algorithm and replanning are not.",
        "See docs/project_architecture.md for the roadmap.",
    ]
    return "\n".join(lines)


def _format_counts(counts: dict[object, int]) -> str:
    return ", ".join(f"{key}={value}" for key, value in counts.items()) or "none"


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    config = SimulationConfig(seed=args.seed)

    if args.demo:
        print(
            "Demo episode is not implemented yet: allocation (CSP + GA) lands in stage 3.",
            file=sys.stderr,
        )
        return EXIT_NOT_IMPLEMENTED

    # ``--about`` is also the default action: harmless, read-only, informative.
    print(describe_scenario(config))
    return EXIT_OK


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
