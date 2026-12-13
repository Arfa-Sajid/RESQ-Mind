"""RESQ-MIND — an explainable, constraint-aware framework for dynamic
multi-incident emergency resource allocation.

EDUCATIONAL SIMULATION ONLY
---------------------------
This package simulates synthetic emergencies against synthetic vehicles and a
synthetic road network. It is a teaching and research prototype:

* it must never be used to dispatch real emergency services;
* it must never be used for clinical triage or patient-care decisions;
* it contains no real patient, caller, crew, or operational data.

Structure
---------
``data_generator``  synthetic inputs (incidents, vehicles, road network)
``routing``         road-network graph and A* route planning
``allocation``      constraint checking (CSP) and fleet optimisation (GA)
``simulation``      orchestration of the clock, state and replanning loop
``main``            command-line entry point

Stage 2 of the build implements A* route planning and the vehicle-to-incident
ETA matrix. Constraint checking (CSP), the genetic algorithm and dynamic
replanning remain declared but unimplemented; see
``docs/project_architecture.md`` for the roadmap.
"""

from __future__ import annotations

__version__ = "0.2.0"
__stage__ = "2 - routing"

DISCLAIMER = (
    "RESQ-MIND is an educational simulation. It is not a dispatch system and "
    "must not be used for real emergency response, clinical triage, or any "
    "safety-of-life decision."
)

__all__ = ["DISCLAIMER", "__stage__", "__version__"]
