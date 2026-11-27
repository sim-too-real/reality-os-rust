#!/usr/bin/env python3
"""Manual scalar baseline for one exported post-close sample.

An engineer summing normal force and comparing mu * sum(normal) with object
weight. This does not read wrench direction or actuator saturation, and it
does not decode the MCAP recording.
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path


def decide(sample: Path) -> str:
    requirements = json.loads((sample / "requirements.json").read_text(encoding="utf-8"))
    rows = json.loads((sample / "manual_rows.json").read_text(encoding="utf-8"))
    normal = 0.0
    for finger in rows["fingers"]:
        normal += float(finger["normal_force_n"])
    proxy = float(requirements["friction_mu_lower"]) * normal
    if proxy >= float(requirements["object_weight_n"]):
        return "accept_lift"
    return "refuse_lift"


def main() -> None:
    if len(sys.argv) != 3:
        raise SystemExit("usage: scalar_baseline.py SAMPLE_DIR ITERATIONS")
    sample = Path(sys.argv[1])
    iterations = int(sys.argv[2])
    if iterations < 1:
        raise SystemExit("iterations must be positive")
    started = time.perf_counter_ns()
    decision = ""
    for _ in range(iterations):
        decision = decide(sample)
    elapsed = time.perf_counter_ns() - started
    print(
        json.dumps(
            {
                "iterations": iterations,
                "python_scalar_ns_total": elapsed,
                "python_scalar_ns_per_call": elapsed // iterations,
                "decision": decision,
                "reads_mcap": False,
                "checks_wrench_direction": False,
            }
        )
    )


if __name__ == "__main__":
    main()
