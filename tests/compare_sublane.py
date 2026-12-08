#!/usr/bin/env python
"""Compare one run with and without SUMO sublane lateral resolution."""
from __future__ import annotations

import csv
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.config import load_config, pcu_maps, project_path  # noqa: E402
from traffic.generate_traffic import network_for_scenario  # noqa: E402


def read_one(path: Path) -> dict[str, str]:
    with path.open("r", newline="", encoding="utf-8") as fh:
        return next(csv.DictReader(fh))


def main() -> int:
    cfg = load_config()
    pcu, _ = pcu_maps(cfg)
    topo, scenario, seed, controller = "single", "SC2", 42, "fixed"
    net = network_for_scenario(cfg, topo, scenario)
    rows = []
    for use_sublane in (True, False):
        flag = "--use-sublane" if use_sublane else "--no-sublane"
        cmd = [sys.executable, str(ROOT / "run_sim.py"), "--topology", topo,
               "--scenario", scenario, "--seed", str(seed),
               "--controller", controller, flag]
        start = time.perf_counter()
        proc = subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True)
        elapsed = time.perf_counter() - start
        if proc.returncode != 0:
            print(proc.stdout)
            print(proc.stderr)
            return 1
        rid = (f"{net}_{scenario}_s{seed}_{controller}_"
               f"sub{int(use_sublane)}_mb{pcu['motorbike']:g}_"
               f"bus{pcu['bus']:g}")
        row = read_one(project_path(cfg, "results", "runs", f"{rid}.csv"))
        row["runtime_s"] = f"{elapsed:.2f}"
        rows.append(row)
        print(f"sublane={int(use_sublane)} runtime_s={elapsed:.2f} "
              f"throughput={row['throughput_veh_h']} "
              f"wait_mean={row['wait_mean_s']}")
    out = project_path(cfg, "results", "sublane_compare.csv")
    fields = ["use_sublane", "runtime_s", "throughput_veh_h", "wait_mean_s",
              "wait_p95_s", "queue_pcu_mean", "teleports_started",
              "emergency_braking_events", "run_id"]
    with out.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k, "") for k in fields})
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
