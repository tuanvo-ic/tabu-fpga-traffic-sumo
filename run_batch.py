#!/usr/bin/env python
"""Run the full controller/scenario/seed matrix and combine metrics."""
from __future__ import annotations

import argparse
import csv
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from run_sim import aggregate_results  # noqa: E402
from src.config import load_config, pcu_maps, project_path  # noqa: E402
from traffic.generate_traffic import network_for_scenario  # noqa: E402


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topologies", nargs="+", default=["single", "grid2x2"])
    ap.add_argument("--scenarios", nargs="+",
                    default=["SC1", "SC2", "SC3", "SC4", "SC5"])
    ap.add_argument("--seeds", nargs="+", type=int, default=[42, 43, 44])
    ap.add_argument(
        "--controllers", nargs="+", default=["fixed", "actuated"],
        choices=["fixed", "actuated", "max_pressure", "queue_mpc",
                 "tabu_qubo", "sa_qubo", "sqa_qubo", "dsb_qubo"],
    )
    ap.add_argument("--skip-existing", action="store_true")
    ap.add_argument("--keep-going", action="store_true")
    ap.add_argument("--strict", action="store_true",
                    help="exit non-zero if SC1-SC4 has any teleport")
    ap.add_argument("--force-generate", action="store_true",
                    help="regenerate cached route files from params.yaml")
    ap.add_argument("--no-sublane", action="store_true")
    ap.add_argument("--pcu-motorbike", type=float)
    ap.add_argument("--pcu-bus", type=float)
    return ap.parse_args()


def run_id_for(cfg: dict[str, Any], topo: str, scenario: str, seed: int,
               controller: str, use_sublane: bool, pcu_mb: float,
               pcu_bus: float) -> str:
    net_name = network_for_scenario(cfg, topo, scenario)
    return (f"{net_name}_{scenario}_s{seed}_{controller}_"
            f"sub{int(use_sublane)}_mb{pcu_mb:g}_bus{pcu_bus:g}")


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.is_file():
        return []
    with path.open("r", newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def build_summary(runs: list[dict[str, str]]) -> list[dict[str, Any]]:
    groups: dict[tuple[str, str, str, str], list[dict[str, str]]] = {}
    for row in runs:
        key = (row["topology"], row["scenario"], row["controller"],
               row["use_sublane"])
        groups.setdefault(key, []).append(row)
    out: list[dict[str, Any]] = []
    for key in sorted(groups):
        rows = groups[key]
        def mean(field: str) -> float:
            values = [float(r[field]) for r in rows if r.get(field) not in (None, "")]
            return sum(values) / len(values) if values else 0.0
        out.append({
            "topology": key[0], "scenario": key[1], "controller": key[2],
            "use_sublane": key[3], "n_runs": len(rows),
            "throughput_veh_h_mean": round(mean("throughput_veh_h"), 2),
            "wait_mean_s_mean": round(mean("wait_mean_s"), 3),
            "wait_p95_s_mean": round(mean("wait_p95_s"), 3),
            "queue_pcu_mean": round(mean("queue_pcu_mean"), 3),
            "bus_wait_mean_s_mean": round(mean("bus_wait_mean_s"), 3),
            "teleports_total": int(sum(int(r["teleports_started"]) for r in rows)),
            "emergency_braking_total": int(sum(
                int(r["emergency_braking_events"]) for r in rows)),
        })
    return out


def main() -> int:
    args = parse_args()
    cfg = load_config()
    pcu, _ = pcu_maps(cfg, args.pcu_motorbike, args.pcu_bus)
    use_sublane = bool(cfg["sublane"]["enabled_default"]) and not args.no_sublane
    runs_dir = project_path(cfg, "results", "runs")
    combos = [
        (topo, scenario, seed, controller)
        for topo in args.topologies
        for scenario in args.scenarios
        for seed in args.seeds
        for controller in args.controllers
    ]
    completed = 0
    failures: list[str] = []
    skipped = 0
    for index, (topo, scenario, seed, controller) in enumerate(combos, start=1):
        rid = run_id_for(cfg, topo, scenario, seed, controller,
                         use_sublane, pcu["motorbike"], pcu["bus"])
        out_file = runs_dir / f"{rid}.csv"
        if args.skip_existing and out_file.is_file():
            skipped += 1
            print(f"[{index}/{len(combos)}] SKIP {rid}")
            continue
        cmd = [sys.executable, str(ROOT / "run_sim.py"),
               "--topology", topo, "--scenario", scenario,
               "--seed", str(seed), "--controller", controller]
        if use_sublane:
            cmd.append("--use-sublane")
        else:
            cmd.append("--no-sublane")
        if args.force_generate:
            cmd.append("--force-generate")
        if args.pcu_motorbike is not None:
            cmd += ["--pcu-motorbike", str(args.pcu_motorbike)]
        if args.pcu_bus is not None:
            cmd += ["--pcu-bus", str(args.pcu_bus)]
        print(f"[{index}/{len(combos)}] RUN  {rid}")
        proc = subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True)
        if proc.returncode != 0:
            failures.append(rid)
            print(f"  FAILED exit={proc.returncode}")
            tail = (proc.stdout + "\n" + proc.stderr).strip().splitlines()[-12:]
            for line in tail:
                print("  " + line)
            if not args.keep_going:
                break
            continue
        completed += 1
        row = (read_csv(out_file) or [{}])[0]
        print(f"  ok teleports={row.get('teleports_started', '?')} "
              f"throughput={row.get('throughput_veh_h', '?')}")

    aggregate_results(cfg)
    runs = read_csv(project_path(cfg, "results", "runs.csv"))
    selected = [r for r in runs if r.get("run_id") in {
        run_id_for(cfg, t, s, sd, c, use_sublane,
                   pcu["motorbike"], pcu["bus"])
        for t in args.topologies for s in args.scenarios
        for sd in args.seeds for c in args.controllers}]
    summary = build_summary(selected)
    write_csv(project_path(cfg, "results", "batch_summary.csv"), summary)

    print(f"\ncompleted={completed} skipped={skipped} failed={len(failures)}")
    if summary:
        print("topology scenario controller sub runs throughput wait_mean "
              "teleports")
        for row in summary:
            print(f"{row['topology']:<10} {row['scenario']:<3} "
                  f"{row['controller']:<8} {row['use_sublane']:<3} "
                  f"{row['n_runs']:<4} {row['throughput_veh_h_mean']:<10} "
                  f"{row['wait_mean_s_mean']:<9} {row['teleports_total']}")
    bad = [r for r in selected
           if r["scenario"] != "SC5" and int(r["teleports_started"]) > 0]
    if bad:
        print(f"\nWARNING: {len(bad)} SC1-SC4 runs have teleports")
    if failures:
        return 1
    if args.strict and bad:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
