#!/usr/bin/env python
"""Experiment TN1: Parallel Closed-Loop SUMO Traffic & Bus Priority Benchmark.

Compares `fixed`, `actuated`, `max_pressure`, `queue_mpc` (Non-QUBO), and `tabu_qubo` (FP12-SW-Tabu)
across multiple scenarios and seeds with race-free route pre-generation and unique TraCI ports.
"""
from __future__ import annotations

import argparse
import csv
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from run_sim import aggregate_results, ensure_inputs  # noqa: E402
from src.config import load_config, pcu_maps, project_path  # noqa: E402
from traffic.generate_traffic import network_for_scenario  # noqa: E402


def _run_job(job: dict[str, Any]) -> tuple[str, bool, str]:
    rid = job["rid"]
    cmd = job["cmd"]
    t0 = time.perf_counter()
    proc = subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True)
    dt = time.perf_counter() - t0
    if proc.returncode != 0:
        tail = (proc.stdout + "\n" + proc.stderr).strip().splitlines()[-8:]
        return rid, False, f"exit={proc.returncode} ({dt:.1f}s): " + " | ".join(tail)
    return rid, True, f"ok ({dt:.1f}s)"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topology", default="grid2x2")
    ap.add_argument("--scenarios", nargs="+", default=["SC1", "SC2", "SC3", "SC4"])
    ap.add_argument("--seeds", nargs="+", type=int, default=[42, 43, 44, 45, 46])
    ap.add_argument(
        "--controllers",
        nargs="+",
        default=["fixed", "actuated", "max_pressure", "queue_mpc", "tabu_qubo"],
    )
    ap.add_argument("--bit-width", type=int, default=12)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--skip-existing", action="store_true")
    ap.add_argument("--dump-qubo", action="store_true")
    ap.add_argument("--base-port", type=int, default=19100)
    args = ap.parse_args()

    cfg = load_config()
    pcu, _ = pcu_maps(cfg)
    use_sub = int(bool(cfg["sublane"]["enabled_default"]))
    runs_dir = project_path(cfg, "results", "runs")
    out_dir = project_path(cfg, "results", "experiments")
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Pre-generate all required networks and route files sequentially (zero file race!)
    print(f"[TN1] Pre-generating routes for {args.topology}: {args.scenarios} x seeds {args.seeds} ...")
    for sc in args.scenarios:
        for seed in args.seeds:
            ensure_inputs(cfg, args.topology, sc, seed, force=False)

    # 2. Build job queue
    all_specs: list[tuple[str, Path]] = []
    pending_jobs: list[dict[str, Any]] = []
    port_counter = args.base_port

    for sc in args.scenarios:
        net_name = network_for_scenario(cfg, args.topology, sc)
        for seed in args.seeds:
            for ctrl in args.controllers:
                bw_arg = ["--bit-width", str(args.bit_width)] if ctrl.endswith("_qubo") else []
                bw_tag = f"_bw{args.bit_width}" if ctrl.endswith("_qubo") else ""
                rid = (f"{net_name}_{sc}_s{seed}_{ctrl}{bw_tag}_"
                       f"sub{use_sub}_mb{pcu['motorbike']:g}_bus{pcu['bus']:g}")
                csv_file = runs_dir / f"{rid}.csv"
                all_specs.append((rid, csv_file))

                if args.skip_existing and csv_file.is_file():
                    continue

                cmd = [
                    sys.executable, str(ROOT / "run_sim.py"),
                    "--topology", args.topology,
                    "--scenario", sc,
                    "--seed", str(seed),
                    "--controller", ctrl,
                    "--traci-port", str(port_counter),
                    "--no-aggregate",
                    *bw_arg,
                ]
                port_counter += 1
                if args.dump_qubo and ctrl == "tabu_qubo":
                    cmd.append("--dump-qubo")
                pending_jobs.append({"rid": rid, "cmd": cmd})

    total = len(all_specs)
    skipped = total - len(pending_jobs)
    print(f"[TN1] Total={total} runs | Skipped={skipped} | Running={len(pending_jobs)} with {args.workers} workers")

    failures: list[tuple[str, str]] = []
    done_cnt = 0
    if pending_jobs:
        with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
            futs = [pool.submit(_run_job, job) for job in pending_jobs]
            for fut in as_completed(futs):
                rid, ok, msg = fut.result()
                done_cnt += 1
                status = "OK  " if ok else "FAIL"
                print(f"  [{done_cnt}/{len(pending_jobs)}] {status} {rid} -> {msg}", flush=True)
                if not ok:
                    failures.append((rid, msg))

    # 3. Single clean aggregation after all parallel workers complete
    aggregate_results(cfg)

    collected: list[dict[str, str]] = []
    for rid, csv_file in all_specs:
        if csv_file.is_file():
            with csv_file.open("r", newline="", encoding="utf-8") as fh:
                collected.extend(list(csv.DictReader(fh)))

    out_csv = out_dir / f"tn1_{args.topology}_comparison.csv"
    if collected:
        with out_csv.open("w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(collected[0].keys()))
            w.writeheader()
            w.writerows(collected)

        print(f"\n=== TN1 CLOSED-LOOP SUMMARY ({args.topology}, {len(collected)} runs) ===")
        print(f"{'Scenario':<5} {'Controller':<14} {'N':<3} {'Wait(s)':<9} {'PersonW(s)':<11} "
              f"{'BusW(s)':<9} {'Bus>60s':<8} {'QueuePCU':<9} {'Thru(v/h)':<10} {'Telep'}")
        for sc in args.scenarios:
            for ctrl in args.controllers:
                sub = [r for r in collected if r["scenario"] == sc and r["controller"] == ctrl]
                if not sub:
                    continue
                n = len(sub)
                mean = lambda k: sum(float(x[k]) for x in sub) / n
                tot_tp = sum(int(x["teleports_started"]) for x in sub)
                print(f"{sc:<5} {ctrl:<14} {n:<3} {mean('wait_mean_s'):<9.2f} "
                      f"{mean('wait_person_mean_s'):<11.2f} {mean('bus_wait_mean_s'):<9.2f} "
                      f"{mean('bus_wait_gt_60'):<8.1f} {mean('queue_pcu_mean'):<9.2f} "
                      f"{mean('throughput_veh_h'):<10.1f} {tot_tp}")
        print(f"\nSaved TN1 table -> {out_csv}")

    if failures:
        print(f"\nWARNING: {len(failures)} runs failed:")
        for rid, msg in failures:
            print(f"  {rid}: {msg}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
