#!/usr/bin/env python
"""Experiment TN2: 4-Variant Tabu Ablation & Quantum-Inspired Ising Solver Benchmark.

Evaluates on real SUMO traffic snapshots from `results/state/*.jsonl` (both `single` Tier 1
and `grid2x2` Tier 2, plus scaled `4x4` traffic-structured instances):
  - Ground-Truth Exact MILP (`Exact-HiGHS`)
  - 4 Tabu Ablation Variants: `Tabu-Vanilla`, `Tabu-BitFlip-Warm`, `Tabu-Swap-Cold`, `FP12-SW-Tabu`
  - Quantum-Inspired / Classical Competitors: `SA-Cold`, `SA-Warm`, `SQA-M8`, `dSB`, `bSB`
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from src.config import load_config, read_json  # noqa: E402
from src.ising_competitors import (  # noqa: E402
    solve_exact_milp,
    solve_sa,
    solve_simulated_bifurcation,
    solve_sqa,
    solve_swap_sa,
)
from tabu_fpga_core import build_traffic_qubo, solve_fp_swap_tabu, solve_tabu_bitflip  # noqa: E402


def extract_contiguous_5s_windows(
    state_dir: Path,
    prefix: str,
    window_len: int = 8,
    n_windows: int = 3,
    dt_s: float = 5.0,
) -> list[tuple[bool, list[dict[str, Any]]]]:
    """Extract contiguous 5 s trajectory windows so shift_warm_start matches real 1-slot shifts.

    Returns a list of `(is_window_start, node_dicts)` tuples. Warm-start history must reset
    whenever `is_window_start` is True (avoiding invalid jumps across unrelated time gaps).
    """
    files = sorted(state_dir.glob(f"{prefix}*.jsonl"))
    out: list[tuple[bool, list[dict[str, Any]]]] = []
    if not files:
        return out

    windows_per_file = max(1, (n_windows + len(files[:2]) - 1) // len(files[:2]))
    for fp in files[:2]:
        by_time: dict[float, list[dict[str, Any]]] = defaultdict(list)
        with fp.open("r", encoding="utf-8") as fh:
            for line in fh:
                rec = json.loads(line)
                t = float(rec["sim_time_s"])
                if t >= 300.0:
                    by_time[t].append(rec)
        times = sorted(by_time.keys())
        if len(times) < window_len:
            continue

        # Select evenly spaced start offsets whose next `window_len` frames are strictly dt_s apart
        span = max(1, len(times) - window_len)
        anchors = [
            int(round((i + 0.5) * span / float(windows_per_file)))
            for i in range(windows_per_file)
        ]
        for start_i in anchors:
            start_i = max(0, min(len(times) - window_len, start_i))
            win_times = times[start_i : start_i + window_len]
            # Check strict dt_s contiguity
            if not all(
                abs((win_times[k + 1] - win_times[k]) - dt_s) < 1e-3
                for k in range(len(win_times) - 1)
            ):
                continue
            for k_idx, t_val in enumerate(win_times):
                out.append((k_idx == 0, by_time[t_val]))
                if len(out) >= window_len * n_windows:
                    return out
    return out


def build_scaled_grid_meta(grid_n: int, link_len_m: float = 120.0) -> dict[str, Any]:
    jids = [f"J{r}{c}" for r in range(grid_n) for c in range(grid_n)]
    junctions = {}
    edges = {}
    for r in range(grid_n):
        for c in range(grid_n):
            u = f"J{r}{c}"
            sides = {}
            nbr_map = {
                "N": f"J{r-1}{c}" if r > 0 else None,
                "S": f"J{r+1}{c}" if r + 1 < grid_n else None,
                "W": f"J{r}{c-1}" if c > 0 else None,
                "E": f"J{r}{c+1}" if c + 1 < grid_n else None,
            }
            for s, v in nbr_map.items():
                if v:
                    out_e = f"E_{u}_{v}"
                    in_e = f"E_{v}_{u}"
                    edges[out_e] = {"length": link_len_m}
                    edges[in_e] = {"length": link_len_m}
                else:
                    out_e = f"{u}_{s}_out"
                    in_e = f"{u}_{s}_in"
                sides[s] = {"neighbor": v, "outgoing": out_e, "incoming": in_e}
            junctions[u] = {"id": u, "row": r, "col": c, "sides": sides}
    return {"junction_ids": jids, "junctions": junctions, "edges": edges}


def synthesize_contiguous_grid_epochs(
    real_2x2_windows: list[tuple[bool, list[dict[str, Any]]]],
    grid_n: int = 4,
    max_windows_steps: int = 16,
) -> tuple[dict[str, Any], list[tuple[bool, list[dict[str, Any]]]]]:
    """Tile real 5 s contiguous 2x2 windows onto a grid_n x grid_n network preserving temporal coherence."""
    meta = build_scaled_grid_meta(grid_n, link_len_m=120.0)
    epochs: list[tuple[bool, list[dict[str, Any]]]] = []
    for is_start, ep_nodes in real_2x2_windows[:max_windows_steps]:
        src_by_jid = {n["junction_id"]: n for n in ep_nodes}
        ep_out = []
        for r in range(grid_n):
            for c in range(grid_n):
                jid = f"J{r}{c}"
                src_jid = f"J{r % 2}{c % 2}"
                src = json.loads(json.dumps(src_by_jid[src_jid]))
                src["junction_id"] = jid
                src_occ_vals = list(src.get("link_occupancy_uv", {}).values())
                mean_occ = float(np.mean(src_occ_vals)) if src_occ_vals else 0.25
                inc_occ = {}
                for s_info in meta["junctions"][jid]["sides"].values():
                    inc_occ[s_info["incoming"]] = round(mean_occ, 4)
                src["link_occupancy_uv"] = inc_occ
                ep_out.append(src)
        epochs.append((is_start, ep_out))
    return meta, epochs


def evaluate_tier(
    tier_name: str,
    epochs: list[tuple[bool, list[dict[str, Any]]]],
    cfg: dict[str, Any],
    meta: dict[str, Any] | None,
    budget_ms: float | None,
    calibrated_params: dict[str, Any] | None = None,
) -> list[dict[str, Any]]:
    stats: dict[str, dict[str, list[float]]] = defaultdict(lambda: defaultdict(list))
    # Every warm-start solver maintains its OWN previous schedule (no cross-solver schedule leakage!)
    prev_by_solver: dict[str, dict[str, list[int]] | None] = defaultdict(lambda: None)

    cp = calibrated_params or {}
    tabu_p = cp.get("tabu", {})
    swsa_p = cp.get("swap_sa", {})
    sa_p = cp.get("sa", {})
    sqa_p = cp.get("sqa", {})
    dsb_p = cp.get("dsb", {})
    bsb_p = cp.get("bsb", {})

    t_tenure = tabu_p.get("tenure", None)
    t_iters = int(tabu_p.get("max_iters", 160))

    for idx, (is_window_start, node_dicts) in enumerate(epochs):
        if is_window_start:
            prev_by_solver.clear()
        inst = build_traffic_qubo(node_dicts, cfg=cfg, meta=meta, n_phases=4)
        if inst.n_free < 8:
            continue
        exact = solve_exact_milp(inst, time_limit_ms=1500.0)
        e0 = exact.energy_obj_float

        # Tabu Ablation variants + Swap-SA + Ising/Quantum Competitors under unified budget
        runs = [
            ("Exact-HiGHS", exact.energy_obj_float, exact.is_onehot_valid, exact.solve_time_ms),
        ]
        r_van = solve_tabu_bitflip(inst, use_warm_start=False, max_iters=220, time_limit_ms=budget_ms, seed=100 + idx)
        r_bfw = solve_tabu_bitflip(
            inst, use_warm_start=True, prev_full_schedule=prev_by_solver["bfw"],
            max_iters=220, time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_swc = solve_fp_swap_tabu(
            inst, bit_width=12, use_warm_start=False, cold_init_mode="random",
            max_iters=t_iters, tenure=t_tenure, time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_swg = solve_fp_swap_tabu(
            inst, bit_width=12, use_warm_start=False, cold_init_mode="greedy",
            max_iters=t_iters, tenure=t_tenure, time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_prop = solve_fp_swap_tabu(
            inst, bit_width=12, use_warm_start=True, prev_full_schedule=prev_by_solver["prop"],
            cold_init_mode="greedy", max_iters=t_iters, tenure=t_tenure, time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_swsa = solve_swap_sa(
            inst, bit_width=12, use_warm_start=True, prev_full_schedule=prev_by_solver["swsa"],
            max_steps=int(swsa_p.get("max_steps", 160)),
            beta_start=float(swsa_p.get("beta_start", 0.8)),
            beta_end=float(swsa_p.get("beta_end", 12.0)),
            time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_sac = solve_sa(
            inst, use_warm_start=False,
            n_sweeps=int(sa_p.get("n_sweeps", 60)),
            n_reads=int(sa_p.get("n_reads", 4)),
            beta_start=float(sa_p.get("beta_start", 0.25)),
            beta_end=float(sa_p.get("beta_end", 8.0)),
            time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_saw = solve_sa(
            inst, use_warm_start=True, prev_full_schedule=prev_by_solver["saw"],
            n_sweeps=int(sa_p.get("n_sweeps", 60)),
            n_reads=int(sa_p.get("n_reads", 4)),
            beta_start=float(sa_p.get("beta_start", 0.25)),
            beta_end=float(sa_p.get("beta_end", 8.0)),
            time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_sqa = solve_sqa(
            inst,
            trotter_slices=int(sqa_p.get("trotter_slices", 6)),
            n_sweeps=int(sqa_p.get("n_sweeps", 40)),
            gamma_start=float(sqa_p.get("gamma_start", 3.0)),
            gamma_end=float(sqa_p.get("gamma_end", 0.02)),
            temp_T=float(sqa_p.get("temp_T", 0.18)),
            time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_dsb = solve_simulated_bifurcation(
            inst, mode="dSB",
            n_agents=int(dsb_p.get("n_agents", 24)),
            n_steps=int(dsb_p.get("n_steps", 90)),
            dt_sb=float(dsb_p.get("dt_sb", 0.45)),
            time_limit_ms=budget_ms, seed=100 + idx,
        )
        r_bsb = solve_simulated_bifurcation(
            inst, mode="bSB",
            n_agents=int(bsb_p.get("n_agents", 24)),
            n_steps=int(bsb_p.get("n_steps", 90)),
            dt_sb=float(bsb_p.get("dt_sb", 0.45)),
            time_limit_ms=budget_ms, seed=100 + idx,
        )

        prev_by_solver["bfw"] = r_bfw.full_schedule
        prev_by_solver["prop"] = r_prop.full_schedule
        prev_by_solver["swsa"] = r_swsa.full_schedule
        prev_by_solver["saw"] = r_saw.full_schedule

        for label, res_obj in [
            ("Tabu-Vanilla (1bit,Cold)", r_van),
            ("Tabu-BitFlip-Warm (1bit)", r_bfw),
            ("Tabu-Swap-Cold (FP12)", r_swc),
            ("Tabu-Swap-Greedy (FP12)", r_swg),
            ("FP12-SW-Tabu (Proposed)", r_prop),
            ("FP12-Swap-SA (lambda=0)", r_swsa),
            ("SA-Cold", r_sac),
            ("SA-Warm", r_saw),
            ("SQA-PIMC (Quantum-Insp)", r_sqa),
            ("dSB (Goto Ising)", r_dsb),
            ("bSB (Goto Ising)", r_bsb),
        ]:
            repaired_bits = inst.phases_to_bits(res_obj.best_phases)
            e_repaired = inst.eval_obj(repaired_bits)
            runs.append((label, e_repaired, res_obj.is_onehot_valid, res_obj.solve_time_ms))

        for name, e_sol, is_valid, ms in runs:
            gap_pct = max(0.0, (e_sol - e0) / max(1e-6, abs(e0)) * 100.0)
            stats[name]["gap"].append(gap_pct)
            stats[name]["valid"].append(100.0 if is_valid else 0.0)
            stats[name]["ms"].append(ms)
            stats[name]["n_free"].append(float(inst.n_free))

    summary_rows = []
    for name, d in stats.items():
        summary_rows.append({
            "tier": tier_name,
            "solver": name,
            "n_instances": len(d["gap"]),
            "n_free_mean": round(float(np.mean(d["n_free"])), 1),
            "opt_gap_mean_pct": round(float(np.mean(d["gap"])), 4),
            "opt_gap_p95_pct": round(float(np.percentile(d["gap"], 95)), 4),
            "raw_onehot_valid_pct": round(float(np.mean(d["valid"])), 2),
            "solve_ms_mean": round(float(np.mean(d["ms"])), 3),
            "solve_ms_p95": round(float(np.percentile(d["ms"], 95)), 3),
        })
    return summary_rows


def ensure_state_snapshot(
    state_dir: Path,
    topology: str,
    scenario: str,
    seed: int = 42,
    controller: str = "tabu_qubo",
) -> None:
    """Auto-generate one SUMO state JSONL if missing on a fresh repository clone."""
    prefix = f"{topology}_{scenario}"
    if list(state_dir.glob(f"{prefix}*.jsonl")):
        return
    print(f"[AUTO-SIM] Generating missing state snapshots for {prefix} (seed={seed}, {controller}) ...")
    cmd = [
        sys.executable,
        str(ROOT / "run_sim.py"),
        "--topology", topology,
        "--scenario", scenario,
        "--seed", str(seed),
        "--controller", controller,
        "--no-aggregate",
    ]
    subprocess.run(cmd, cwd=ROOT, check=True)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--budget-ms", type=float, default=25.0)
    ap.add_argument("--no-time-cap", action="store_true", help="Disable wall-clock cutoff (equal sweep budget)")
    ap.add_argument("--params-json", type=Path, default=None, help="Optional D2 calibrated parameters JSON")
    ap.add_argument("--out-csv", type=Path, default=ROOT / "results" / "experiments" / "tn2_solver_ablation_benchmark.csv")
    ap.add_argument("--window-len", type=int, default=8)
    ap.add_argument("--n-windows", type=int, default=3)
    ap.add_argument("--no-auto-sim", action="store_true")
    args = ap.parse_args()

    cfg = load_config()
    cfg.setdefault("qubo_tabu", {})["eta_wave"] = 0.45
    dt_s = float(cfg.get("simulation", {}).get("decision_interval_s", 5.0))
    state_dir = ROOT / "results" / "state"
    eff_budget = None if args.no_time_cap else float(args.budget_ms)
    calib_params = read_json(args.params_json) if args.params_json is not None else None

    if not args.no_auto_sim:
        ensure_state_snapshot(state_dir, "single", "SC2")
        ensure_state_snapshot(state_dir, "grid2x2", "SC2")

    single_meta = read_json(ROOT / "networks" / "out" / "single" / "meta.json")
    grid_meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")

    ep_single = extract_contiguous_5s_windows(state_dir, "single_SC2", window_len=args.window_len, n_windows=args.n_windows, dt_s=dt_s)
    ep_grid2x2 = extract_contiguous_5s_windows(state_dir, "grid2x2_SC2", window_len=args.window_len, n_windows=args.n_windows, dt_s=dt_s)
    meta_4x4, ep_grid4x4 = synthesize_contiguous_grid_epochs(ep_grid2x2, grid_n=4, max_windows_steps=min(16, len(ep_grid2x2)))

    budget_lbl = "no-wall-clock-cap (equal algorithmic sweeps)" if eff_budget is None else f"budget={eff_budget} ms"
    all_rows: list[dict[str, Any]] = []
    for tname, eps, m in [
        ("Tier1_Single_4ph", ep_single, single_meta),
        ("Tier2_Grid2x2_Coupled", ep_grid2x2, grid_meta),
        ("Tier3_Grid4x4_Scaled", ep_grid4x4, meta_4x4),
    ]:
        if not eps:
            continue
        print(f"[TN2] Benchmarking {tname} ({len(eps)} contiguous 5s frames, {budget_lbl}) ...")
        rows = evaluate_tier(tname, eps, cfg, m, budget_ms=eff_budget, calibrated_params=calib_params)
        all_rows.extend(rows)

    if not all_rows:
        raise RuntimeError(f"No contiguous state snapshots found in {state_dir} for single_SC2 / grid2x2_SC2.")

    out_csv = args.out_csv
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)

    print("\n=== TN2 ABLATION & ISING SOLVER BENCHMARK ===")
    print(f"{'Tier':<23} {'Solver':<26} {'N_free':<7} {'Gap(%)':<9} {'Valid(%)':<9} {'Time(ms)'}")
    for r in all_rows:
        print(f"{r['tier']:<23} {r['solver']:<26} {r['n_free_mean']:<7.1f} "
              f"{r['opt_gap_mean_pct']:<9.3f} {r['raw_onehot_valid_pct']:<9.1f} {r['solve_ms_mean']:.3f}")
    print(f"\nSaved TN2 results -> {out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
