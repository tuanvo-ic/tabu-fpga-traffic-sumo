#!/usr/bin/env python
"""Experiment TN3: FPGA Fixed-Point Bit-Width Degradation Study & RTL Testvector Export.

Sweeps signed integer quantization `B in {6, 8, 10, 12, 16}` + `Float64` on coupled `grid2x2`
traffic snapshots to demonstrate:
  1. Why unconstrained Ising solvers (with one-hot penalty lambda > 0) lose small green-wave & bus
     coefficients at 6-10 bits.
  2. Why `FP-SW-Tabu` (lambda = 0) preserves nearly 100% optimality down to 8 bits with 0 DSP multipliers,
     and outperforms even `FP-Swap-SA` (lambda = 0) due to deterministic warm-start preservation.
"""
from __future__ import annotations

import csv
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from exp_tn2_solvers_ablation import ensure_state_snapshot, extract_contiguous_5s_windows  # noqa: E402
from src.config import load_config, read_json  # noqa: E402
from src.ising_competitors import (  # noqa: E402
    solve_exact_milp,
    solve_sa,
    solve_simulated_bifurcation,
    solve_sqa,
    solve_swap_sa,
)
from tabu_fpga_core import (  # noqa: E402
    build_traffic_qubo,
    export_fpga_testvectors,
    quantize_model,
    shift_warm_start,
    solve_fp_swap_tabu,
    solve_tabu_bitflip,
)


def main() -> int:
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-auto-sim", action="store_true")
    args = ap.parse_args()

    cfg = load_config()
    cfg.setdefault("qubo_tabu", {})["eta_wave"] = 0.45
    dt_s = float(cfg.get("simulation", {}).get("decision_interval_s", 5.0))
    state_dir = ROOT / "results" / "state"
    if not args.no_auto_sim:
        ensure_state_snapshot(state_dir, "grid2x2", "SC2")
    grid_meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    epochs = extract_contiguous_5s_windows(
        state_dir, "grid2x2_SC2", window_len=8, n_windows=3, dt_s=dt_s
    )
    if not epochs:
        raise RuntimeError("No contiguous grid2x2_SC2 state snapshots found in results/state/")

    bit_widths: list[int | None] = [6, 8, 10, 12, 16, None]
    agg: dict[tuple[str, str], dict[str, list[float]]] = defaultdict(lambda: defaultdict(list))
    # Independent warm-start schedule tracking per (bit_width, solver) pair!
    prev_by_bw_solver: dict[tuple[str, str], dict[str, list[int]] | None] = {}
    exported_sample = False

    for idx, (is_window_start, node_dicts) in enumerate(epochs):
        if is_window_start:
            prev_by_bw_solver.clear()
        inst = build_traffic_qubo(node_dicts, cfg=cfg, meta=grid_meta, n_phases=4)
        if inst.n_free < 16:
            continue
        exact = solve_exact_milp(inst, time_limit_ms=1500.0)
        e0 = exact.energy_obj_float

        for bw in bit_widths:
            bw_key = str(bw)
            bw_label = f"{bw}-bit" if bw is not None else "Float64"

            if bw is not None:
                qm_nopen = quantize_model(inst, bit_width=bw, include_onehot_penalty=False)
                qm_pen = quantize_model(inst, bit_width=bw, include_onehot_penalty=True)
                surv_nopen = qm_nopen.small_coeff_survival_rate * 100.0
                surv_pen = qm_pen.small_coeff_survival_rate * 100.0
                g_bits = qm_nopen.recommended_G_bits
            else:
                surv_nopen, surv_pen, g_bits = 100.0, 100.0, 64

            p_tabu = prev_by_bw_solver.get((bw_key, "tabu"))
            p_swsa = prev_by_bw_solver.get((bw_key, "swsa"))
            p_van = prev_by_bw_solver.get((bw_key, "van"))
            p_sa = prev_by_bw_solver.get((bw_key, "sa"))

            r_tabu = solve_fp_swap_tabu(
                inst, bit_width=bw, use_warm_start=True, prev_full_schedule=p_tabu,
                max_iters=160, seed=500 + idx,
            )
            r_swapsa = solve_swap_sa(
                inst, bit_width=bw, use_warm_start=True, prev_full_schedule=p_swsa,
                max_steps=160, seed=500 + idx,
            )
            r_van = solve_tabu_bitflip(
                inst, bit_width=bw, use_warm_start=True, prev_full_schedule=p_van,
                max_iters=220, seed=500 + idx,
            )
            r_sa = solve_sa(
                inst, bit_width=bw, use_warm_start=True, prev_full_schedule=p_sa,
                n_sweeps=50, n_reads=4, seed=500 + idx,
            )
            r_sqa = solve_sqa(inst, bit_width=bw, trotter_slices=6, n_sweeps=35, seed=500 + idx)
            r_dsb = solve_simulated_bifurcation(inst, bit_width=bw, mode="dSB", n_agents=24, n_steps=90, seed=500 + idx)

            if bw == 8 and not exported_sample:
                qm8 = quantize_model(inst, bit_width=8, include_onehot_penalty=False)
                export_fpga_testvectors(
                    ROOT / "results" / "fpga_testvectors",
                    "grid2x2_coupled_8bit_golden",
                    inst, qm8,
                    shift_warm_start(p_tabu, inst),
                    r_tabu.best_phases,
                    int(r_tabu.best_energy_internal),
                )
                exported_sample = True

            prev_by_bw_solver[(bw_key, "tabu")] = r_tabu.full_schedule
            prev_by_bw_solver[(bw_key, "swsa")] = r_swapsa.full_schedule
            prev_by_bw_solver[(bw_key, "van")] = r_van.full_schedule
            prev_by_bw_solver[(bw_key, "sa")] = r_sa.full_schedule

            for sname, res_obj, surv in [
                ("FP-SW-Tabu (lambda=0)", r_tabu, surv_nopen),
                ("FP-Swap-SA (lambda=0)", r_swapsa, surv_nopen),
                ("Tabu-BitFlip (lambda>0)", r_van, surv_pen),
                ("SA-Warm (lambda>0)", r_sa, surv_pen),
                ("SQA-PIMC (lambda>0)", r_sqa, surv_pen),
                ("dSB-Ising (lambda>0)", r_dsb, surv_pen),
            ]:
                e_rep = inst.eval_obj(inst.phases_to_bits(res_obj.best_phases))
                gap = max(0.0, (e_rep - e0) / max(1e-6, abs(e0)) * 100.0)
                key = (bw_label, sname)
                agg[key]["gap"].append(gap)
                agg[key]["valid"].append(100.0 if res_obj.is_onehot_valid else 0.0)
                agg[key]["surv"].append(surv)
                agg[key]["g_bits"].append(float(g_bits))

    rows: list[dict[str, Any]] = []
    for (bw_label, sname), d in agg.items():
        rows.append({
            "bit_width": bw_label,
            "solver": sname,
            "coeff_survival_pct": round(float(np.mean(d["surv"])), 2),
            "fpga_G_reg_bits": int(round(float(np.mean(d["g_bits"])))),
            "raw_onehot_valid_pct": round(float(np.mean(d["valid"])), 2),
            "opt_gap_mean_pct": round(float(np.mean(d["gap"])), 4),
            "opt_gap_p95_pct": round(float(np.percentile(d["gap"], 95)), 4),
        })

    out_dir = ROOT / "results" / "experiments"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_csv = out_dir / "tn3_fpga_bitwidth_study.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print("\n=== TN3 FPGA BIT-WIDTH QUANTIZATION STUDY (Grid 2x2 Coupled) ===")
    print(f"{'BitWidth':<9} {'Solver':<25} {'CoeffSurv(%)':<13} {'Valid(%)':<10} {'OptGap(%)'}")
    for r in rows:
        print(f"{r['bit_width']:<9} {r['solver']:<25} {r['coeff_survival_pct']:<13.1f} "
              f"{r['raw_onehot_valid_pct']:<10.1f} {r['opt_gap_mean_pct']:.3f}")
    print(f"\nSaved TN3 table -> {out_csv}")
    print(f"Exported RTL 8-bit golden testvectors -> {ROOT / 'results' / 'fpga_testvectors' / 'grid2x2_coupled_8bit_golden'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
