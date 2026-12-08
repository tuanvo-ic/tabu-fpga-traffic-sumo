#!/usr/bin/env python
"""D2 Held-Out Hyperparameter Calibration Protocol for TN2 Solvers.

Tunes hyperparameters on contiguous 5 s snapshots from scenarios DISJOINT from the
TN2 evaluation benchmark (`SC2`): specifically `grid2x2_SC3` and `grid2x2_SC4`.
Exports calibrated settings to `results/experiments/tn2_calibrated_params.json`.
"""
from __future__ import annotations

import argparse
import json
import sys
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
from tabu_fpga_core import build_traffic_qubo, solve_fp_swap_tabu  # noqa: E402


def _eval_gap(inst: Any, e0: float, phases: np.ndarray) -> float:
    e_rep = inst.eval_obj(inst.phases_to_bits(phases))
    return max(0.0, (e_rep - e0) / max(1e-6, abs(e0)) * 100.0)


def build_calib_instances(
    cfg: dict[str, Any],
    state_dir: Path,
    grid_meta: dict[str, Any],
    dt_s: float,
    auto_sim: bool = True,
) -> list[tuple[bool, Any, float]]:
    if auto_sim:
        ensure_state_snapshot(state_dir, "grid2x2", "SC3")
        ensure_state_snapshot(state_dir, "grid2x2", "SC4")

    windows_sc3 = extract_contiguous_5s_windows(state_dir, "grid2x2_SC3", window_len=6, n_windows=1, dt_s=dt_s)
    windows_sc4 = extract_contiguous_5s_windows(state_dir, "grid2x2_SC4", window_len=6, n_windows=1, dt_s=dt_s)
    raw = windows_sc3 + windows_sc4
    out: list[tuple[bool, Any, float]] = []
    for is_start, node_dicts in raw:
        inst = build_traffic_qubo(node_dicts, cfg=cfg, meta=grid_meta, n_phases=4)
        if inst.n_free < 8:
            continue
        exact = solve_exact_milp(inst, time_limit_ms=1500.0)
        out.append((is_start, inst, exact.energy_obj_float))
    return out


def calibrate_all(calib_items: list[tuple[bool, Any, float]]) -> dict[str, Any]:
    if not calib_items:
        raise RuntimeError("No held-out calibration instances available.")

    # 1. FP12-SW-Tabu (Warm) & Greedy tenure calibration
    best_tenure = 8
    best_tabu_gap = float("inf")
    for ten in (4, 6, 8, 10, 12):
        gaps = []
        prev = None
        for idx, (is_start, inst, e0) in enumerate(calib_items):
            if is_start:
                prev = None
            res = solve_fp_swap_tabu(
                inst, bit_width=12, use_warm_start=True, prev_full_schedule=prev,
                cold_init_mode="greedy", max_iters=160, tenure=ten, seed=900 + idx,
            )
            prev = res.full_schedule
            gaps.append(_eval_gap(inst, e0, res.best_phases))
        mg = float(np.mean(gaps))
        if mg < best_tabu_gap:
            best_tabu_gap = mg
            best_tenure = ten

    # 2. FP12-Swap-SA (lambda=0) inverse-temperature schedule & equal-work step budget (480 swaps)
    best_swsa = {"beta_start": 1.0, "beta_end": 16.0, "max_steps": 480}
    best_swsa_gap = float("inf")
    for bs, be in [(0.5, 10.0), (1.0, 16.0), (2.0, 24.0)]:
        gaps = []
        prev = None
        for idx, (is_start, inst, e0) in enumerate(calib_items):
            if is_start:
                prev = None
            res = solve_swap_sa(
                inst, bit_width=12, use_warm_start=True, prev_full_schedule=prev,
                max_steps=480, beta_start=bs, beta_end=be, seed=900 + idx,
            )
            prev = res.full_schedule
            gaps.append(_eval_gap(inst, e0, res.best_phases))
        mg = float(np.mean(gaps))
        if mg < best_swsa_gap:
            best_swsa_gap = mg
            best_swsa = {"beta_start": bs, "beta_end": be, "max_steps": 480}

    # 3. SA-Warm (lambda>0) annealing range (60 sweeps x 4 reads)
    best_sa = {"beta_start": 0.25, "beta_end": 8.0, "n_sweeps": 60, "n_reads": 4}
    best_sa_score = float("inf")
    for bs, be in [(0.2, 6.0), (0.4, 12.0), (0.8, 18.0)]:
        gaps, valids = [], []
        prev = None
        for idx, (is_start, inst, e0) in enumerate(calib_items):
            if is_start:
                prev = None
            res = solve_sa(
                inst, use_warm_start=True, prev_full_schedule=prev,
                n_sweeps=60, n_reads=4, beta_start=bs, beta_end=be, seed=900 + idx,
            )
            prev = res.full_schedule
            gaps.append(_eval_gap(inst, e0, res.best_phases))
            valids.append(1.0 if res.is_onehot_valid else 0.0)
        score = float(np.mean(gaps)) - 0.5 * float(np.mean(valids))
        if score < best_sa_score:
            best_sa_score = score
            best_sa = {"beta_start": bs, "beta_end": be, "n_sweeps": 60, "n_reads": 4}

    # 4. SQA-PIMC (6 slices x 40 sweeps)
    best_sqa = {"temp_T": 0.18, "gamma_start": 3.0, "gamma_end": 0.02, "trotter_slices": 6, "n_sweeps": 40}
    best_sqa_gap = float("inf")
    for t_val, g_start in [(0.10, 2.5), (0.18, 3.0), (0.25, 4.0)]:
        gaps = []
        for idx, (_, inst, e0) in enumerate(calib_items):
            res = solve_sqa(
                inst, trotter_slices=6, n_sweeps=40, gamma_start=g_start,
                gamma_end=0.02, temp_T=t_val, seed=900 + idx,
            )
            gaps.append(_eval_gap(inst, e0, res.best_phases))
        mg = float(np.mean(gaps))
        if mg < best_sqa_gap:
            best_sqa_gap = mg
            best_sqa = {"temp_T": t_val, "gamma_start": g_start, "gamma_end": 0.02, "trotter_slices": 6, "n_sweeps": 40}

    # 5. Simulated Bifurcation (dSB & bSB step size dt_sb, 24 agents x 120 steps)
    calibrated_sb: dict[str, dict[str, Any]] = {}
    for mode in ("dSB", "bSB"):
        best_dt = 0.45
        best_gap = float("inf")
        for dt_sb in (0.25, 0.35, 0.45, 0.60):
            gaps = []
            for idx, (_, inst, e0) in enumerate(calib_items):
                res = solve_simulated_bifurcation(
                    inst, mode=mode, n_agents=24, n_steps=120, dt_sb=dt_sb, seed=900 + idx
                )
                gaps.append(_eval_gap(inst, e0, res.best_phases))
            mg = float(np.mean(gaps))
            if mg < best_gap:
                best_gap = mg
                best_dt = dt_sb
        calibrated_sb[mode.lower()] = {
            "dt_sb": best_dt, "n_agents": 24, "n_steps": 120, "calib_gap_pct": round(best_gap, 3)
        }

    return {
        "calibration_protocol": "D2_disjoint_heldout_SC3_SC4",
        "test_set_isolated": ["single_SC2", "grid2x2_SC2", "grid4x4_scaled_from_SC2"],
        "n_calib_instances": len(calib_items),
        "tabu": {"tenure": best_tenure, "max_iters": 160, "calib_gap_pct": round(best_tabu_gap, 3)},
        "swap_sa": {**best_swsa, "calib_gap_pct": round(best_swsa_gap, 3)},
        "sa": best_sa,
        "sqa": {**best_sqa, "calib_gap_pct": round(best_sqa_gap, 3)},
        **calibrated_sb,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-auto-sim", action="store_true")
    ap.add_argument(
        "--out-json",
        type=Path,
        default=ROOT / "results" / "experiments" / "tn2_calibrated_params.json",
    )
    args = ap.parse_args()

    cfg = load_config()
    cfg.setdefault("qubo_tabu", {})["eta_wave"] = 0.45
    dt_s = float(cfg.get("simulation", {}).get("decision_interval_s", 5.0))
    state_dir = ROOT / "results" / "state"
    grid_meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")

    calib_items = build_calib_instances(cfg, state_dir, grid_meta, dt_s=dt_s, auto_sim=not args.no_auto_sim)
    print(f"[D2-CALIB] Running grid calibration over {len(calib_items)} held-out SC3/SC4 frames ...")
    params = calibrate_all(calib_items)
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(params, indent=2), encoding="utf-8")
    print(f"[D2-CALIB] Saved calibrated hyperparameters -> {args.out_json}")
    print(json.dumps(params, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
