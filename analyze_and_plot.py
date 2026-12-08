#!/usr/bin/env python
"""Statistical Analysis (Bootstrap 95% CI, Wilcoxon + Holm-Bonferroni) & Publication Figure Suite.

Reads outputs of TN1, TN2, and TN3 in `results/experiments/`, computes rigorous non-parametric
statistics, generates high-resolution (300 DPI) figures in `results/figures/`, and produces
a complete English experimental report in `docs/EXPERIMENT_REPORT.md`.
"""
from __future__ import annotations

import csv
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import wilcoxon

ROOT = Path(__file__).resolve().parent
EXP_DIR = ROOT / "results" / "experiments"
FIG_DIR = ROOT / "results" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def read_csv_rows(path: Path) -> list[dict[str, str]]:
    if not path.is_file():
        return []
    with path.open("r", newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def bootstrap_ci_95(values: list[float], n_boot: int = 5000, seed: int = 42) -> tuple[float, float, float]:
    """Return (mean, ci_low, ci_high) via percentile bootstrap."""
    arr = np.asarray(values, dtype=np.float64)
    if arr.size == 0:
        return 0.0, 0.0, 0.0
    m = float(np.mean(arr))
    if arr.size == 1:
        return m, m, m
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, arr.size, size=(n_boot, arr.size))
    means = np.mean(arr[idx], axis=1)
    lo, hi = np.percentile(means, [2.5, 97.5])
    return m, float(lo), float(hi)


def paired_wilcoxon_holm(
    rows: list[dict[str, str]],
    target_ctrl: str,
    baselines: list[str],
    metric: str,
) -> list[dict[str, Any]]:
    """Run paired two-sided Wilcoxon signed-rank tests with Holm-Bonferroni correction."""
    by_ctrl: dict[str, dict[tuple[str, str], float]] = defaultdict(dict)
    for r in rows:
        key = (r["scenario"], r["seed"])
        by_ctrl[r["controller"]][key] = float(r[metric])

    raw_results = []
    for base in baselines:
        common_keys = sorted(set(by_ctrl[target_ctrl]) & set(by_ctrl[base]))
        if len(common_keys) < 3:
            continue
        x = np.array([by_ctrl[target_ctrl][k] for k in common_keys], dtype=np.float64)
        y = np.array([by_ctrl[base][k] for k in common_keys], dtype=np.float64)
        diff = x - y  # Negative means target_ctrl reduces metric (e.g., lower wait time)
        pct_change = (np.mean(x) - np.mean(y)) / max(1e-9, np.mean(y)) * 100.0
        if np.allclose(diff, 0.0):
            pval = 1.0
        else:
            try:
                _, pval = wilcoxon(x, y, alternative="two-sided", zero_method="wilcox")
                pval = float(pval)
            except ValueError:
                pval = 1.0
        raw_results.append({
            "baseline": base,
            "metric": metric,
            "n_pairs": len(common_keys),
            "target_mean": float(np.mean(x)),
            "baseline_mean": float(np.mean(y)),
            "delta_pct": float(pct_change),
            "p_raw": pval,
        })

    # Apply Holm-Bonferroni step-down adjustment across the family
    m = len(raw_results)
    order = sorted(range(m), key=lambda i: raw_results[i]["p_raw"])
    running_max = 0.0
    for rank, idx in enumerate(order):
        adj = min(1.0, raw_results[idx]["p_raw"] * (m - rank))
        running_max = max(running_max, adj)
        raw_results[idx]["p_holm"] = running_max
        raw_results[idx]["sig_005"] = running_max < 0.05
    return raw_results


def style_axes(ax: plt.Axes) -> None:
    ax.grid(axis="y", linestyle="--", alpha=0.35, zorder=0)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)


# =============================================================================
# Figure 1: TN1 Closed-Loop Traffic & Bus Priority (Grid 2x2)
# =============================================================================
def plot_fig1_tn1(rows: list[dict[str, str]], topology: str) -> Path | None:
    if not rows:
        return None
    scenarios = sorted({r["scenario"] for r in rows})
    ctrl_order = ["fixed", "actuated", "max_pressure", "queue_mpc", "tabu_qubo"]
    ctrl_order = [c for c in ctrl_order if any(r["controller"] == c for r in rows)]
    labels = {
        "fixed": "Fixed-Time",
        "actuated": "Actuated (SUMO)",
        "max_pressure": "Max-Pressure",
        "queue_mpc": "Queue-MPC (Non-QUBO)",
        "tabu_qubo": "FP12-SW-Tabu (Proposed)",
    }
    colors = {
        "fixed": "#7f8c8d",
        "actuated": "#95a5a6",
        "max_pressure": "#3498db",
        "queue_mpc": "#f39c12",
        "tabu_qubo": "#c0392b",
    }

    fig, axes = plt.subplots(1, 3, figsize=(16.5, 5.2), dpi=300)
    metrics_cfg = [
        ("wait_mean_s", "Vehicle Mean Waiting Time (s)", "(a) Overall Vehicle Delay"),
        ("wait_person_mean_s", "Passenger-Weighted Mean Wait (s/person)", "(b) Passenger Delay (Bus-Weighted)"),
        ("bus_wait_mean_s", "Bus Mean Waiting Time (s)", "(c) Bus Priority Performance"),
    ]

    x_base = np.arange(len(scenarios))
    width = 0.78 / max(1, len(ctrl_order))

    for ax, (m_key, ylabel, title) in zip(axes, metrics_cfg):
        for ci, ctrl in enumerate(ctrl_order):
            means, err_lo, err_hi = [], [], []
            for sc in scenarios:
                vals = [float(r[m_key]) for r in rows if r["scenario"] == sc and r["controller"] == ctrl]
                m, lo, hi = bootstrap_ci_95(vals)
                means.append(m)
                err_lo.append(max(0.0, m - lo))
                err_hi.append(max(0.0, hi - m))
            offset = (ci - (len(ctrl_order) - 1) / 2.0) * width
            bars = ax.bar(
                x_base + offset, means, width * 0.92,
                yerr=[err_lo, err_hi], capsize=2.5,
                label=labels.get(ctrl, ctrl),
                color=colors.get(ctrl, "#2c3e50"),
                edgecolor="black" if ctrl == "tabu_qubo" else "none",
                linewidth=1.1 if ctrl == "tabu_qubo" else 0.0,
                zorder=3,
            )
            if ctrl == "tabu_qubo":
                for bx, mv in zip(bars, means):
                    ax.text(bx.get_x() + bx.get_width() / 2.0, mv + max(err_hi) * 0.12 + 0.4,
                            f"{mv:.1f}", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#922b21")
        ax.set_xticks(x_base)
        ax.set_xticklabels(scenarios, fontsize=10, fontweight="bold")
        ax.set_ylabel(ylabel, fontsize=10)
        ax.set_title(title, fontsize=11, fontweight="bold")
        style_axes(ax)

    handles, leg_labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, leg_labels, loc="upper center", ncol=len(ctrl_order), frameon=False, fontsize=9.5, bbox_to_anchor=(0.5, 1.02))
    fig.suptitle(f"TN1: Closed-Loop Mixed Vietnamese Traffic Control ({topology.upper()}, 3 Lanes + Bus Priority)", fontsize=13, fontweight="bold", y=1.08)
    fig.tight_layout()
    out = FIG_DIR / f"fig1_tn1_{topology}_traffic_bus.png"
    fig.savefig(out, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return out


# =============================================================================
# Figure 2: TN2 4-Variant Tabu Ablation & Ising Scaling Across Tier 1-3
# =============================================================================
def plot_fig2_tn2(rows: list[dict[str, str]]) -> Path | None:
    if not rows:
        return None
    fig, axes = plt.subplots(1, 2, figsize=(15.0, 5.4), dpi=300)

    # Panel (a): 4-Variant Tabu Ablation on Tier 2 Grid 2x2
    ablation_solvers = [
        ("Tabu-Vanilla (1bit,Cold)", "Tabu-Vanilla\n(1-bit, Cold)", "#95a5a6"),
        ("Tabu-BitFlip-Warm (1bit)", "+ Warm-Start\n(1-bit, λ>0)", "#7f8c8d"),
        ("Tabu-Swap-Cold (FP12)", "+ Swap-Move\n(λ=0, Random)", "#2980b9"),
        ("Tabu-Swap-Greedy (FP12)", "+ Greedy-Init\n(λ=0, Cold)", "#5dade2"),
        ("FP12-SW-Tabu (Proposed)", "FP12-SW-Tabu\n(Swap+5s Warm, λ=0)", "#c0392b"),
    ]
    t2_map = {r["solver"]: r for r in rows if r["tier"] == "Tier2_Grid2x2_Coupled"}
    ax0 = axes[0]
    gaps = [float(t2_map[k]["opt_gap_mean_pct"]) for k, _, _ in ablation_solvers if k in t2_map]
    lbls = [lb for k, lb, _ in ablation_solvers if k in t2_map]
    cols = [co for k, _, co in ablation_solvers if k in t2_map]
    bars = ax0.bar(np.arange(len(gaps)), gaps, width=0.58, color=cols, edgecolor="black", linewidth=0.8, zorder=3)
    for b, g in zip(bars, gaps):
        ax0.text(b.get_x() + b.get_width() / 2.0, g + 0.6, f"{g:.2f}%", ha="center", va="bottom", fontsize=9.5, fontweight="bold")
    ax0.set_xticks(np.arange(len(gaps)))
    ax0.set_xticklabels(lbls, fontsize=9)
    ax0.set_ylabel("Mean Optimality Gap vs Exact-HiGHS (%)", fontsize=10)
    ax0.set_title("(a) 4-Variant Tabu Ablation (Tier 2 Grid 2×2, N_free ≈ 111)", fontsize=11, fontweight="bold")
    style_axes(ax0)

    # Panel (b): Scaling across Tier 1 -> Tier 2 -> Tier 3 vs Quantum-Inspired Ising Solvers
    ax1 = axes[1]
    tiers = ["Tier1_Single_4ph", "Tier2_Grid2x2_Coupled", "Tier3_Grid4x4_Scaled"]
    tier_labels = ["Tier 1: Single\n(N_free ≈ 28)", "Tier 2: Grid 2×2\n(N_free ≈ 111)", "Tier 3: Grid 4×4\n(N_free ≈ 444)"]
    comp_list = [
        ("FP12-SW-Tabu (Proposed)", "FP12-SW-Tabu (Proposed)", "#c0392b", "o", 2.6),
        ("FP12-Swap-SA (lambda=0)", "FP12-Swap-SA (λ=0)", "#1abc9c", "P", 1.8),
        ("bSB (Goto Ising)", "bSB (Goto Ising)", "#2980b9", "s", 2.0),
        ("dSB (Goto Ising)", "dSB (Goto Ising)", "#8e44ad", "^", 1.8),
        ("SA-Warm", "SA-Warm (λ>0)", "#e67e22", "D", 1.8),
        ("SQA-PIMC (Quantum-Insp)", "SQA-PIMC (Trotter)", "#16a085", "v", 1.8),
    ]
    x_t = np.arange(len(tiers))
    for key, lb, col, mk, lw in comp_list:
        ys = []
        valids = []
        for t in tiers:
            match = [r for r in rows if r["tier"] == t and r["solver"] == key]
            ys.append(float(match[0]["opt_gap_mean_pct"]) if match else np.nan)
            valids.append(float(match[0]["raw_onehot_valid_pct"]) if match else 0.0)
        if all(math.isnan(y) for y in ys):
            continue
        ax1.plot(x_t, ys, marker=mk, linewidth=lw, markersize=7, color=col, label=lb, zorder=4)
        if key in ("FP12-SW-Tabu (Proposed)", "bSB (Goto Ising)"):
            for xi, yi, vi in zip(x_t, ys, valids):
                if not math.isnan(yi):
                    if key == "FP12-SW-Tabu (Proposed)":
                        xy_off = (26, 7) if xi == 0 else (0, -15)
                    else:
                        xy_off = (24, -13) if xi == 0 else (0, 8)
                    ax1.annotate(f"{yi:.1f}% ({vi:.0f}% valid)", (xi, yi),
                                 textcoords="offset points", xytext=xy_off,
                                 ha="center", fontsize=7.5, color=col, fontweight="bold")
    ax1.set_ylim(-6, 95)
    ax1.set_xticks(x_t)
    ax1.set_xticklabels(tier_labels, fontsize=9.5)
    ax1.set_ylabel("Mean Optimality Gap (%) — Lower is Better", fontsize=10)
    ax1.set_title("(b) Scaling: FP-SW-Tabu vs Quantum-Inspired Solvers (25 ms Budget)", fontsize=11, fontweight="bold")
    ax1.legend(loc="upper left", fontsize=8.5, frameon=True)
    style_axes(ax1)

    fig.tight_layout()
    out = FIG_DIR / "fig2_tn2_ablation_and_scaling.png"
    fig.savefig(out, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return out


# =============================================================================
# Figure 3: TN3 FPGA Bit-Width Quantization Study (6-bit -> Float64)
# =============================================================================
def plot_fig3_tn3(rows: list[dict[str, str]]) -> Path | None:
    if not rows:
        return None
    bw_order = ["6-bit", "8-bit", "10-bit", "12-bit", "16-bit", "Float64"]
    x = np.arange(len(bw_order))

    fig, axes = plt.subplots(1, 2, figsize=(15.0, 5.2), dpi=300)

    # Panel (a): Small Physics Coefficient Survival Rate (lambda=0 vs lambda>0)
    ax0 = axes[0]
    surv_nopen = [float(next(r["coeff_survival_pct"] for r in rows if r["bit_width"] == b and r["solver"] == "FP-SW-Tabu (lambda=0)")) for b in bw_order]
    surv_pen = [float(next(r["coeff_survival_pct"] for r in rows if r["bit_width"] == b and r["solver"] == "SA-Warm (lambda>0)")) for b in bw_order]
    w = 0.36
    b1 = ax0.bar(x - w / 2, surv_nopen, w, color="#c0392b", label="Swap-Move Formulation (λ = 0)", edgecolor="black", linewidth=0.7, zorder=3)
    b2 = ax0.bar(x + w / 2, surv_pen, w, color="#7f8c8d", label="Unconstrained QUBO (λ > 0)", edgecolor="black", linewidth=0.7, zorder=3)
    for bar, v in zip(b1, surv_nopen):
        ax0.text(bar.get_x() + bar.get_width() / 2, v + 1.5, f"{v:.1f}%", ha="center", va="bottom", fontsize=7.2, fontweight="bold", color="#922b21")
    for bar, v in zip(b2, surv_pen):
        ax0.text(bar.get_x() + bar.get_width() / 2, v + 1.5, f"{v:.1f}%", ha="center", va="bottom", fontsize=7.2, color="#4d5656")
    ax0.set_xticks(x)
    ax0.set_xticklabels(bw_order, fontsize=9.5, fontweight="bold")
    ax0.set_ylim(0, 114)
    ax0.set_ylabel("Non-Zero Physics Coefficients Preserved (%)", fontsize=10)
    ax0.set_title("(a) Green-Wave & Bus Coefficient Survival vs FPGA Bit-Width", fontsize=11, fontweight="bold")
    ax0.legend(loc="lower right", fontsize=9)
    style_axes(ax0)

    # Panel (b): Optimality Gap vs Bit-Width
    ax1 = axes[1]
    solvers_cfg = [
        ("FP-SW-Tabu (lambda=0)", "FP-SW-Tabu (λ=0, 0 DSP)", "#c0392b", "o", 2.6),
        ("dSB-Ising (lambda>0)", "dSB-Ising (λ>0, DSP heavy)", "#8e44ad", "^", 1.9),
        ("Tabu-BitFlip (lambda>0)", "Tabu-BitFlip (λ>0)", "#2c3e50", "s", 1.8),
        ("FP-Swap-SA (lambda=0)", "FP-Swap-SA (λ=0, PRNG+LUT)", "#2980b9", "d", 1.8),
        ("SA-Warm (lambda>0)", "SA-Warm (λ>0)", "#e67e22", "x", 1.8),
        ("SQA-PIMC (lambda>0)", "SQA-PIMC (λ>0, M×BRAM)", "#16a085", "v", 1.8),
    ]
    for skey, lb, col, mk, lw in solvers_cfg:
        ys = [float(next(r["opt_gap_mean_pct"] for r in rows if r["bit_width"] == b and r["solver"] == skey)) for b in bw_order]
        ax1.plot(x, ys, marker=mk, linewidth=lw, markersize=6.5, color=col, label=lb, zorder=4)
    ax1.axvspan(0.65, 2.35, color="#f9ebea", alpha=0.6, zorder=1, label="Target FPGA Sweet-Spot (8–10 bit)")
    ax1.set_ylim(-2, 74)
    ax1.set_xticks(x)
    ax1.set_xticklabels(bw_order, fontsize=9.5, fontweight="bold")
    ax1.set_ylabel("True Objective Optimality Gap (%) vs Float64 Exact", fontsize=10)
    ax1.set_title("(b) Optimality Degradation under Fixed-Point Quantization (Grid 2×2)", fontsize=11, fontweight="bold")
    ax1.legend(loc="upper right", fontsize=7.8, ncol=2, frameon=True, framealpha=0.92)
    style_axes(ax1)

    fig.tight_layout()
    out = FIG_DIR / "fig3_tn3_fpga_bitwidth.png"
    fig.savefig(out, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return out


# =============================================================================
# Figure 4: Pareto Frontier (Solve Time vs Optimality Gap across Tier 2 & Tier 3)
# =============================================================================
def plot_fig4_pareto(tn2_rows: list[dict[str, str]]) -> Path | None:
    if not tn2_rows:
        return None
    fig, axes = plt.subplots(1, 2, figsize=(14.5, 5.0), dpi=300)
    palette = {
        "Exact-HiGHS": ("#27ae60", "*"),
        "FP12-SW-Tabu (Proposed)": ("#c0392b", "o"),
        "FP12-Swap-SA (lambda=0)": ("#1abc9c", "P"),
        "Tabu-Swap-Cold (FP12)": ("#e74c3c", "p"),
        "Tabu-Vanilla (1bit,Cold)": ("#7f8c8d", "s"),
        "bSB (Goto Ising)": ("#2980b9", "D"),
        "dSB (Goto Ising)": ("#8e44ad", "^"),
        "SA-Warm": ("#e67e22", "X"),
        "SQA-PIMC (Quantum-Insp)": ("#16a085", "v"),
    }
    offsets_t2 = {
        "FP12-SW-Tabu (Proposed)": (8, -14),
        "Tabu-Swap-Cold (FP12)": (10, 4),
        "bSB (Goto Ising)": (-4, 10),
        "Exact-HiGHS": (-44, 10),
        "SQA-PIMC (Quantum-Insp)": (-26, -18),
        "SA-Warm": (-56, -4),
    }
    offsets_t3 = {
        "FP12-SW-Tabu (Proposed)": (10, 8),
        "Tabu-Swap-Cold (FP12)": (10, -14),
        "Exact-HiGHS": (-48, 10),
        "SQA-PIMC (Quantum-Insp)": (8, -8),
        "SA-Warm": (8, 2),
        "dSB (Goto Ising)": (8, 2),
        "bSB (Goto Ising)": (8, 2),
    }
    for ax, (tier_key, title, omap, ymax) in zip(axes, [
        ("Tier2_Grid2x2_Coupled", "(a) Tier 2: Grid 2×2 Coupled (N_free ≈ 111)", offsets_t2, 58),
        ("Tier3_Grid4x4_Scaled", "(b) Tier 3: Grid 4×4 Scaled (N_free ≈ 444)", offsets_t3, 102),
    ]):
        sub = [r for r in tn2_rows if r["tier"] == tier_key and r["solver"] in palette]
        for r in sub:
            sname = r["solver"]
            col, mk = palette[sname]
            t_ms = float(r["solve_ms_mean"])
            gap = float(r["opt_gap_mean_pct"])
            val = float(r["raw_onehot_valid_pct"])
            sz = 180 if sname in ("FP12-SW-Tabu (Proposed)", "Exact-HiGHS") else 95
            ax.scatter(t_ms, gap, s=sz, c=col, marker=mk, edgecolors="black", linewidth=0.8, zorder=5, label=sname)
            short = sname.split(" (")[0]
            xy_o = omap.get(sname, (7, 4))
            ax.annotate(f"{short}\n({val:.0f}% valid)", (t_ms, gap),
                        textcoords="offset points", xytext=xy_o, fontsize=7.6,
                        fontweight="bold" if "FP12-SW-Tabu" in sname else "normal", color=col)
        ax.axvline(25.0, color="#c0392b", linestyle=":", linewidth=1.2, label="25 ms Real-Time Budget")
        ax.set_xscale("log")
        ax.set_ylim(-5, ymax)
        ax.set_xlabel("Mean Solve Time (ms, log scale) — Python CPU Reference", fontsize=9.5)
        ax.set_ylabel("Mean Optimality Gap (%)", fontsize=9.5)
        ax.set_title(title, fontsize=11, fontweight="bold")
        style_axes(ax)

    fig.suptitle("Pareto Frontier: Speed vs Optimality vs Feasibility Validity (Lower-Left is Best)", fontsize=12.5, fontweight="bold", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / "fig4_pareto_speed_optimality.png"
    fig.savefig(out, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return out


def generate_markdown_report(
    tn1_grid: list[dict[str, str]],
    tn1_single: list[dict[str, str]],
    tn2_rows: list[dict[str, str]],
    tn3_rows: list[dict[str, str]],
    figs: list[Path],
) -> Path:
    lines = [
        "# COMPREHENSIVE EXPERIMENTAL RESULTS REPORT",
        "",
        "## Fixed-Point Swap-Move Warm-Start Tabu Search for Bus-Priority Mixed-Traffic Signal Control (SUMO $\\to$ FPGA)",
        "",
    ]

    for topo_label, rows in [("Grid 2×2 (Tier 2 – Primary Network)", tn1_grid), ("Single (Tier 1 – Isolated Intersection)", tn1_single)]:
        if not rows:
            continue
        lines.append(f"### 1. Experiment TN1 – SUMO Closed-Loop Control: {topo_label}")
        lines.append("")
        scenarios = sorted({r["scenario"] for r in rows})
        ctrls = [c for c in ["fixed", "actuated", "max_pressure", "queue_mpc", "tabu_qubo"]
                 if any(r["controller"] == c for r in rows)]
        lines.append("| Scenario | Controller | Seeds | Mean Veh Wait ± 95% CI (s) | Person Wait (s) | Bus Wait (s) | Bus > 60s | Queue (PCU) | Throughput (veh/h) | Teleports |")
        lines.append("| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |")
        for sc in scenarios:
            for c in ctrls:
                sub = [r for r in rows if r["scenario"] == sc and r["controller"] == c]
                if not sub:
                    continue
                mw, lo, hi = bootstrap_ci_95([float(x["wait_mean_s"]) for x in sub])
                mp = float(np.mean([float(x["wait_person_mean_s"]) for x in sub]))
                mb = float(np.mean([float(x["bus_wait_mean_s"]) for x in sub]))
                b60 = float(np.mean([float(x["bus_wait_gt_60"]) for x in sub]))
                mq = float(np.mean([float(x["queue_pcu_mean"]) for x in sub]))
                mt = float(np.mean([float(x["throughput_veh_h"]) for x in sub]))
                tp = int(sum(int(x["teleports_started"]) for x in sub))
                tag = "**FP12-SW-Tabu**" if c == "tabu_qubo" else c
                lines.append(
                    f"| {sc} | {tag} | {len(sub)} | {mw:.2f} [{lo:.2f}, {hi:.2f}] | "
                    f"{mp:.2f} | {mb:.2f} | {b60:.1f} | {mq:.2f} | {mt:.1f} | {tp} |"
                )
        lines.append("")

        # Statistical tests Family A: per-scenario summary + blocked paired Wilcoxon across (Scenario x Seed)
        baselines = [c for c in ["fixed", "actuated", "max_pressure", "queue_mpc"] if c in ctrls]
        if "tabu_qubo" in ctrls and baselines:
            seed_counts = [
                len({r["seed"] for r in rows if r["scenario"] == sc and r["controller"] == "tabu_qubo"})
                for sc in scenarios
            ]
            min_n_sc = min(seed_counts) if seed_counts else 0
            lines.append(f"#### Per-Scenario Comparison & Blocked Paired Tests (`Scenario × Seed` Blocked Wilcoxon + Holm–Bonferroni, {topo_label})")
            lines.append("")
            if min_n_sc < 6:
                lines.append(
                    f"> **Methodological Note (Sample Size):** Current data contains at least `{min_n_sc}` random seeds per scenario (`SC`). "
                    f"Bootstrap 95% CIs on $n < 6$ are descriptive only, and a per-scenario two-sided Wilcoxon test "
                    f"cannot reach $p < 0.05$ when $n < 6$ (at $n=3$, $p_{{\\min}} = 2/2^3 = 0.25$). The table below separates per-scenario outcomes "
                    f"alongside the blocked paired test across all `(Scenario × Seed)` pairs."
                )
                lines.append("")

            lines.append("| Scenario | Baseline vs `FP12-SW-Tabu` | Seeds | Veh Wait Δ% (Wins/Total) | Person Wait Δ% | Bus Wait Δ% | Per-SC Test |")
            lines.append("| :--- | :--- | :---: | :---: | :---: | :---: | :--- |")
            for sc in scenarios:
                sub_sc = [r for r in rows if r["scenario"] == sc]
                for b_ctrl in baselines:
                    t_rows = {r["seed"]: r for r in sub_sc if r["controller"] == "tabu_qubo"}
                    b_rows = {r["seed"]: r for r in sub_sc if r["controller"] == b_ctrl}
                    common_s = sorted(set(t_rows) & set(b_rows))
                    if not common_s:
                        continue
                    tw = np.array([float(t_rows[s]["wait_mean_s"]) for s in common_s])
                    bw_v = np.array([float(b_rows[s]["wait_mean_s"]) for s in common_s])
                    tp = np.array([float(t_rows[s]["wait_person_mean_s"]) for s in common_s])
                    bp = np.array([float(b_rows[s]["wait_person_mean_s"]) for s in common_s])
                    tb = np.array([float(t_rows[s]["bus_wait_mean_s"]) for s in common_s])
                    bb = np.array([float(b_rows[s]["bus_wait_mean_s"]) for s in common_s])
                    dw = (np.mean(tw) - np.mean(bw_v)) / max(1e-9, np.mean(bw_v)) * 100.0
                    dp = (np.mean(tp) - np.mean(bp)) / max(1e-9, np.mean(bp)) * 100.0
                    db = (np.mean(tb) - np.mean(bb)) / max(1e-9, np.mean(bb)) * 100.0
                    wins_w = int(np.sum(tw < bw_v))
                    if len(common_s) >= 6:
                        _, p_sc = wilcoxon(tw, bw_v, alternative="two-sided", zero_method="wilcox")
                        sc_stat = f"p={p_sc:.4g}"
                    else:
                        sc_stat = f"Descriptive ($n={len(common_s)} < 6$)"
                    lines.append(
                        f"| {sc} | `{b_ctrl}` | {len(common_s)} | {dw:+.2f}% ({wins_w}/{len(common_s)}) | "
                        f"{dp:+.2f}% | {db:+.2f}% | {sc_stat} |"
                    )
            lines.append("")

            lines.append("| Metric (Blocked Scenario × Seed) | Baseline vs `FP12-SW-Tabu` | Pairs | `FP12-SW-Tabu` | Baseline | Delta (%) | $p_{\\text{raw}}$ | $p_{\\text{Holm}}$ | Sig. ($\\alpha=0.05$) |")
            lines.append("| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |")
            for met_key, met_lbl in [
                ("wait_mean_s", "Mean Veh Wait (s)"),
                ("wait_person_mean_s", "Person Wait (s)"),
                ("bus_wait_mean_s", "Bus Wait (s)"),
            ]:
                res = paired_wilcoxon_holm(rows, "tabu_qubo", baselines, met_key)
                for r in res:
                    sig_str = "YES" if r["sig_005"] else "No"
                    lines.append(
                        f"| {met_lbl} | `{r['baseline']}` | {r['n_pairs']} | {r['target_mean']:.2f} | "
                        f"{r['baseline_mean']:.2f} | {r['delta_pct']:+.2f}% | {r['p_raw']:.4g} | {r['p_holm']:.4g} | **{sig_str}** |"
                    )
            lines.append("")

    if tn2_rows:
        lines.append("### 2. Experiment TN2 – 4-Variant Tabu Ablation & Ising/Quantum Solver Benchmark")
        lines.append("")
        lines.append("| Scale Tier | Solver | Mean $N_{\\text{free}}$ | Optimality Gap (%) | Raw One-Hot Valid (%) | Mean Solve Time (ms) |")
        lines.append("| :--- | :--- | :---: | :---: | :---: | :---: |")
        for r in tn2_rows:
            s_disp = f"**{r['solver']}**" if "Proposed" in r["solver"] else r["solver"]
            lines.append(
                f"| {r['tier']} | {s_disp} | {r['n_free_mean']} | {r['opt_gap_mean_pct']}% | "
                f"{r['raw_onehot_valid_pct']}% | {r['solve_ms_mean']} |"
            )
        lines.append("")

    if tn3_rows:
        lines.append("### 3. Experiment TN3 – Fixed-Point Bit-Width Quantization Study for FPGA (Grid 2×2)")
        lines.append("")
        lines.append("| Bit-Width | Solver | Small-Coeff Survival (%) | $G$ Register Width | One-Hot Valid (%) | Optimality Gap (%) |")
        lines.append("| :---: | :--- | :---: | :---: | :---: | :---: |")
        for r in tn3_rows:
            s_disp = f"**{r['solver']}**" if "FP-SW-Tabu" in r["solver"] else r["solver"]
            lines.append(
                f"| {r['bit_width']} | {s_disp} | {r['coeff_survival_pct']}% | {r['fpga_G_reg_bits']} bit | "
                f"{r['raw_onehot_valid_pct']}% | {r['opt_gap_mean_pct']}% |"
            )
        lines.append("")

    if figs:
        lines.append("### 4. Exported Figures Index (300 DPI)")
        lines.append("")
        for fp in figs:
            try:
                rel_fp = fp.relative_to(ROOT).as_posix()
            except ValueError:
                rel_fp = f"results/figures/{fp.name}"
            lines.append(f"- `{fp.name}` (`{rel_fp}`)")
        lines.append("")

    content = "\n".join(lines) + "\n"
    docs_report = ROOT / "docs" / "EXPERIMENT_REPORT.md"
    docs_report.parent.mkdir(parents=True, exist_ok=True)
    docs_report.write_text(content, encoding="utf-8")
    return docs_report


def main() -> int:
    tn1_grid = read_csv_rows(EXP_DIR / "tn1_grid2x2_comparison.csv")
    tn1_single = read_csv_rows(EXP_DIR / "tn1_single_comparison.csv")
    tn2_rows = read_csv_rows(EXP_DIR / "tn2_solver_ablation_benchmark.csv")
    tn3_rows = read_csv_rows(EXP_DIR / "tn3_fpga_bitwidth_study.csv")

    figs: list[Path] = []
    for fn, args in [
        (plot_fig1_tn1, (tn1_grid, "grid2x2")),
        (plot_fig1_tn1, (tn1_single, "single")),
        (plot_fig2_tn2, (tn2_rows,)),
        (plot_fig3_tn3, (tn3_rows,)),
        (plot_fig4_pareto, (tn2_rows,)),
    ]:
        out = fn(*args)
        if out is not None:
            figs.append(out)
            print(f"[PLOT] Generated {out}")

    rep = generate_markdown_report(tn1_grid, tn1_single, tn2_rows, tn3_rows, figs)
    print(f"[REPORT] Generated {rep}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
