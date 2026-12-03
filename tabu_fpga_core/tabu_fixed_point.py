"""Bit-Accurate Fixed-Point Swap-Move Warm-Start Tabu Search + Ablation Variants.

Hardware correspondence:
- Zero multiplications inside the iteration loop (`dE = G[ib] - G[ia]`, `G += J[:, ib] - J[:, ia]`).
- Deterministic index-priority tie-breaking (no PRNG required in RTL).
- Closed over the feasible one-hot subspace (100% valid schedules, lambda = 0).
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any

import numpy as np

from .quantizer import QuantizedIsingModel, SparseAdjacencyTable, build_sparse_adjacency, quantize_model
from .qubo_builder import ClampedQUBOInstance


@dataclass
class TabuSolveResult:
    variant: str
    best_bits: np.ndarray                # int32[N_free]
    best_phases: np.ndarray              # int32[M_slot]
    best_energy_obj_float: float         # True continuous H_obj(x) (comparable across all solvers!)
    best_energy_full_float: float        # True continuous H_total(x) (with lambda penalty if violated)
    best_energy_internal: float | int    # Internal integer or float energy optimized by solver
    is_onehot_valid: bool
    iterations_run: int
    solve_time_ms: float
    full_schedule: dict[str, list[int]]  # jid -> K-slot 0-based schedule
    overflow_checked: bool = False
    overflow_violations: int = 0
    peak_abs_G: int = 0
    peak_abs_dE: int = 0
    peak_abs_E: int = 0
    register_widths: dict[str, int] | None = None


def _signed_limits(bits: int) -> tuple[int, int]:
    half = 1 << (bits - 1)
    return -half, half - 1


def shift_warm_start(
    prev_full_schedule: dict[str, list[int]] | None,
    inst: ClampedQUBOInstance,
) -> np.ndarray:
    """Build initial active_phases[0..M_slot-1] by shifting previous K-slot schedule left by 1 slot."""
    m_slots = len(inst.slot_blocks)
    init_phases = np.zeros(m_slots, dtype=np.int32)
    if m_slots == 0:
        return init_phases

    for s, (jid, k_1based) in enumerate(inst.slot_blocks):
        if prev_full_schedule and jid in prev_full_schedule:
            prev_list = prev_full_schedule[jid]
            # Shift left by 1: current slot k corresponds to previous slot k+1 (0-based index k)
            src_idx = min(len(prev_list) - 1, k_1based)
            init_phases[s] = int(prev_list[src_idx]) % inst.n_phases
        else:
            # Cold deterministic fallback: greedy highest single-slot benefit B_{u,p}
            b_vec = inst.phase_benefits.get(jid)
            if b_vec is not None and len(b_vec) == inst.n_phases:
                init_phases[s] = int(np.argmax(b_vec))
            else:
                init_phases[s] = int(inst.locked_phase_by_node[jid])
    return init_phases


def solve_fp_swap_tabu(
    inst: ClampedQUBOInstance,
    bit_width: int | None = 12,
    use_warm_start: bool = True,
    prev_full_schedule: dict[str, list[int]] | None = None,
    max_iters: int = 160,
    tenure: int | None = None,
    time_limit_ms: float | None = None,
    seed: int = 42,
    enforce_register_widths: bool = True,
    use_sparse_update: bool = False,
    cold_init_mode: str = "greedy",
    patience: int | None = None,
    stagnation_perturb: int = 0,
) -> TabuSolveResult:
    """Run Fixed-Point (or Float64 if bit_width is None) Swap-Move Tabu Search (lambda = 0)."""
    if cold_init_mode not in ("greedy", "random"):
        raise ValueError(f"cold_init_mode must be 'greedy' or 'random', got {cold_init_mode!r}")

    m_slots = len(inst.slot_blocks)
    P = inst.n_phases
    variant = (
        f"{'FP' + str(bit_width) if bit_width else 'Float'}-"
        f"Swap-{'Warm' if use_warm_start else f'Cold-{cold_init_mode.title()}'}-Tabu"
    )
    if m_slots == 0:
        empty = np.zeros(0, dtype=np.int32)
        return TabuSolveResult(
            variant=variant, best_bits=empty, best_phases=empty,
            best_energy_obj_float=inst.offset_obj, best_energy_full_float=inst.offset_obj,
            best_energy_internal=0, is_onehot_valid=True, iterations_run=0,
            solve_time_ms=0.0, full_schedule=inst.reconstruct_full_schedule(empty),
            overflow_checked=(bit_width is not None and enforce_register_widths),
        )

    # Prepare initial feasible phase vector, cleanly separating temporal warm-start from cold greedy/random
    if use_warm_start and prev_full_schedule is not None:
        active_phase = shift_warm_start(prev_full_schedule, inst)
    elif cold_init_mode == "greedy":
        active_phase = shift_warm_start(None, inst)
    else:
        rng = np.random.default_rng(seed)
        active_phase = rng.integers(0, P, size=m_slots, dtype=np.int32)

    qmod: QuantizedIsingModel | None = None
    reg_widths: dict[str, int] | None = None
    lim_G = (0, 0)
    lim_dE = (0, 0)
    lim_E = (0, 0)
    if bit_width is not None:
        qmod = quantize_model(inst, bit_width=bit_width, include_onehot_penalty=False)
        q_vec = qmod.q_int
        J_mat = qmod.J_int
        reg_widths = {
            "B": bit_width,
            "B_G": qmod.recommended_G_bits,
            "B_dE": qmod.recommended_dE_bits,
            "B_E": qmod.recommended_E_bits,
        }
        lim_G = _signed_limits(qmod.recommended_G_bits)
        lim_dE = _signed_limits(qmod.recommended_dE_bits)
        lim_E = _signed_limits(qmod.recommended_E_bits)
    else:
        q_vec = inst.q_obj
        J_mat = inst.J_obj

    L_tenure = int(tenure) if tenure is not None else max(4, min(12, m_slots // 2 + 2))
    slot_offsets = np.arange(m_slots, dtype=np.int32) * P
    sparse_tbl: SparseAdjacencyTable | None = (
        build_sparse_adjacency(J_mat) if use_sparse_update else None
    )
    overflow_checked = (bit_width is not None and enforce_register_widths)
    overflow_violations = 0
    peak_G = 0
    peak_dE = 0
    peak_E = 0

    t0 = time.perf_counter()
    x = np.zeros(inst.n_free, dtype=np.int64 if bit_width else np.float64)
    x[slot_offsets + active_phase] = 1

    # Initial local fields G_i = q_i + sum_j J_{ij} x_j
    G = q_vec + (J_mat @ x)
    if bit_width is not None:
        E_curr: Any = int(np.dot(q_vec, x)) + int(x @ J_mat @ x) // 2
        if overflow_checked:
            g_min_obs, g_max_obs = int(np.min(G)), int(np.max(G))
            peak_G = max(peak_G, abs(g_min_obs), abs(g_max_obs))
            peak_E = max(peak_E, abs(int(E_curr)))
            if g_min_obs < lim_G[0] or g_max_obs > lim_G[1]:
                overflow_violations += 1
                raise OverflowError(f"Initial G out of {reg_widths['B_G']}-bit signed range {lim_G}: [{g_min_obs}, {g_max_obs}]")
            if not (lim_E[0] <= int(E_curr) <= lim_E[1]):
                overflow_violations += 1
                raise OverflowError(f"Initial E out of {reg_widths['B_E']}-bit signed range {lim_E}: {E_curr}")
    else:
        E_curr = float(np.dot(q_vec, x) + 0.5 * (x @ J_mat @ x))

    E_best = E_curr
    best_phase = active_phase.copy()
    tabu_timer = np.zeros((m_slots, P), dtype=np.int32)
    visit_count = np.zeros((m_slots, P), dtype=np.int32)
    visit_count[np.arange(m_slots), active_phase] = 1

    iters_done = 0
    no_improve_iters = 0
    cand_mask = np.ones((m_slots, P), dtype=bool)

    for it in range(1, max_iters + 1):
        if time_limit_ms is not None and (it & 7) == 0:
            if (time.perf_counter() - t0) * 1000.0 >= time_limit_ms:
                break

        # Vectorized parallel evaluation of all M_slot * P swaps (exact hardware mirror!)
        G_2d = G.reshape(m_slots, P)
        G_active = G_2d[np.arange(m_slots), active_phase][:, None]
        dE_mat = G_2d - G_active  # Pure subtraction: zero multiplications!

        cand_mask[:] = True
        cand_mask[np.arange(m_slots), active_phase] = False

        is_tabu = tabu_timer > 0
        if bit_width is not None:
            e_cand_mat = E_curr + dE_mat
            if overflow_checked:
                de_min_obs, de_max_obs = int(np.min(dE_mat)), int(np.max(dE_mat))
                ec_min_obs, ec_max_obs = int(np.min(e_cand_mat)), int(np.max(e_cand_mat))
                peak_dE = max(peak_dE, abs(de_min_obs), abs(de_max_obs))
                peak_E = max(peak_E, abs(ec_min_obs), abs(ec_max_obs))
                if de_min_obs < lim_dE[0] or de_max_obs > lim_dE[1]:
                    overflow_violations += 1
                    raise OverflowError(f"dE overflow at iter {it}: [{de_min_obs}, {de_max_obs}] not in {lim_dE}")
                if ec_min_obs < lim_E[0] or ec_max_obs > lim_E[1]:
                    overflow_violations += 1
                    raise OverflowError(f"E_cand overflow at iter {it}: [{ec_min_obs}, {ec_max_obs}] not in {lim_E}")
            aspiration = e_cand_mat < E_best
        else:
            aspiration = (E_curr + dE_mat) < (E_best - 1e-12)

        # Deterministic least-visited escape move if trapped in a plateau for `stagnation_perturb` steps
        if (
            stagnation_perturb > 0
            and no_improve_iters > 0
            and (no_improve_iters % stagnation_perturb) == 0
            and P > 1
        ):
            masked_vis = np.where(cand_mask, visit_count, 1 << 30)
            flat_idx = int(np.argmin(masked_vis))
            s_star, b_star = divmod(flat_idx, P)
            dE_star = dE_mat[s_star, b_star]
        else:
            admissible = cand_mask & ((~is_tabu) | aspiration)
            if np.any(admissible):
                huge = (1 << 60) if bit_width is not None else np.inf
                masked_dE = np.where(admissible, dE_mat, huge)
                # np.argmin on flattened C-order array performs deterministic (s, b) priority tie-breaking!
                flat_idx = int(np.argmin(masked_dE))
                s_star, b_star = divmod(flat_idx, P)
                dE_star = dE_mat[s_star, b_star]
            else:
                # Least-remaining tabu timer fallback among non-active phases
                masked_timer = np.where(cand_mask, tabu_timer, 1 << 30)
                flat_idx = int(np.argmin(masked_timer))
                s_star, b_star = divmod(flat_idx, P)
                dE_star = dE_mat[s_star, b_star]

        a_star = int(active_phase[s_star])
        ia = int(slot_offsets[s_star] + a_star)
        ib = int(slot_offsets[s_star] + b_star)

        # Parallel field update: O(d_max) sparse ELLPACK update or O(N_free) dense column diff
        active_phase[s_star] = b_star
        visit_count[s_star, b_star] += 1
        E_curr = E_curr + dE_star
        if sparse_tbl is not None:
            da = int(sparse_tbl.degrees[ia])
            if da > 0:
                G[sparse_tbl.nbr_idx[ia, :da]] -= sparse_tbl.nbr_val[ia, :da]
            db = int(sparse_tbl.degrees[ib])
            if db > 0:
                G[sparse_tbl.nbr_idx[ib, :db]] += sparse_tbl.nbr_val[ib, :db]
        else:
            G = G + J_mat[:, ib] - J_mat[:, ia]
        if overflow_checked:
            g_min_obs, g_max_obs = int(np.min(G)), int(np.max(G))
            peak_G = max(peak_G, abs(g_min_obs), abs(g_max_obs))
            peak_E = max(peak_E, abs(int(E_curr)))
            if g_min_obs < lim_G[0] or g_max_obs > lim_G[1]:
                overflow_violations += 1
                raise OverflowError(f"G update overflow at iter {it}: [{g_min_obs}, {g_max_obs}] not in {lim_G}")

        np.maximum(0, tabu_timer - 1, out=tabu_timer)
        tabu_timer[s_star, a_star] = L_tenure
        iters_done = it

        improved = (E_curr < E_best) if bit_width is not None else (E_curr < E_best - 1e-12)
        if improved:
            E_best = E_curr
            best_phase = active_phase.copy()
            no_improve_iters = 0
        else:
            no_improve_iters += 1
            if patience is not None and no_improve_iters >= patience:
                break

    solve_ms = (time.perf_counter() - t0) * 1000.0
    best_bits = inst.phases_to_bits(best_phase)
    e_obj = inst.eval_obj(best_bits)
    e_full = inst.eval_full(best_bits)

    return TabuSolveResult(
        variant=variant,
        best_bits=best_bits,
        best_phases=best_phase,
        best_energy_obj_float=e_obj,
        best_energy_full_float=e_full,
        best_energy_internal=E_best,
        is_onehot_valid=True,
        iterations_run=iters_done,
        solve_time_ms=solve_ms,
        full_schedule=inst.reconstruct_full_schedule(best_phase),
        overflow_checked=overflow_checked,
        overflow_violations=overflow_violations,
        peak_abs_G=peak_G,
        peak_abs_dE=peak_dE,
        peak_abs_E=peak_E,
        register_widths=reg_widths,
    )


def solve_tabu_bitflip(
    inst: ClampedQUBOInstance,
    bit_width: int | None = None,
    use_warm_start: bool = False,
    prev_full_schedule: dict[str, list[int]] | None = None,
    max_iters: int = 300,
    n_restarts: int = 1,
    tenure: int | None = None,
    time_limit_ms: float | None = None,
    seed: int = 42,
) -> TabuSolveResult:
    """1-bit flip Tabu Search on full QUBO (with lambda > 0), for Ablation (Tabu-Vanilla & Tabu-Warm)."""
    n = inst.n_free
    variant = (
        f"{'FP' + str(bit_width) if bit_width else 'Float'}-"
        f"BitFlip-{'Warm' if use_warm_start else 'Vanilla'}-Tabu"
    )
    if n == 0:
        empty = np.zeros(0, dtype=np.int32)
        return TabuSolveResult(
            variant=variant, best_bits=empty, best_phases=empty,
            best_energy_obj_float=inst.offset_obj, best_energy_full_float=inst.offset_full,
            best_energy_internal=0, is_onehot_valid=True, iterations_run=0,
            solve_time_ms=0.0, full_schedule=inst.reconstruct_full_schedule(empty),
        )

    if bit_width is not None:
        qmod = quantize_model(inst, bit_width=bit_width, include_onehot_penalty=True)
        q_vec = qmod.q_int.astype(np.float64)
        J_mat = qmod.J_int.astype(np.float64)
    else:
        q_vec = inst.q_full
        J_mat = inst.J_full

    rng = np.random.default_rng(seed)
    L_tenure = int(tenure) if tenure is not None else max(5, n // 6)
    t0 = time.perf_counter()

    best_x = np.zeros(n, dtype=np.int32)
    best_e = np.inf
    total_iters = 0

    for r in range(max(1, n_restarts)):
        if r == 0 and use_warm_start:
            init_p = shift_warm_start(prev_full_schedule, inst)
            x = inst.phases_to_bits(init_p).astype(np.float64)
        else:
            x = rng.integers(0, 2, size=n).astype(np.float64)

        G = q_vec + (J_mat @ x)
        e = float(np.dot(q_vec, x) + 0.5 * (x @ J_mat @ x))
        run_best_e = e
        run_best_x = x.copy()
        tabu_until = np.zeros(n, dtype=np.int32)

        for it in range(1, max_iters + 1):
            if time_limit_ms is not None and (it & 7) == 0:
                if (time.perf_counter() - t0) * 1000.0 >= time_limit_ms:
                    break
            flip = 1.0 - 2.0 * x
            delta = flip * G
            allowed = (tabu_until < it) | ((e + delta) < (run_best_e - 1e-12))
            if not np.any(allowed):
                allowed[:] = True
            cand = np.where(allowed, delta, np.inf)
            chosen = int(np.argmin(cand))

            G = G + flip[chosen] * J_mat[:, chosen]
            x[chosen] = 1.0 - x[chosen]
            e += float(delta[chosen])
            tabu_until[chosen] = it + L_tenure
            total_iters += 1

            if e < run_best_e - 1e-12:
                run_best_e = e
                run_best_x = x.copy()

        if run_best_e < best_e:
            best_e = run_best_e
            best_x = run_best_x.astype(np.int32)

    solve_ms = (time.perf_counter() - t0) * 1000.0
    valid = inst.is_onehot_valid(best_x)
    m_slots = len(inst.slot_blocks)
    # Repair any violated slots using the same highest-benefit tie-breaking as ising_competitors._decode_result
    mat = best_x.reshape(m_slots, inst.n_phases)
    phases = np.zeros(m_slots, dtype=np.int32)
    for s, (jid, _) in enumerate(inst.slot_blocks):
        on = np.flatnonzero(mat[s])
        if len(on) == 1:
            phases[s] = int(on[0])
        else:
            b_vec = inst.phase_benefits.get(jid, np.zeros(inst.n_phases))
            cands = on if len(on) > 0 else np.arange(inst.n_phases)
            phases[s] = int(max(cands, key=lambda p: float(b_vec[p])))

    return TabuSolveResult(
        variant=variant,
        best_bits=best_x,
        best_phases=phases,
        best_energy_obj_float=inst.eval_obj(best_x),
        best_energy_full_float=inst.eval_full(best_x),
        best_energy_internal=best_e,
        is_onehot_valid=valid,
        iterations_run=total_iters,
        solve_time_ms=solve_ms,
        full_schedule=inst.reconstruct_full_schedule(phases),
    )
