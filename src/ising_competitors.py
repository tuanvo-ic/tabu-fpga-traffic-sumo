"""Benchmark Suite of Classical, Exact MILP, and Quantum-Inspired Ising/QUBO Solvers.

Includes:
1. Exact Constrained MILP (`scipy.optimize.milp` HiGHS C++ branch-and-cut) -> true ground-state E_0.
2. Simulated Annealing (`SA`, single-bit flip with lambda > 0, supporting Cold & Warm-Start).
3. Fixed-Point Swap-SA (`FP-Swap-SA`, lambda = 0, fair same-subspace hardware competitor to FP-SW-Tabu).
4. Simulated Quantum Annealing (`SQA`, Suzuki-Trotter Path-Integral Monte Carlo with transverse field).
5. Simulated Bifurcation (`dSB` & `bSB`, Goto et al., 2021 adiabatic Kerr-nonlinear oscillator dynamics).

All solvers support optional fixed-point B-bit quantization for Experiment TN3 (FPGA Bit-Width Study).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.optimize import LinearConstraint, Bounds, milp
from scipy.sparse import csc_matrix

from tabu_fpga_core.quantizer import quantize_model
from tabu_fpga_core.qubo_builder import ClampedQUBOInstance
from tabu_fpga_core.tabu_fixed_point import shift_warm_start


@dataclass
class CompetitorResult:
    solver_name: str
    best_bits: np.ndarray
    best_phases: np.ndarray
    energy_obj_float: float          # True H_obj(x) when valid; penalized if invalid
    energy_full_float: float         # True H_total(x) = H_obj(x) + H_onehot(x)
    is_onehot_valid: bool
    steps_run: int
    solve_time_ms: float
    full_schedule: dict[str, list[int]]


def _prepare_qubo_matrices(
    inst: ClampedQUBOInstance,
    bit_width: int | None,
    include_onehot: bool,
) -> tuple[np.ndarray, np.ndarray]:
    if bit_width is not None:
        qm = quantize_model(inst, bit_width=bit_width, include_onehot_penalty=include_onehot)
        return qm.q_int.astype(np.float64), qm.J_int.astype(np.float64)
    if include_onehot:
        return inst.q_full.copy(), inst.J_full.copy()
    return inst.q_obj.copy(), inst.J_obj.copy()


def _qubo_to_ising(q_vec: np.ndarray, J_mat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Exact transformation x_i = (1 + sigma_i)/2 from QUBO (q, J) to Ising (h, W)."""
    h_ising = 0.5 * q_vec + 0.25 * np.sum(J_mat, axis=1)
    W_ising = 0.25 * J_mat
    return h_ising, W_ising


def _decode_result(
    name: str,
    inst: ClampedQUBOInstance,
    best_x: np.ndarray,
    steps: int,
    solve_ms: float,
) -> CompetitorResult:
    valid = inst.is_onehot_valid(best_x)
    m_slots = len(inst.slot_blocks)
    if m_slots > 0:
        mat = best_x.reshape(m_slots, inst.n_phases)
        # If solver violated one-hot, repair by picking active bit with highest benefit
        phases = np.zeros(m_slots, dtype=np.int32)
        for s, (jid, _) in enumerate(inst.slot_blocks):
            on = np.flatnonzero(mat[s])
            if len(on) == 1:
                phases[s] = int(on[0])
            else:
                b_vec = inst.phase_benefits.get(jid, np.zeros(inst.n_phases))
                cands = on if len(on) > 0 else np.arange(inst.n_phases)
                phases[s] = int(max(cands, key=lambda p: float(b_vec[p])))
    else:
        phases = np.zeros(0, dtype=np.int32)

    return CompetitorResult(
        solver_name=name,
        best_bits=best_x.astype(np.int32),
        best_phases=phases,
        energy_obj_float=inst.eval_obj(best_x),
        energy_full_float=inst.eval_full(best_x),
        is_onehot_valid=valid,
        steps_run=steps,
        solve_time_ms=solve_ms,
        full_schedule=inst.reconstruct_full_schedule(phases),
    )


# =============================================================================
# 1. Exact Global Optimum via HiGHS Branch-and-Cut MILP (McCormick Linearization)
# =============================================================================
def solve_exact_milp(
    inst: ClampedQUBOInstance,
    time_limit_ms: float = 2000.0,
) -> CompetitorResult:
    """Find provable global optimum E_0 over valid one-hot schedules using HiGHS C++ MILP."""
    t0 = time.perf_counter()
    n = inst.n_free
    m_slots = len(inst.slot_blocks)
    P = inst.n_phases
    if n == 0:
        return _decode_result("Exact-HiGHS", inst, np.zeros(0, dtype=np.int32), 0, 0.0)

    pairs_i, pairs_j = np.nonzero(np.triu(np.abs(inst.J_obj) > 1e-12, k=1))
    n_pairs = len(pairs_i)
    n_vars = n + n_pairs

    c = np.zeros(n_vars, dtype=np.float64)
    c[:n] = inst.q_obj
    for k in range(n_pairs):
        c[n + k] = inst.J_obj[pairs_i[k], pairs_j[k]]

    integrality = np.zeros(n_vars, dtype=np.int32)
    integrality[:n] = 1  # x_i binary; z_{ij} in [0, 1] automatically integral at binary x

    rows, cols, vals = [], [], []
    lb_list, ub_list = [], []
    row_id = 0

    # One-hot equality per slot block: sum_{p} x_{s,p} == 1
    for s in range(m_slots):
        for p in range(P):
            rows.append(row_id)
            cols.append(s * P + p)
            vals.append(1.0)
        lb_list.append(1.0)
        ub_list.append(1.0)
        row_id += 1

    # Fortet-McCormick linearization for each nonzero pair (i, j)
    for k in range(n_pairs):
        i, j = int(pairs_i[k]), int(pairs_j[k])
        zk = n + k
        # z - x_i <= 0
        rows.extend([row_id, row_id]); cols.extend([zk, i]); vals.extend([1.0, -1.0])
        lb_list.append(-np.inf); ub_list.append(0.0); row_id += 1
        # z - x_j <= 0
        rows.extend([row_id, row_id]); cols.extend([zk, j]); vals.extend([1.0, -1.0])
        lb_list.append(-np.inf); ub_list.append(0.0); row_id += 1
        # x_i + x_j - z <= 1
        rows.extend([row_id, row_id, row_id]); cols.extend([i, j, zk]); vals.extend([1.0, 1.0, -1.0])
        lb_list.append(-np.inf); ub_list.append(1.0); row_id += 1

    A_mat = csc_matrix((vals, (rows, cols)), shape=(row_id, n_vars))
    constraints = LinearConstraint(A_mat, lb_list, ub_list)
    bounds = Bounds(np.zeros(n_vars), np.ones(n_vars))
    res = milp(
        c=c,
        integrality=integrality,
        bounds=bounds,
        constraints=constraints,
        options={"time_limit": max(0.01, time_limit_ms / 1000.0)},
    )
    solve_ms = (time.perf_counter() - t0) * 1000.0
    if res.x is not None:
        best_x = np.rint(res.x[:n]).astype(np.int32)
    else:
        best_x = inst.phases_to_bits(shift_warm_start(None, inst))
    return _decode_result("Exact-HiGHS", inst, best_x, 1, solve_ms)


# =============================================================================
# 2. Classical Simulated Annealing (1-Bit Flip QUBO, Cold or Warm-Start)
# =============================================================================
def solve_sa(
    inst: ClampedQUBOInstance,
    bit_width: int | None = None,
    use_warm_start: bool = False,
    prev_full_schedule: dict[str, list[int]] | None = None,
    n_sweeps: int = 80,
    n_reads: int = 4,
    beta_start: float = 0.25,
    beta_end: float = 8.0,
    time_limit_ms: float | None = None,
    seed: int = 42,
) -> CompetitorResult:
    name = f"{'FP' + str(bit_width) + '-' if bit_width else ''}SA-{'Warm' if use_warm_start else 'Cold'}"
    n = inst.n_free
    if n == 0:
        return _decode_result(name, inst, np.zeros(0, dtype=np.int32), 0, 0.0)

    q_vec, J_mat = _prepare_qubo_matrices(inst, bit_width=bit_width, include_onehot=True)
    scale = max(1e-9, float(np.max(np.abs(q_vec))), float(np.max(np.abs(J_mat))) if J_mat.size else 0.0)
    q_norm = q_vec / scale
    J_norm = J_mat / scale

    R = max(1, int(n_reads))
    sweeps = max(2, int(n_sweeps))
    rng = np.random.default_rng(seed)
    betas = np.geomspace(max(1e-3, beta_start), max(beta_start + 1e-2, beta_end), sweeps)

    t0 = time.perf_counter()
    # Vectorize across all R parallel SA chains to eliminate per-spin Python overhead
    X = rng.integers(0, 2, size=(R, n)).astype(np.float64)
    if use_warm_start:
        X[0] = inst.phases_to_bits(shift_warm_start(prev_full_schedule, inst)).astype(np.float64)

    G = q_norm[None, :] + (X @ J_norm)  # [R, n]
    e = (X @ q_norm) + 0.5 * np.sum((X @ J_norm) * X, axis=1)  # [R]
    min_r = int(np.argmin(e))
    best_e = float(e[min_r])
    best_x = X[min_r].astype(np.int32)
    sweeps_done = 0
    J_rows = [J_norm[i] for i in range(n)]

    for beta in betas:
        if time_limit_ms is not None and (sweeps_done & 3) == 0:
            if (time.perf_counter() - t0) * 1000.0 >= time_limit_ms:
                break
        order = rng.permutation(n)
        log_u = np.log(np.maximum(1e-300, rng.random((R, n))))
        for idx_pos in range(n):
            i = int(order[idx_pos])
            flip = 1.0 - 2.0 * X[:, i]
            dE = flip * G[:, i]
            acc = (dE <= 0.0) | (-beta * dE >= log_u[:, idx_pos])
            if np.any(acc):
                idx_acc = np.flatnonzero(acc)
                f_acc = flip[idx_acc]
                X[idx_acc, i] = 1.0 - X[idx_acc, i]
                e[idx_acc] += dE[idx_acc]
                G[idx_acc] += f_acc[:, None] * J_rows[i][None, :]
                cur_min_r = int(np.argmin(e))
                if float(e[cur_min_r]) < best_e:
                    best_e = float(e[cur_min_r])
                    best_x = X[cur_min_r].astype(np.int32)
        sweeps_done += 1

    solve_ms = (time.perf_counter() - t0) * 1000.0
    return _decode_result(name, inst, best_x, sweeps_done * R * n, solve_ms)


# =============================================================================
# 3. Fixed-Point Swap-SA (lambda = 0, fair same-subspace competitor for TN3)
# =============================================================================
def solve_swap_sa(
    inst: ClampedQUBOInstance,
    bit_width: int | None = 12,
    use_warm_start: bool = True,
    prev_full_schedule: dict[str, list[int]] | None = None,
    max_steps: int = 200,
    beta_start: float = 0.8,
    beta_end: float = 12.0,
    time_limit_ms: float | None = None,
    seed: int = 42,
) -> CompetitorResult:
    name = f"{'FP' + str(bit_width) if bit_width else 'Float'}-Swap-SA"
    m_slots = len(inst.slot_blocks)
    P = inst.n_phases
    if m_slots == 0:
        return _decode_result(name, inst, np.zeros(0, dtype=np.int32), 0, 0.0)

    q_vec, J_mat = _prepare_qubo_matrices(inst, bit_width=bit_width, include_onehot=False)
    scale = max(1e-9, float(np.max(np.abs(q_vec))), float(np.max(np.abs(J_mat))) if J_mat.size else 0.0)
    rng = np.random.default_rng(seed)

    if use_warm_start:
        active = shift_warm_start(prev_full_schedule, inst)
    else:
        active = rng.integers(0, P, size=m_slots, dtype=np.int32)

    t0 = time.perf_counter()
    x = inst.phases_to_bits(active).astype(np.float64)
    G = q_vec + (J_mat @ x)
    e = float(np.dot(q_vec, x) + 0.5 * (x @ J_mat @ x))
    best_e = e
    best_active = active.copy()

    betas = np.geomspace(beta_start / scale, beta_end / scale, max(2, max_steps))
    steps_done = 0
    for it in range(max_steps):
        if time_limit_ms is not None and (it & 7) == 0:
            if (time.perf_counter() - t0) * 1000.0 >= time_limit_ms:
                break
        s = int(rng.integers(0, m_slots))
        a = int(active[s])
        b = int((a + rng.integers(1, P)) % P)
        ia, ib = s * P + a, s * P + b
        dE = float(G[ib] - G[ia])
        if dE <= 0.0 or rng.random() < math.exp(-min(60.0, betas[it] * dE)):
            active[s] = b
            e += dE
            G = G + J_mat[:, ib] - J_mat[:, ia]
            if e < best_e - 1e-12:
                best_e = e
                best_active = active.copy()
        steps_done += 1

    solve_ms = (time.perf_counter() - t0) * 1000.0
    return _decode_result(name, inst, inst.phases_to_bits(best_active), steps_done, solve_ms)


# =============================================================================
# 4. Simulated Quantum Annealing (SQA - Suzuki-Trotter PIMC Quantum Tunneling)
# =============================================================================
def solve_sqa(
    inst: ClampedQUBOInstance,
    bit_width: int | None = None,
    trotter_slices: int = 8,
    n_sweeps: int = 65,
    gamma_start: float = 3.0,
    gamma_end: float = 0.02,
    temp_T: float = 0.18,
    time_limit_ms: float | None = None,
    seed: int = 42,
) -> CompetitorResult:
    name = f"{'FP' + str(bit_width) + '-' if bit_width else ''}SQA-M{trotter_slices}"
    n = inst.n_free
    if n == 0:
        return _decode_result(name, inst, np.zeros(0, dtype=np.int32), 0, 0.0)

    q_vec, J_mat = _prepare_qubo_matrices(inst, bit_width=bit_width, include_onehot=True)
    h_raw, W_raw = _qubo_to_ising(q_vec, J_mat)
    scale = max(1e-9, float(np.max(np.abs(h_raw))), float(np.max(np.abs(W_raw))) if W_raw.size else 0.0)
    h = h_raw / scale
    W = W_raw / scale

    M = max(2, int(trotter_slices))
    if M % 2 != 0:
        M += 1  # Red-Black Trotter parallelization requires bipartite even slice count
    beta = 1.0 / max(1e-4, temp_T)
    beta_over_M = beta / float(M)
    gammas = np.linspace(gamma_start, gamma_end, max(2, n_sweeps))

    rng = np.random.default_rng(seed)
    t0 = time.perf_counter()
    # Spins S[m, i] in {-1, +1}; parallelize across M/2 non-adjacent Red/Black Trotter slices
    S = rng.choice([-1.0, 1.0], size=(M, n))
    fields = S @ W.T + h[None, :]   # fields[m, i] = h_i + sum_j W_{ij} S[m, j]

    even_idx = np.arange(0, M, 2)
    even_prev = (even_idx - 1) % M
    even_next = (even_idx + 1) % M
    odd_idx = np.arange(1, M, 2)
    odd_prev = (odd_idx - 1) % M
    odd_next = (odd_idx + 1) % M
    W_cols = [W[:, i] for i in range(n)]

    best_x = (S[0] > 0).astype(np.int32)
    best_e = inst.eval_full(best_x)
    sweeps_done = 0

    for gamma in gammas:
        if time_limit_ms is not None and (sweeps_done & 1) == 0:
            if (time.perf_counter() - t0) * 1000.0 >= time_limit_ms:
                break
        arg = max(1e-6, beta_over_M * float(gamma))
        K_perp = -0.5 * math.log(math.tanh(min(18.0, arg)))

        order = rng.permutation(n)
        log_u_even = np.log(np.maximum(1e-300, rng.random((len(even_idx), n))))
        log_u_odd = np.log(np.maximum(1e-300, rng.random((len(odd_idx), n))))

        for idx_pos in range(n):
            i = int(order[idx_pos])
            wi = W_cols[i]
            # Even Trotter slices simultaneously (neighbors are odd slices only)
            s_ev = S[even_idx, i]
            d_act_ev = (
                beta_over_M * (-2.0 * s_ev * fields[even_idx, i])
                + 2.0 * K_perp * s_ev * (S[even_prev, i] + S[even_next, i])
            )
            acc_ev = (d_act_ev <= 0.0) | (-d_act_ev >= log_u_even[:, idx_pos])
            if np.any(acc_ev):
                m_hit = even_idx[acc_ev]
                delta_s = -2.0 * S[m_hit, i]
                S[m_hit, i] = -S[m_hit, i]
                fields[m_hit] += delta_s[:, None] * wi[None, :]

            # Odd Trotter slices simultaneously (neighbors are updated even slices only)
            s_od = S[odd_idx, i]
            d_act_od = (
                beta_over_M * (-2.0 * s_od * fields[odd_idx, i])
                + 2.0 * K_perp * s_od * (S[odd_prev, i] + S[odd_next, i])
            )
            acc_od = (d_act_od <= 0.0) | (-d_act_od >= log_u_odd[:, idx_pos])
            if np.any(acc_od):
                m_hit = odd_idx[acc_od]
                delta_s = -2.0 * S[m_hit, i]
                S[m_hit, i] = -S[m_hit, i]
                fields[m_hit] += delta_s[:, None] * wi[None, :]

        sweeps_done += 1

        # Sample best Trotter slice
        xs = (S > 0).astype(np.float64)
        es = xs @ q_vec + 0.5 * np.sum((xs @ J_mat) * xs, axis=1)
        idx_min = int(np.argmin(es))
        cand_e = float(es[idx_min]) + inst.offset_full
        if cand_e < best_e:
            best_e = cand_e
            best_x = xs[idx_min].astype(np.int32)

    solve_ms = (time.perf_counter() - t0) * 1000.0
    return _decode_result(name, inst, best_x, sweeps_done * M * n, solve_ms)


# =============================================================================
# 5. Simulated Bifurcation (dSB / bSB - Goto et al., 2021 Science Advances)
# =============================================================================
def solve_simulated_bifurcation(
    inst: ClampedQUBOInstance,
    bit_width: int | None = None,
    mode: str = "dSB",               # "dSB" (discrete) | "bSB" (ballistic)
    n_agents: int = 32,
    n_steps: int = 120,
    dt_sb: float = 0.45,
    time_limit_ms: float | None = None,
    seed: int = 42,
) -> CompetitorResult:
    name = f"{'FP' + str(bit_width) + '-' if bit_width else ''}{mode}"
    n = inst.n_free
    if n == 0:
        return _decode_result(name, inst, np.zeros(0, dtype=np.int32), 0, 0.0)

    q_vec, J_mat = _prepare_qubo_matrices(inst, bit_width=bit_width, include_onehot=True)
    h_ising, W_ising = _qubo_to_ising(q_vec, J_mat)
    # Goto maximizes 0.5 * s^T J_goto s + h_goto^T s -> negate to minimize E_Ising
    J_goto = -W_ising
    h_goto = -h_ising

    rms = math.sqrt(float(np.mean(J_goto ** 2)) * max(1, n - 1) + float(np.mean(h_goto ** 2)) / max(1, n))
    c0 = 0.5 / max(1e-9, rms)
    a0 = 1.0

    rng = np.random.default_rng(seed)
    t0 = time.perf_counter()
    X = rng.uniform(-0.05, 0.05, size=(n, n_agents))
    Y = rng.uniform(-0.05, 0.05, size=(n, n_agents))

    steps_done = 0
    for step in range(1, n_steps + 1):
        if time_limit_ms is not None and (step & 7) == 0:
            if (time.perf_counter() - t0) * 1000.0 >= time_limit_ms:
                break
        a_t = a0 * (step / float(n_steps))
        spin_term = np.sign(X) if mode == "dSB" else X
        force = -(a0 - a_t) * X + c0 * (J_goto @ spin_term + h_goto[:, None])
        Y += force * dt_sb
        X += (a0 * Y) * dt_sb

        wall_hit = np.abs(X) > 1.0
        if np.any(wall_hit):
            X = np.where(wall_hit, np.sign(X), X)
            Y = np.where(wall_hit, 0.0, Y)
        steps_done = step

    cand_bits = (X.T > 0.0).astype(np.float64)   # [n_agents, n]
    energies = cand_bits @ q_vec + 0.5 * np.sum((cand_bits @ J_mat) * cand_bits, axis=1)
    best_idx = int(np.argmin(energies))
    best_x = cand_bits[best_idx].astype(np.int32)
    solve_ms = (time.perf_counter() - t0) * 1000.0
    return _decode_result(name, inst, best_x, steps_done * n_agents, solve_ms)
