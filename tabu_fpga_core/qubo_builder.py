"""Multi-intersection 12-lane-group Bus-Priority QUBO Formulator with Multi-Slot Clamping.

Strictly decoupled from SUMO/TraCI: operates purely on standard Python dicts
matching the 55 m ROI NodeObservation schema.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

# Compass geometry for right-hand traffic:
# Vehicle approaching from `in_side` (e.g., "N" = north approach heading south):
#   - straight exits toward opposite side ("S")
#   - right turn exits toward ("W" from "N", "N" from "E", "E" from "S", "S" from "W")
#   - left turn exits toward ("E" from "N", "S" from "E", "W" from "S", "N" from "W")
OPPOSITE_SIDE = {"N": "S", "S": "N", "E": "W", "W": "E"}
# Which incoming approach feeds an outgoing link on `exit_side`:
#   1) straight from OPPOSITE_SIDE[exit_side]
#   2) right turn from RIGHT_ORIGIN_FOR_EXIT[exit_side]
#   3) left turn from LEFT_ORIGIN_FOR_EXIT[exit_side]
RIGHT_ORIGIN_FOR_EXIT = {"S": "W", "W": "N", "N": "E", "E": "S"}
LEFT_ORIGIN_FOR_EXIT = {"S": "E", "E": "N", "N": "W", "W": "S"}

# 4-phase standard mapping (0-based phase indices 0..3):
#   0 (P1): N & S bus_right + through
#   1 (P2): N & S left
#   2 (P3): E & W bus_right + through
#   3 (P4): E & W left
PHASE_GROUPS_4 = {
    0: [("N", "bus_right"), ("N", "through"), ("S", "bus_right"), ("S", "through")],
    1: [("N", "left"), ("S", "left")],
    2: [("E", "bus_right"), ("E", "through"), ("W", "bus_right"), ("W", "through")],
    3: [("E", "left"), ("W", "left")],
}
THROUGH_RIGHT_PHASE_BY_SIDE = {"N": 0, "S": 0, "E": 2, "W": 2}
LEFT_PHASE_BY_SIDE = {"N": 1, "S": 1, "E": 3, "W": 3}
THROUGH_PHASE_2_BY_SIDE = {"N": 0, "S": 0, "E": 1, "W": 1}


@dataclass
class ClampedQUBOInstance:
    """Holds both constrained (lambda=0) and full unconstrained (lambda>0) QUBO."""
    junction_ids: list[str]
    n_phases: int
    horizon_k: int
    clamped_slots: dict[str, int]              # jid -> m_u locked slots (0..K)
    locked_phase_by_node: dict[str, int]       # jid -> 0-based locked/boundary phase
    slot_blocks: list[tuple[str, int]]         # ordered list of free (jid, k) with 1-based k
    n_nominal: int
    n_free: int
    nnz_coupling_free: int
    # Physics-only objective H_obj(x) = q_obj^T x + 0.5 * x^T J_obj x + offset_obj (lambda = 0)
    q_obj: np.ndarray                          # float64[n_free]
    J_obj: np.ndarray                          # float64[n_free, n_free], symmetric, zero diag & zero intra-slot
    offset_obj: float
    # Full unconstrained QUBO H_total(x) = x^T Q_upper x + offset_full (lambda > 0)
    Q_upper: np.ndarray                        # float64[n_free, n_free], upper-triangular
    q_full: np.ndarray                         # float64[n_free]
    J_full: np.ndarray                         # float64[n_free, n_free], symmetric, zero diag
    offset_full: float
    lambda_penalties: np.ndarray               # float64[M_slot]
    phase_benefits: dict[str, np.ndarray] = field(default_factory=dict)

    def eval_obj(self, x_free: np.ndarray) -> float:
        xf = np.asarray(x_free, dtype=np.float64)
        return float(np.dot(self.q_obj, xf) + 0.5 * (xf @ self.J_obj @ xf) + self.offset_obj)

    def eval_full(self, x_free: np.ndarray) -> float:
        xf = np.asarray(x_free, dtype=np.float64)
        return float(xf @ self.Q_upper @ xf + self.offset_full)

    def is_onehot_valid(self, x_free: np.ndarray) -> bool:
        if self.n_free == 0:
            return True
        mat = np.asarray(x_free, dtype=np.int32).reshape(len(self.slot_blocks), self.n_phases)
        return bool(np.all(mat.sum(axis=1) == 1) and np.all((mat == 0) | (mat == 1)))

    def phases_to_bits(self, active_phases: np.ndarray) -> np.ndarray:
        m = len(self.slot_blocks)
        x = np.zeros(m * self.n_phases, dtype=np.int32)
        for s in range(m):
            x[s * self.n_phases + int(active_phases[s])] = 1
        return x

    def reconstruct_full_schedule(self, x_free_or_phases: np.ndarray) -> dict[str, list[int]]:
        """Return full K-slot 0-based phase schedule per junction (clamped + free)."""
        sched: dict[str, list[int]] = {}
        for jid in self.junction_ids:
            m_u = self.clamped_slots[jid]
            p_lock = self.locked_phase_by_node[jid]
            sched[jid] = [p_lock] * m_u + [p_lock] * (self.horizon_k - m_u)

        arr = np.asarray(x_free_or_phases, dtype=np.int32)
        if len(self.slot_blocks) == 0:
            return sched
        if arr.size == len(self.slot_blocks) and self.n_phases > 1:
            phases = arr
        else:
            mat = arr.reshape(len(self.slot_blocks), self.n_phases)
            phases = np.argmax(mat, axis=1)

        for s, (jid, k_1based) in enumerate(self.slot_blocks):
            sched[jid][k_1based - 1] = int(phases[s])
        return sched

    def first_slot_targets(self, x_free_or_phases: np.ndarray) -> dict[str, int]:
        """Extract receding-horizon control command (slot k=1) per junction."""
        sched = self.reconstruct_full_schedule(x_free_or_phases)
        return {jid: int(p_list[0]) for jid, p_list in sched.items()}


def _default_qubo_params(cfg: dict[str, Any] | None = None) -> dict[str, Any]:
    qcfg = (cfg or {}).get("qubo_tabu", {})
    sig = (cfg or {}).get("signal", {})
    sim = (cfg or {}).get("simulation", {})
    net = (cfg or {}).get("network", {})
    met = (cfg or {}).get("metrics", {})
    return {
        "horizon_k": int(qcfg.get("horizon_k", 8)),
        "dt_s": float(sim.get("decision_interval_s", 5.0)),
        "min_green_s": float(sig.get("min_green_s", 10.0)),
        "yellow_s": float(sig.get("yellow_s", 3.0)),
        "all_red_s": float(sig.get("all_red_s", 2.0)),
        "rho": float(qcfg.get("discount_rho", 0.85)),
        "sat_flow_pcu_s": dict(qcfg.get("sat_flow_pcu_s", {
            "bus_right": 0.48,
            "through": 0.58,
            "left": 0.45,
        })),
        "weight_mode": str(qcfg.get("weight_mode", "passenger")),  # "passenger" | "pcu"
        "pcu_map": dict(met.get("pcu_map", {"car": 1.0, "motorbike": 0.3, "bus": 2.5})),
        "persons_map": dict(met.get("persons_map", {"car": 1.7, "motorbike": 1.4, "bus": 20.0})),
        "shares_default": {"car": 0.25, "motorbike": 0.70, "bus": 0.05},
        "turn_rates": dict((cfg or {}).get("traffic", {}).get(
            "turn_rates_default", {"left": 0.20, "straight": 0.60, "right": 0.20})),
        "beta_red": float(qcfg.get("beta_red", 0.45)),
        "beta_bus": float(qcfg.get("beta_bus", 0.65)),
        "t_ref_s": float(qcfg.get("t_ref_s", 60.0)),
        "eta_dep": float(qcfg.get("eta_dep", 1.0)),
        "c_switch_same_axis": float(qcfg.get("c_switch_same_axis", 0.0)),
        "c_switch_cross_axis": float(qcfg.get("c_switch_cross_axis", 0.0)),
        "eta_wave": float(qcfg.get("eta_wave", 0.35)),
        "eta_spill": float(qcfg.get("eta_spill", 1.10)),
        "spill_crit": float(qcfg.get("spill_crit", 0.55)),
        "kappa_pen": float(qcfg.get("kappa_pen", 1.50)),
        "speed_mps": float(net.get("speed_limit_mps", 13.89)),
        "link_length_m": float(net.get("link_length_m", 200.0)),
        "enable_lost_time": bool(qcfg.get("enable_lost_time", True)),
        "enable_depletion": bool(qcfg.get("enable_depletion", True)),
        "enable_coupling": bool(qcfg.get("enable_coupling", True)),
    }


def _group_index(node: dict[str, Any]) -> dict[tuple[str, str], dict[str, Any]]:
    out: dict[tuple[str, str], dict[str, Any]] = {}
    for g in node.get("groups", []):
        out[(str(g["approach"]), str(g["group"]))] = g
    return out


def _effective_weight_per_pcu(grp: dict[str, Any], prm: dict[str, Any]) -> float:
    if prm["weight_mode"] == "pcu":
        return 1.0
    pcu_map = prm["pcu_map"]
    ppl_map = prm["persons_map"]
    q_pcu = float(grp.get("queue_pcu", 0.0))
    n_car = int(grp.get("n_car", 0))
    n_mb = int(grp.get("n_motorbike", 0))
    n_bus = int(grp.get("n_bus", 0))
    denom = (pcu_map["car"] * n_car + pcu_map["motorbike"] * n_mb + pcu_map["bus"] * n_bus)
    if q_pcu > 1e-6 and denom > 1e-6:
        num = (ppl_map["car"] * n_car + ppl_map["motorbike"] * n_mb + ppl_map["bus"] * n_bus)
        return float(num / denom)
    sh = prm["shares_default"]
    d0 = sum(pcu_map[c] * sh[c] for c in sh)
    n0 = sum(ppl_map[c] * sh[c] for c in sh)
    return float(n0 / max(d0, 1e-6))


def build_traffic_qubo(
    node_states: list[dict[str, Any]],
    cfg: dict[str, Any] | None = None,
    meta: dict[str, Any] | None = None,
    n_phases: int = 4,
    overrides: dict[str, Any] | None = None,
) -> ClampedQUBOInstance:
    """Build multi-node clamped QUBO (both lambda=0 and full unconstrained)."""
    prm = _default_qubo_params(cfg)
    if overrides:
        prm.update(overrides)

    K = int(prm["horizon_k"])
    dt = float(prm["dt_s"])
    min_green = float(prm["min_green_s"])
    tau_lost = float(prm["yellow_s"] + prm["all_red_s"]) if prm["enable_lost_time"] else 0.0
    gamma_lost = min(1.0, tau_lost / max(dt, 1e-9))
    rho = float(prm["rho"])

    nodes_sorted = sorted(node_states, key=lambda n: str(n["junction_id"]))
    jids = [str(n["junction_id"]) for n in nodes_sorted]
    node_map = {str(n["junction_id"]): n for n in nodes_sorted}
    grp_maps = {jid: _group_index(node_map[jid]) for jid in jids}

    # Reference normalization scale B_scale (fixed across all nodes)
    s_max = max(prm["sat_flow_pcu_s"].values())
    w_ref = (
        sum(prm["persons_map"][c] * prm["shares_default"][c] for c in prm["shares_default"])
        / sum(prm["pcu_map"][c] * prm["shares_default"][c] for c in prm["shares_default"])
        if prm["weight_mode"] == "passenger" else 1.0
    )
    b_scale = max(1e-6, 4.0 * dt * s_max * w_ref)

    # Cumulative discounted horizon delay weights W_K(k) = (sum_{t=k}^K rho^{t-1}) / (sum_{t=1}^K rho^{t-1}).
    # Derived directly from minimizing passenger queue-delay integral sum_{t=1}^K rho^{t-1} w_g Q_g(t):
    # discharging d_g at slot k reduces queue across all remaining horizon slots t = k..K,
    # eliminating receding-horizon switching procrastination.
    raw_w = [sum(rho ** (t - 1) for t in range(k, K + 1)) for k in range(1, K + 1)]
    w_norm = max(1e-9, raw_w[0]) if raw_w else 1.0
    slot_weight = [0.0] + [w / w_norm for w in raw_w]  # 1-based index k in 1..K

    # Maximum lag for contiguous intra-visit depletion & min-green persistence without cross-visit leakage
    min_hold_slots = max(1, int(round((tau_lost + min_green) / max(dt, 1e-9)))) if prm["enable_lost_time"] else max(1, int(round(min_green / max(dt, 1e-9))))
    max_dep_lag = min(max(1, K - 1), max(2, min_hold_slots))

    clamped_slots: dict[str, int] = {}
    locked_phase: dict[str, int] = {}
    g1_keep: dict[str, float] = {}
    B_up: dict[str, np.ndarray] = {}
    grp_params_by_node_phase: dict[tuple[str, int], list[tuple[float, float, float, float]]] = {}
    discharge_grp: dict[tuple[str, str, str], float] = {}
    bus_share_lane0: dict[tuple[str, str], float] = {}

    phase_groups = PHASE_GROUPS_4 if n_phases == 4 else {
        0: [("N", "through"), ("S", "through")],
        1: [("E", "through"), ("W", "through")],
    }

    def _phase_benefit_after_green(jid: str, p_idx: int, prior_green_slots: float) -> float:
        """Normalized single-slot benefit of (jid, p_idx) after `prior_green_slots` of contiguous green."""
        tau = max(0.0, float(prior_green_slots))
        total = 0.0
        for (q_pcu, a_pcu_s, s_pcu_s, w_urg) in grp_params_by_node_phase[(jid, p_idx)]:
            net_drain = max(0.0, s_pcu_s - a_pcu_s)
            q_rem = max(0.0, q_pcu - tau * dt * net_drain)
            d_tau = min(q_rem + dt * a_pcu_s, dt * s_pcu_s)
            total += w_urg * d_tau
        return total / b_scale

    for jid in jids:
        sig = node_map[jid]["signal"]
        mode = str(sig.get("signal_mode", "GREEN")).upper()
        cur_p = max(0, min(n_phases - 1, int(sig.get("current_phase", 1)) - 1))
        tgt_p = max(0, min(n_phases - 1, int(sig.get("target_phase", cur_p + 1)) - 1))

        if mode == "GREEN":
            p0 = cur_p
            elapsed = float(sig.get("elapsed_green_s", 0.0))
            t_rem = max(0.0, min_green - elapsed)
            m_u = min(K, int(math.ceil((t_rem - 1e-9) / dt))) if t_rem > 1e-6 else 0
            g1_keep[jid] = 1.0
        else:
            # IN_TRANSITION (YELLOW or ALL_RED): boundary & lock follow target_phase
            p0 = tgt_p
            t_trans_rem = float(sig.get("remaining_transition_s", tau_lost))
            t_lock = t_trans_rem + min_green
            m_u = min(K, int(math.ceil((t_lock - 1e-9) / dt))) if t_lock > 1e-6 else 0
            g1_keep[jid] = max(0.0, (dt - t_trans_rem) / max(dt, 1e-9)) if prm["enable_lost_time"] else 1.0

        clamped_slots[jid] = int(m_u)
        locked_phase[jid] = int(p0)

        # Compute lane-group single-slot discharges and base benefits B_{u,p}(0)
        b_vec = np.zeros(n_phases, dtype=np.float64)

        gmap = grp_maps[jid]
        for side in ("N", "S", "E", "W"):
            g0 = gmap.get((side, "bus_right"), {})
            n_bus0 = int(g0.get("n_bus", 0))
            q0 = float(g0.get("queue_pcu", 0.0))
            bus_pcu0 = n_bus0 * float(prm["pcu_map"]["bus"])
            # Empirical bus straight share on lane 0 (default ~0.75 of bus volume goes straight)
            if q0 > 1e-6 and bus_pcu0 > 0:
                bus_share_lane0[(jid, side)] = min(1.0, 0.75 * bus_pcu0 / q0)
            else:
                bus_share_lane0[(jid, side)] = 0.15

        for p_idx in range(n_phases):
            grp_list = phase_groups[p_idx]
            g_tuples: list[tuple[float, float, float, float]] = []
            for (side, gname) in grp_list:
                grp = gmap.get((side, gname), {})
                q_pcu = max(0.0, float(grp.get("queue_pcu", 0.0)))
                a_pcu_s = max(0.0, float(grp.get("arrivals_pcu_s", 0.0)))
                s_pcu_s = float(prm["sat_flow_pcu_s"].get(gname, 0.50))
                d_single = min(q_pcu + dt * a_pcu_s, dt * s_pcu_s)
                discharge_grp[(jid, side, gname)] = d_single

                omega = _effective_weight_per_pcu(grp, prm)
                t_red = max(0.0, float(grp.get("red_elapsed_s", 0.0)))
                w_bus = max(0.0, float(grp.get("bus_head_wait_s", 0.0)))
                red_ratio = t_red / max(prm["t_ref_s"], 1.0)
                urgency = (
                    1.0
                    + prm["beta_red"] * (red_ratio + 0.6 * (red_ratio ** 2))
                    + prm["beta_bus"] * (w_bus / max(prm["t_ref_s"], 1.0))
                )
                g_tuples.append((q_pcu, a_pcu_s, s_pcu_s, omega * urgency))
            grp_params_by_node_phase[(jid, p_idx)] = g_tuples
            b_vec[p_idx] = _phase_benefit_after_green(jid, p_idx, 0.0)

        B_up[jid] = b_vec

    # Index free variables (jid, k) for k in m_u+1 .. K
    slot_blocks: list[tuple[str, int]] = []
    block_lookup: dict[tuple[str, int], int] = {}
    for jid in jids:
        for k in range(clamped_slots[jid] + 1, K + 1):
            block_lookup[(jid, k)] = len(slot_blocks)
            slot_blocks.append((jid, k))

    n_nominal = len(jids) * n_phases * K
    n_free = len(slot_blocks) * n_phases
    q_obj = np.zeros(n_free, dtype=np.float64)
    J_obj = np.zeros((n_free, n_free), dtype=np.float64)
    offset_obj = 0.0

    def var_state(jid: str, p: int, k: int) -> tuple[bool, int]:
        """Return (is_constant, const_val_or_free_idx) for k <= K."""
        if k < 0:
            return True, 0
        if k == 0 or k <= clamped_slots[jid]:
            return True, (1 if p == locked_phase[jid] else 0)
        blk = block_lookup[(jid, k)]
        return False, blk * n_phases + p

    def add_linear(jid: str, p: int, k: int, coeff: float) -> None:
        nonlocal offset_obj
        if abs(coeff) < 1e-15:
            return
        is_c, idx_or_val = var_state(jid, p, k)
        if is_c:
            offset_obj += coeff * idx_or_val
        else:
            q_obj[idx_or_val] += coeff

    def add_quad(jid1: str, p1: int, k1: int, jid2: str, p2: int, k2: int, coeff: float) -> bool:
        """Add coeff * x1 * x2; return True if added between two distinct free variables."""
        nonlocal offset_obj
        if abs(coeff) < 1e-15:
            return False
        c1, v1 = var_state(jid1, p1, k1)
        c2, v2 = var_state(jid2, p2, k2)
        if c1 and c2:
            offset_obj += coeff * (v1 * v2)
            return False
        if c1 and not c2:
            if v1 == 1:
                q_obj[v2] += coeff
            return False
        if not c1 and c2:
            if v2 == 1:
                q_obj[v1] += coeff
            return False
        if v1 == v2:
            q_obj[v1] += coeff
            return False
        J_obj[v1, v2] += coeff
        J_obj[v2, v1] += coeff
        return True

    # 1. H_benefit + 2. Shift-Invariant Telescoping H_depletion + Min-Green Horizon Consistency
    for jid in jids:
        b_vec = B_up[jid]
        p0 = locked_phase[jid]
        max_b_node = float(np.max(b_vec)) if b_vec.size else 0.0
        w_mg1 = 0.30 * max_b_node if (prm["enable_lost_time"] and max_b_node > 1e-9) else 0.0
        w_mg2 = 0.75 * w_mg1 if min_hold_slots >= 3 else 0.0

        for p in range(n_phases):
            x_p0 = 1.0 if p == p0 else 0.0
            eff_k1 = g1_keep[jid] * x_p0 + (1.0 - gamma_lost) * (1.0 - x_p0)
            add_linear(jid, p, 1, -slot_weight[1] * b_vec[p] * eff_k1)

            # Precompute B_{u,p}(tau_l) for lags l = 0..max_dep_lag (tau_0 = 0, tau_l = max(0, l - gamma_lost))
            b_by_lag = [b_vec[p]] + [
                _phase_benefit_after_green(jid, p, max(0.0, float(lag) - gamma_lost))
                for lag in range(1, max_dep_lag + 1)
            ]

            for k in range(2, K + 1):
                w_k = slot_weight[k]
                disc_b = w_k * b_vec[p]
                add_linear(jid, p, k, -disc_b * (1.0 - gamma_lost))
                add_quad(jid, p, k - 1, jid, p, k, -disc_b * gamma_lost)

                if prm["enable_depletion"] and prm["eta_dep"] > 0.0 and b_vec[p] > 1e-12:
                    max_l = min(max_dep_lag, k - 1)
                    for lag in range(1, max_l + 1):
                        delta_dep = max(0.0, b_by_lag[lag - 1] - b_by_lag[lag])
                        if delta_dep > 1e-12:
                            add_quad(jid, p, k - lag, jid, p, k, prm["eta_dep"] * w_k * delta_dep)

                    # Exact unbroken-from-slot-1 correction for boundary phase p0 (active only when x_{p0, 1} == 1
                    # and k - 1 <= max_dep_lag, so zero cross-visit interference after a legal >=3-slot switch)
                    if p == p0 and (k - 1) <= max_dep_lag:
                        tau_unbroken = g1_keep[jid] + float(k - 2)
                        b_unbroken = _phase_benefit_after_green(jid, p, tau_unbroken)
                        extra_dep = max(0.0, b_by_lag[k - 1] - b_unbroken)
                        if extra_dep > 1e-12:
                            add_quad(jid, p, 1, jid, p, k, prm["eta_dep"] * w_k * extra_dep)

            # Non-negative quadratic minimum-green persistence penalty:
            # 0 on all legal schedules (blocks & gaps >= min_hold_slots), >0 on illegal 1- or 2-slot spikes.
            if w_mg1 > 1e-12 and K >= 2:
                for k in range(1, K):
                    wk_mg = w_mg1 * slot_weight[k]
                    add_linear(jid, p, k, wk_mg)
                    add_quad(jid, p, k - 1, jid, p, k, -wk_mg)
                    add_quad(jid, p, k, jid, p, k + 1, -wk_mg)
                    add_quad(jid, p, k - 1, jid, p, k + 1, wk_mg)
            if w_mg2 > 1e-12 and K >= 3:
                for k in range(1, K - 1):
                    wk_mg2 = w_mg2 * slot_weight[k]
                    add_quad(jid, p, k, jid, p, k + 1, wk_mg2)
                    add_quad(jid, p, k, jid, p, k + 2, -wk_mg2)
                    add_quad(jid, p, k - 1, jid, p, k + 1, -wk_mg2)
                    add_quad(jid, p, k - 1, jid, p, k + 2, wk_mg2)

    # 3. H_switch (residual disruption matrix C_{pq}, generalized to n_phases in {2, 4})
    c_same = float(prm["c_switch_same_axis"])
    c_cross = float(prm["c_switch_cross_axis"])
    if (c_same > 0.0 or c_cross > 0.0) and n_phases >= 2:
        for jid in jids:
            for k in range(1, K + 1):
                for p in range(n_phases):
                    for q in range(n_phases):
                        if p == q:
                            continue
                        same_axis = ((p // 2) == (q // 2)) if n_phases == 4 else False
                        c_pq = c_same if same_axis else c_cross
                        if c_pq > 0.0:
                            add_quad(jid, p, k - 1, jid, q, k, c_pq)

    # 4. H_coupling (lost-time-consistent Green-Wave & Spillback across internal links, supporting 2 & 4 phases)
    nnz_coupling_free = 0
    if prm["enable_coupling"] and len(jids) > 1 and meta is not None and n_phases in (2, 4):
        junc_meta = meta.get("junctions", {})
        edges_meta = meta.get("edges", {})
        tr = prm["turn_rates"]
        r_through_right = float(tr.get("straight", 0.60) + tr.get("right", 0.20))
        r_left = float(tr.get("left", 0.20))
        norm_cap = max(1e-6, (4.0 if n_phases == 4 else 2.0) * dt * s_max)
        avg_green_eff = float(min_hold_slots - gamma_lost) / float(max(1.0, min_hold_slots))

        for u in jids:
            u_info = junc_meta.get(u, {})
            p0_u = locked_phase[u]
            for exit_side, s_info in u_info.get("sides", {}).items():
                v = s_info.get("neighbor")
                link_edge = s_info.get("outgoing")
                if not v or v not in node_map or not link_edge:
                    continue
                p0_v = locked_phase[v]
                link_len = float(edges_meta.get(link_edge, {}).get("length", prm["link_length_m"]))
                tau_uv = max(1, int(math.ceil(link_len / max(1e-6, prm["speed_mps"] * dt))))

                f_in = np.zeros(n_phases, dtype=np.float64)
                opp = OPPOSITE_SIDE[exit_side]
                v_in_side = OPPOSITE_SIDE[exit_side]
                r_out = np.zeros(n_phases, dtype=np.float64)

                if n_phases == 4:
                    # (a) Straight from opposite side (Lane 1 through + bus straight share on Lane 0)
                    p_str = THROUGH_RIGHT_PHASE_BY_SIDE[opp]
                    b_sh_opp = bus_share_lane0.get((u, opp), 0.15)
                    f_in[p_str] += (
                        discharge_grp.get((u, opp, "through"), 0.0)
                        + b_sh_opp * discharge_grp.get((u, opp, "bus_right"), 0.0)
                    ) / norm_cap
                    # (b) Right turn from RIGHT_ORIGIN_FOR_EXIT[exit_side]
                    r_orig = RIGHT_ORIGIN_FOR_EXIT[exit_side]
                    p_rt = THROUGH_RIGHT_PHASE_BY_SIDE[r_orig]
                    b_sh_rt = bus_share_lane0.get((u, r_orig), 0.15)
                    f_in[p_rt] += (
                        (1.0 - b_sh_rt) * discharge_grp.get((u, r_orig, "bus_right"), 0.0)
                    ) / norm_cap
                    # (c) Left turn from LEFT_ORIGIN_FOR_EXIT[exit_side]
                    l_orig = LEFT_ORIGIN_FOR_EXIT[exit_side]
                    p_lt = LEFT_PHASE_BY_SIDE[l_orig]
                    f_in[p_lt] += discharge_grp.get((u, l_orig, "left"), 0.0) / norm_cap

                    r_out[THROUGH_RIGHT_PHASE_BY_SIDE[v_in_side]] = r_through_right
                    r_out[LEFT_PHASE_BY_SIDE[v_in_side]] = r_left
                else:
                    # 2-phase straight-only network
                    p_str = THROUGH_PHASE_2_BY_SIDE[opp]
                    f_in[p_str] += discharge_grp.get((u, opp, "through"), 0.0) / norm_cap
                    r_out[THROUGH_PHASE_2_BY_SIDE[v_in_side]] = 1.0

                # Green-wave reward terms (respecting exact slot-1 transition lost time & effective green duty)
                if prm["eta_wave"] > 0.0 and tau_uv < K:
                    for k in range(1, K - tau_uv + 1):
                        k_arr = k + tau_uv
                        disc = slot_weight[k_arr]
                        for p in range(n_phases):
                            if f_in[p] <= 1e-9:
                                continue
                            if k == 1:
                                eff_u = g1_keep[u] if p == p0_u else (1.0 - gamma_lost)
                            elif k <= clamped_slots[u]:
                                eff_u = 1.0 if p == p0_u else 0.0
                            else:
                                eff_u = avg_green_eff
                            if eff_u <= 1e-9:
                                continue
                            for q in range(n_phases):
                                if r_out[q] <= 1e-9:
                                    continue
                                eff_v = (1.0 if q == p0_v else 0.0) if k_arr <= clamped_slots[v] else avg_green_eff
                                if eff_v <= 1e-9:
                                    continue
                                w_pq = -prm["eta_wave"] * disc * (eff_u * f_in[p]) * (eff_v * r_out[q])
                                if add_quad(u, p, k, v, q, k_arr, w_pq):
                                    nnz_coupling_free += 1

                # Spillback penalty if downstream link occupancy exceeds critical threshold
                v_occ_map = node_map[v].get("link_occupancy_uv", {})
                occ_uv = float(v_occ_map.get(link_edge, 0.0))
                if prm["eta_spill"] > 0.0 and occ_uv > prm["spill_crit"]:
                    for k in range(1, K + 1):
                        w_k = slot_weight[k]
                        for p in range(n_phases):
                            if f_in[p] <= 1e-9:
                                continue
                            pen_base = prm["eta_spill"] * w_k * f_in[p]
                            if k == 1:
                                eff_u = g1_keep[u] if p == p0_u else (1.0 - gamma_lost)
                                if eff_u <= 1e-9:
                                    continue
                                add_linear(u, p, 1, pen_base * eff_u)
                                eff_pair = eff_u
                            else:
                                # Exact quadratic upstream discharge: 0 during transition slot, full on steady green
                                add_linear(u, p, k, pen_base * (1.0 - gamma_lost))
                                add_quad(u, p, k - 1, u, p, k, pen_base * gamma_lost)
                                eff_pair = 1.0 if (k <= clamped_slots[u] and p == p0_u) else avg_green_eff

                            for q in range(n_phases):
                                if r_out[q] <= 1e-9:
                                    continue
                                if k == 1:
                                    eff_v = g1_keep[v] if q == p0_v else (1.0 - gamma_lost)
                                elif k <= clamped_slots[v]:
                                    eff_v = 1.0 if q == p0_v else 0.0
                                else:
                                    eff_v = avg_green_eff
                                if eff_v <= 1e-9:
                                    continue
                                if add_quad(u, p, k, v, q, k, -pen_base * eff_pair * eff_v * r_out[q]):
                                    nnz_coupling_free += 1

    # 5. Build Full Unconstrained QUBO (adding H_onehot for non-Swap solvers)
    q_full = q_obj.copy()
    J_full = J_obj.copy()
    offset_full = offset_obj
    m_slots = len(slot_blocks)
    lambda_penalties = np.zeros(m_slots, dtype=np.float64)

    if m_slots > 0:
        abs_J_slots = np.abs(J_obj).reshape(n_free, m_slots, n_phases)
        row_slot_swings = np.abs(q_obj) + np.sum(np.max(abs_J_slots, axis=2), axis=1)
        for s in range(m_slots):
            i0 = s * n_phases
            # Tight one-hot row-bound: at most 1 active phase per neighbor slot s', guaranteeing
            # every 1-bit deviation away from Omega_onehot strictly increases H_full without inflating lambda.
            max_swing = float(np.max(row_slot_swings[i0 : i0 + n_phases]))
            lam = max(0.25, float(prm["kappa_pen"]) * max(max_swing, 0.25))
            lambda_penalties[s] = lam
            # (sum_{p} x_p - 1)^2 = -sum_p x_p + 2 sum_{a<b} x_a x_b + 1
            offset_full += lam
            for a in range(n_phases):
                q_full[i0 + a] -= lam
                for b in range(a + 1, n_phases):
                    J_full[i0 + a, i0 + b] += 2.0 * lam
                    J_full[i0 + b, i0 + a] += 2.0 * lam

    Q_upper = np.diag(q_full) + np.triu(J_full, k=1)

    return ClampedQUBOInstance(
        junction_ids=jids,
        n_phases=n_phases,
        horizon_k=K,
        clamped_slots=clamped_slots,
        locked_phase_by_node=locked_phase,
        slot_blocks=slot_blocks,
        n_nominal=n_nominal,
        n_free=n_free,
        nnz_coupling_free=nnz_coupling_free,
        q_obj=q_obj,
        J_obj=J_obj,
        offset_obj=offset_obj,
        Q_upper=Q_upper,
        q_full=q_full,
        J_full=J_full,
        offset_full=offset_full,
        lambda_penalties=lambda_penalties,
        phase_benefits=B_up,
    )
