"""Baseline and QUBO/MPC controllers with per-node `decide` and multi-node `decide_network` hooks.

Controllers only receive 55 m ROI `NodeObservation` dicts; global SUMO state is never accessed.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from src.config import ensure_sumo_tools
from src.ising_competitors import solve_sa, solve_simulated_bifurcation, solve_sqa
from tabu_fpga_core import PHASE_GROUPS_4, RecedingHorizonTabuController, build_traffic_qubo, validate_node_observations

ensure_sumo_tools()
import traci  # noqa: E402


def compute_fixed_durations(cfg: dict[str, Any], demand: dict[str, Any],
                            tls_meta: dict[str, Any]) -> dict[str, list[int]]:
    """Allocate green time by PCU demand, respecting min/max and 5 s grid."""
    ft = cfg["signal"]["fixed_time"]
    total = float(ft["cycle_green_total_s"])
    gmin = float(ft["min_phase_green_s"])
    gmax = float(ft["max_phase_green_s"])
    step = float(ft["round_to_s"])
    fallback = list(ft.get("fallback_weights", []))
    out: dict[str, list[int]] = {}
    for tl_id, tm in tls_meta.items():
        n = len(tm["green_indices"])
        pd = demand.get("phase_demand_pcu", {}).get(tl_id, {})
        weights = [float(pd.get(str(i), 0.0)) for i in range(n)]
        if sum(weights) <= 0:
            if len(fallback) >= n:
                weights = [float(x) for x in fallback[:n]]
            else:
                weights = [1.0] * n
        total_units = max(n * int(gmin / step), int(round(total / step)))
        min_units = int(math.ceil(gmin / step))
        max_units = int(math.floor(gmax / step))
        rem_units = max(0, total_units - min_units * n)
        wsum = sum(weights) or 1.0
        quotas = [rem_units * w / wsum for w in weights]
        units = [min_units + int(math.floor(q)) for q in quotas]
        left = total_units - sum(units)
        order = sorted(range(n), key=lambda i: (quotas[i] - math.floor(quotas[i])),
                       reverse=True)
        k = 0
        while left > 0:
            i = order[k % n]
            if units[i] < max_units:
                units[i] += 1
                left -= 1
            k += 1
            if k > n * total_units:
                break
        out[tl_id] = [int(u * step) for u in units]
    return out


class BaseController:
    name = "base"

    def __init__(self, cfg: dict[str, Any], tls_meta: dict[str, Any]):
        self.cfg = cfg
        self.tls_meta = tls_meta
        self.phase_durations: dict[str, list[int]] = {}

    def activate(self, tl_id: str) -> None:
        pass

    def decide(self, state: dict[str, Any]) -> int | None:
        return None


class FixedTimeController(BaseController):
    name = "fixed"

    def __init__(self, cfg: dict[str, Any], tls_meta: dict[str, Any],
                 demand: dict[str, Any]):
        super().__init__(cfg, tls_meta)
        self.phase_durations = compute_fixed_durations(cfg, demand, tls_meta)

    def decide(self, state: dict[str, Any]) -> int | None:
        sig = state["signal"]
        if sig["signal_mode"] != "GREEN":
            return None
        tl_id = state["junction_id"]
        durations = self.phase_durations[tl_id]
        cur = int(sig["current_phase"]) - 1
        if cur < 0 or cur >= len(durations):
            return None
        if float(sig["elapsed_green_s"]) + 1e-9 >= durations[cur]:
            return (cur + 1) % len(durations)
        return None


class ActuatedController(BaseController):
    name = "actuated"

    def activate(self, tl_id: str) -> None:
        traci.trafficlight.setProgram(tl_id, self.cfg["signal"]["program_actuated_id"])

    def decide(self, state: dict[str, Any]) -> int | None:
        return None


class MaxPressureController(BaseController):
    """Passenger-weighted 12-lane-group Max-Pressure controller (K=1 greedy baseline)."""
    name = "max_pressure"

    def __init__(self, cfg: dict[str, Any], tls_meta: dict[str, Any]):
        super().__init__(cfg, tls_meta)
        self.min_green_s = float(cfg["signal"]["min_green_s"])

    def decide(self, state: dict[str, Any]) -> int | None:
        sig = state["signal"]
        if sig["signal_mode"] != "GREEN":
            return None
        if float(sig["elapsed_green_s"]) + 1e-9 < self.min_green_s:
            return None
        cur = int(sig["current_phase"]) - 1
        n_phases = len(self.tls_meta[state["junction_id"]]["green_indices"])
        inst = build_traffic_qubo([state], cfg=self.cfg, meta=None, n_phases=n_phases)
        b_vec = inst.phase_benefits[state["junction_id"]].copy()
        # Account for switching lost-time hysteresis (only switch if new phase exceeds current by 15%)
        best_p = int(np.argmax(b_vec))
        if best_p != cur and b_vec[best_p] > max(1e-4, 1.15 * b_vec[cur]):
            return best_p
        return None


class QueueMPCController(BaseController):
    """Non-QUBO Model-Based Controller optimizing exact piecewise-linear queue evolution via Beam Search."""
    name = "queue_mpc"

    def __init__(self, cfg: dict[str, Any], tls_meta: dict[str, Any], beam_width: int = 28):
        super().__init__(cfg, tls_meta)
        self.min_green_s = float(cfg["signal"]["min_green_s"])
        self.beam_width = beam_width

    def decide(self, state: dict[str, Any]) -> int | None:
        sig = state["signal"]
        if sig["signal_mode"] != "GREEN" or float(sig["elapsed_green_s"]) + 1e-9 < self.min_green_s:
            return None
        cur = int(sig["current_phase"]) - 1
        jid = state["junction_id"]
        n_phases = len(self.tls_meta[jid]["green_indices"])
        qcfg = self.cfg.get("qubo_tabu", {})
        K = int(qcfg.get("horizon_k", 8))
        dt = float(self.cfg["simulation"]["decision_interval_s"])
        rho = float(qcfg.get("discount_rho", 0.85))
        sat_map = qcfg.get("sat_flow_pcu_s", {"bus_right": 0.48, "through": 0.58, "left": 0.45})
        pcu_map = self.cfg["metrics"]["pcu_map"]
        ppl_map = self.cfg["metrics"]["persons_map"]
        min_slots = max(1, int(math.ceil(self.min_green_s / dt)))

        # Extract initial 12-group queues, arrivals, saturation flows, and passenger weights
        g_list = []
        gmap = {(g["approach"], g["group"]): g for g in state["groups"]}
        p_grps = PHASE_GROUPS_4 if n_phases == 4 else {
            0: [("N", "through"), ("S", "through")],
            1: [("E", "through"), ("W", "through")],
        }
        grp_to_phase: dict[int, int] = {}
        for p_idx, pairs in p_grps.items():
            for pair in pairs:
                g = gmap.get(pair, {})
                q0 = float(g.get("queue_pcu", 0.0))
                arr = float(g.get("arrivals_pcu_s", 0.0))
                sat = float(sat_map.get(pair[1], 0.50))
                denom = (pcu_map["car"] * g.get("n_car", 0)
                         + pcu_map["motorbike"] * g.get("n_motorbike", 0)
                         + pcu_map["bus"] * g.get("n_bus", 0))
                if q0 > 1e-6 and denom > 1e-6:
                    w = (ppl_map["car"] * g.get("n_car", 0)
                         + ppl_map["motorbike"] * g.get("n_motorbike", 0)
                         + ppl_map["bus"] * g.get("n_bus", 0)) / denom
                else:
                    w = 2.45
                if g.get("bus_waiting", 0) > 0:
                    w *= (1.0 + 0.65 * float(g.get("bus_head_wait_s", 0.0)) / 60.0)
                grp_idx = len(g_list)
                g_list.append((q0, arr, sat, w))
                grp_to_phase[grp_idx] = p_idx

        q_init = np.array([x[0] for x in g_list], dtype=np.float64)
        arr_dt = np.array([x[1] * dt for x in g_list], dtype=np.float64)
        sat_dt = np.array([x[2] * dt for x in g_list], dtype=np.float64)
        weights = np.array([x[3] for x in g_list], dtype=np.float64)
        phase_mask = np.zeros((n_phases, len(g_list)), dtype=np.float64)
        for gi, pi in grp_to_phase.items():
            phase_mask[pi, gi] = 1.0

        # Beam state: (cum_weighted_queue_cost, first_action, last_phase, green_run_slots, in_trans, q_vec)
        init_run = max(min_slots, int(float(sig["elapsed_green_s"]) // dt))
        beam = [(0.0, cur, cur, init_run, False, q_init)]

        for k in range(1, K + 1):
            disc = rho ** (k - 1)
            next_beam = []
            for cost, first_p, last_p, run_len, in_tr, q_vec in beam:
                if in_tr:
                    # Just finished 1-slot yellow+all-red transition -> now enters first green slot of last_p
                    cands = [(last_p, 1, False, 1.0)]
                elif run_len < min_slots:
                    # Must hold last_p to satisfy min_green
                    cands = [(last_p, run_len + 1, False, 1.0)]
                else:
                    cands = [(last_p, run_len + 1, False, 1.0)]
                    for p_new in range(n_phases):
                        if p_new != last_p:
                            # Switching consumes 1 full slot of lost time (0 effective green in this slot)
                            cands.append((p_new, 0, True, 0.0))

                for p_sel, new_run, new_tr, g_eff in cands:
                    act0 = p_sel if k == 1 else first_p
                    discharge = g_eff * sat_dt * phase_mask[p_sel]
                    q_next = np.maximum(0.0, q_vec + arr_dt - discharge)
                    step_cost = cost + disc * float(np.dot(weights, q_next))
                    next_beam.append((step_cost, act0, p_sel, new_run, new_tr, q_next))

            next_beam.sort(key=lambda item: item[0])
            beam = next_beam[: self.beam_width]

        best_first = beam[0][1]
        return best_first if best_first != cur else None


class TabuQUBOController(BaseController):
    """Multi-intersection Receding-Horizon QUBO Controller powered by tabu_fpga_core (or Ising competitors)."""

    def __init__(
        self,
        cfg: dict[str, Any],
        tls_meta: dict[str, Any],
        meta: dict[str, Any] | None = None,
        solver_backend: str = "tabu",      # "tabu" | "sa" | "sqa" | "dsb"
        bit_width: int | None = 12,        # None or 0 => float64; >0 => signed B-bit fixed-point
        dump_qubo_dir: Path | None = None,
        seed: int = 42,
    ):
        super().__init__(cfg, tls_meta)
        self.meta = meta
        self.solver_backend = solver_backend
        self.bit_width = None if (bit_width is None or bit_width <= 0) else int(bit_width)
        self.dump_qubo_dir = dump_qubo_dir
        self.seed = int(seed)
        self.name = f"{solver_backend}_qubo"
        self.prev_schedule: dict[str, list[int]] | None = None
        self.max_iters = int(cfg.get("qubo_tabu", {}).get("max_iters", 160))
        self.step_counter = 0
        self.telemetry_log: list[dict[str, Any]] = []
        self._core_tabu: RecedingHorizonTabuController | None = None
        if self.solver_backend == "tabu":
            self._core_tabu = RecedingHorizonTabuController(
                cfg=cfg,
                meta=meta,
                bit_width=self.bit_width,
                max_iters=self.max_iters,
                seed=self.seed,
                validate_inputs=True,
                enforce_register_widths=True,
            )
            self.telemetry_log = self._core_tabu.telemetry_log

    def decide_network(self, node_dicts: list[dict[str, Any]]) -> dict[str, int | None]:
        if not node_dicts:
            return {}
        first_jid = node_dicts[0]["junction_id"]
        n_phases = len(self.tls_meta[first_jid]["green_indices"])
        if self._core_tabu is not None:
            commands = self._core_tabu.decide_network(
                node_dicts, n_phases=n_phases, dump_qubo_dir=self.dump_qubo_dir
            )
            self.prev_schedule = self._core_tabu.prev_schedule
            self.step_counter = self._core_tabu.step_counter
            return commands

        validate_node_observations(node_dicts, n_phases=n_phases)
        inst = build_traffic_qubo(
            node_dicts, cfg=self.cfg, meta=self.meta, n_phases=n_phases
        )
        self.step_counter += 1

        if self.dump_qubo_dir is not None and inst.n_free >= 8:
            self.dump_qubo_dir.mkdir(parents=True, exist_ok=True)
            sim_t = int(round(float(node_dicts[0]["sim_time_s"])))
            np.savez_compressed(
                self.dump_qubo_dir / f"qubo_t{sim_t:04d}.npz",
                q_obj=inst.q_obj,
                J_obj=inst.J_obj,
                offset_obj=inst.offset_obj,
                q_full=inst.q_full,
                J_full=inst.J_full,
                Q_upper=inst.Q_upper,
                offset_full=inst.offset_full,
                n_nominal=inst.n_nominal,
                n_free=inst.n_free,
                n_phases=inst.n_phases,
                nnz_coupling_free=inst.nnz_coupling_free,
            )

        if self.solver_backend == "sa":
            c_res = solve_sa(
                inst, bit_width=self.bit_width, use_warm_start=True,
                prev_full_schedule=self.prev_schedule, seed=self.seed + self.step_counter,
            )
            full_sched, solve_ms, valid, e_obj = (
                c_res.full_schedule, c_res.solve_time_ms, c_res.is_onehot_valid, c_res.energy_obj_float
            )
        elif self.solver_backend == "sqa":
            c_res = solve_sqa(
                inst, bit_width=self.bit_width, seed=self.seed + self.step_counter
            )
            full_sched, solve_ms, valid, e_obj = (
                c_res.full_schedule, c_res.solve_time_ms, c_res.is_onehot_valid, c_res.energy_obj_float
            )
        elif self.solver_backend == "dsb":
            c_res = solve_simulated_bifurcation(
                inst, bit_width=self.bit_width, mode="dSB", seed=self.seed + self.step_counter
            )
            full_sched, solve_ms, valid, e_obj = (
                c_res.full_schedule, c_res.solve_time_ms, c_res.is_onehot_valid, c_res.energy_obj_float
            )
        else:
            raise ValueError(f"Unknown solver_backend: {self.solver_backend}")

        self.prev_schedule = full_sched
        self.telemetry_log.append({
            "sim_time_s": float(node_dicts[0]["sim_time_s"]),
            "n_free": inst.n_free,
            "nnz_coupling_free": inst.nnz_coupling_free,
            "solve_ms": round(solve_ms, 3),
            "valid_onehot": int(valid),
            "energy_obj": round(e_obj, 4),
        })

        # Emit phase switch command ONLY for junctions currently eligible to switch to a different phase
        commands: dict[str, int | None] = {}
        node_by_id = {n["junction_id"]: n for n in node_dicts}
        min_g = float(self.cfg["signal"]["min_green_s"])
        for jid, p_list in full_sched.items():
            sig = node_by_id[jid]["signal"]
            cur = int(sig["current_phase"]) - 1
            desired = int(p_list[0])
            if (
                sig["signal_mode"] == "GREEN"
                and float(sig["elapsed_green_s"]) + 1e-9 >= min_g
                and desired != cur
            ):
                commands[jid] = desired
            else:
                commands[jid] = None
        return commands
