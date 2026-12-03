"""Pure-Python / FPGA-Host Receding-Horizon Tabu Controller & Observation Validator.

Strictly zero SUMO/TraCI dependencies so embedded hosts (ARM SoC, FPGA control plane,
camera pipelines) can reuse the exact same closed-loop decision logic and telemetry schema.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from .qubo_builder import ClampedQUBOInstance, build_traffic_qubo
from .tabu_fixed_point import TabuSolveResult, solve_fp_swap_tabu


def validate_node_observations(
    node_states: list[dict[str, Any]],
    n_phases: int | None = None,
) -> None:
    """Validate 55 m ROI NodeObservation schema before QUBO formulation.

    Raises ValueError with an explicit reason if required fields are missing or non-finite.
    """
    if not isinstance(node_states, list) or len(node_states) == 0:
        raise ValueError("node_states must be a non-empty list of NodeObservation dicts.")

    seen_jids: set[str] = set()
    for idx, node in enumerate(node_states):
        if not isinstance(node, dict):
            raise ValueError(f"node_states[{idx}] must be a dict.")
        jid = node.get("junction_id")
        if not isinstance(jid, str) or not jid.strip():
            raise ValueError(f"node_states[{idx}]['junction_id'] must be a non-empty string.")
        if jid in seen_jids:
            raise ValueError(f"Duplicate junction_id detected in node_states: '{jid}'.")
        seen_jids.add(jid)

        sig = node.get("signal")
        if not isinstance(sig, dict):
            raise ValueError(f"Junction '{jid}' is missing a 'signal' dict.")
        for num_k in ("elapsed_green_s", "remaining_transition_s"):
            if num_k in sig:
                val = float(sig[num_k])
                if not math.isfinite(val) or val < -1e-6:
                    raise ValueError(f"Junction '{jid}' signal['{num_k}'] invalid: {val}")
        if n_phases is not None and "current_phase" in sig:
            cp = int(sig["current_phase"])
            if cp < 1 or cp > n_phases:
                raise ValueError(
                    f"Junction '{jid}' signal['current_phase']={cp} outside 1..{n_phases}."
                )

        groups = node.get("groups")
        if not isinstance(groups, list) or len(groups) == 0:
            raise ValueError(f"Junction '{jid}' must define a non-empty 'groups' list.")
        for g_idx, grp in enumerate(groups):
            if not isinstance(grp, dict) or "approach" not in grp or "group" not in grp:
                raise ValueError(f"Junction '{jid}' groups[{g_idx}] missing 'approach'/'group'.")
            for gk in ("queue_pcu", "arrivals_pcu_s", "red_elapsed_s", "bus_head_wait_s"):
                if gk in grp:
                    val = float(grp[gk])
                    if not math.isfinite(val) or val < -1e-6:
                        raise ValueError(
                            f"Junction '{jid}' group({grp['approach']},{grp['group']}) "
                            f"invalid {gk}={val}"
                        )
            for ck in ("n_car", "n_motorbike", "n_bus"):
                if ck in grp and int(grp[ck]) < 0:
                    raise ValueError(
                        f"Junction '{jid}' group({grp['approach']},{grp['group']}) "
                        f"negative {ck}={grp[ck]}"
                    )

        for edge_id, occ in node.get("link_occupancy_uv", {}).items():
            ov = float(occ)
            if not math.isfinite(ov) or ov < -1e-6:
                raise ValueError(f"Junction '{jid}' invalid occupancy for edge '{edge_id}': {ov}")


class RecedingHorizonTabuController:
    """SUMO-independent multi-intersection receding-horizon FP-SW-Tabu controller."""

    def __init__(
        self,
        cfg: dict[str, Any] | None = None,
        meta: dict[str, Any] | None = None,
        n_phases: int = 4,
        bit_width: int | None = 12,
        max_iters: int | None = None,
        seed: int = 42,
        validate_inputs: bool = True,
        enforce_register_widths: bool = True,
    ):
        self.cfg = cfg or {}
        self.meta = meta
        self.default_n_phases = int(n_phases)
        self.bit_width = None if (bit_width is None or bit_width <= 0) else int(bit_width)
        cfg_iters = int(self.cfg.get("qubo_tabu", {}).get("max_iters", 160))
        self.max_iters = int(max_iters) if max_iters is not None else cfg_iters
        self.seed = int(seed)
        self.validate_inputs = bool(validate_inputs)
        self.enforce_register_widths = bool(enforce_register_widths)
        self.prev_schedule: dict[str, list[int]] | None = None
        self.step_counter = 0
        self.telemetry_log: list[dict[str, Any]] = []
        self.last_result: TabuSolveResult | None = None

    def reset(self) -> None:
        self.prev_schedule = None
        self.step_counter = 0
        self.telemetry_log.clear()
        self.last_result = None

    def build_instance(
        self,
        node_dicts: list[dict[str, Any]],
        n_phases: int | None = None,
    ) -> ClampedQUBOInstance:
        eff_phases = int(n_phases) if n_phases is not None else self.default_n_phases
        if self.validate_inputs:
            validate_node_observations(node_dicts, n_phases=eff_phases)
        return build_traffic_qubo(
            node_dicts, cfg=self.cfg, meta=self.meta, n_phases=eff_phases
        )

    def decide_network(
        self,
        node_dicts: list[dict[str, Any]],
        n_phases: int | None = None,
        dump_qubo_dir: Path | None = None,
    ) -> dict[str, int | None]:
        if not node_dicts:
            return {}
        inst = self.build_instance(node_dicts, n_phases=n_phases)
        self.step_counter += 1

        if dump_qubo_dir is not None and inst.n_free >= 8:
            dump_qubo_dir.mkdir(parents=True, exist_ok=True)
            sim_t = int(round(float(node_dicts[0].get("sim_time_s", self.step_counter))))
            np.savez_compressed(
                dump_qubo_dir / f"qubo_t{sim_t:04d}.npz",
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

        res = solve_fp_swap_tabu(
            inst,
            bit_width=self.bit_width,
            use_warm_start=True,
            prev_full_schedule=self.prev_schedule,
            max_iters=self.max_iters,
            seed=self.seed + self.step_counter,
            enforce_register_widths=self.enforce_register_widths,
        )
        self.last_result = res
        self.prev_schedule = res.full_schedule
        self.telemetry_log.append({
            "sim_time_s": float(node_dicts[0].get("sim_time_s", 0.0)),
            "n_free": inst.n_free,
            "nnz_coupling_free": inst.nnz_coupling_free,
            "solve_ms": round(res.solve_time_ms, 3),
            "valid_onehot": int(res.is_onehot_valid),
            "energy_obj": round(res.best_energy_obj_float, 4),
            "overflow_violations": int(res.overflow_violations),
            "peak_abs_G": int(res.peak_abs_G),
            "peak_abs_dE": int(res.peak_abs_dE),
            "peak_abs_E": int(res.peak_abs_E),
        })

        commands: dict[str, int | None] = {}
        node_by_id = {n["junction_id"]: n for n in node_dicts}
        min_g = float(self.cfg.get("signal", {}).get("min_green_s", 10.0))
        for jid, p_list in res.full_schedule.items():
            sig = node_by_id[jid]["signal"]
            cur = int(sig.get("current_phase", 1)) - 1
            desired = int(p_list[0])
            if (
                str(sig.get("signal_mode", "GREEN")).upper() == "GREEN"
                and float(sig.get("elapsed_green_s", 0.0)) + 1e-9 >= min_g
                and desired != cur
            ):
                commands[jid] = desired
            else:
                commands[jid] = None
        return commands
