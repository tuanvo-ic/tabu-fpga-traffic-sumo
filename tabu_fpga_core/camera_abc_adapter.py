"""Adapter bridging camera vehicle-count JSON (like Code_QUBO_ABC/lane_counts.json) to tabu_fpga_core."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .hardware_fsm_model import HardwareSafetyFSM
from .qubo_builder import build_traffic_qubo
from .tabu_fixed_point import solve_fp_swap_tabu


def camera_counts_to_node_observation(
    counts_by_approach: dict[str, dict[str, int]],
    fsm_snapshot: dict[str, Any],
    junction_id: str = "CAM_J00",
    window_s: float = 15.0,
) -> dict[str, Any]:
    """Convert raw camera detections per approach into standard 12-lane-group NodeObservation."""
    groups = []
    for side in ("N", "S", "E", "W"):
        info = counts_by_approach.get(side, {})
        n_car = max(0, int(info.get("car", 0)))
        n_mb = max(0, int(info.get("motorbike", 0)))
        n_bus = max(0, int(info.get("bus", 0)))
        non_bus_pcu = 1.0 * n_car + 0.3 * n_mb
        bus_pcu = 2.5 * n_bus

        # Split non-bus vehicles across 3 lane groups (20% right on lane 0, 60% straight on lane 1, 20% left on lane 2)
        # while assigning 100% of buses (2.5 PCU/bus) strictly to lane 0 (`bus_right`) for exact PCU conservation.
        shares = {"bus_right": 0.20, "through": 0.60, "left": 0.20}
        car_r = int(round(n_car * shares["bus_right"]))
        car_l = min(n_car - car_r, int(round(n_car * shares["left"])))
        car_t = max(0, n_car - car_r - car_l)
        car_by_grp = {"bus_right": car_r, "through": car_t, "left": car_l}

        mb_r = int(round(n_mb * shares["bus_right"]))
        mb_l = min(n_mb - mb_r, int(round(n_mb * shares["left"])))
        mb_t = max(0, n_mb - mb_r - mb_l)
        mb_by_grp = {"bus_right": mb_r, "through": mb_t, "left": mb_l}

        for idx, gname in enumerate(("bus_right", "through", "left")):
            sh = shares[gname]
            g_bus = n_bus if gname == "bus_right" else 0
            g_pcu = non_bus_pcu * sh + (bus_pcu if gname == "bus_right" else 0.0)
            groups.append({
                "approach": side,
                "group": gname,
                "lanes": [idx],
                "queue_pcu": round(g_pcu, 4),
                "n_car": car_by_grp[gname],
                "n_motorbike": mb_by_grp[gname],
                "n_bus": g_bus,
                "arrivals_pcu_s": round(g_pcu / max(window_s, 1.0), 4),
                "head_wait_s": 0.0,
                "red_elapsed_s": float(info.get("red_elapsed_s", 15.0)),
                "occupancy": min(1.0, g_pcu / 15.0),
                "occupancy_near": min(1.0, g_pcu / 8.0),
                "occupancy_mid": min(1.0, g_pcu / 15.0),
                "occupancy_far": 0.0,
                "bus_waiting": g_bus,
                "bus_head_wait_s": 25.0 if g_bus > 0 else 0.0,
            })
    return {
        "sim_time_s": 0.0,
        "junction_id": junction_id,
        "signal": fsm_snapshot,
        "groups": groups,
        "link_occupancy_uv": {},
    }


def run_on_abc_lane_counts(json_path: str | Path, bit_width: int = 12) -> list[dict[str, Any]]:
    """Run FP-SW-Tabu directly on the team's legacy `Code_QUBO_ABC/lane_counts.json`."""
    data = json.loads(Path(json_path).read_text(encoding="utf-8"))
    lanes = data.get("lanes", {})
    win_s = float(data.get("window_s", 15.0))
    fsm = HardwareSafetyFSM(tl_id="CAM_J00")
    fsm.timer_s = 15
    fsm.fsm_state = "GREEN_ELIGIBLE"

    l1 = { (w["start_s"], w["end_s"]): w["count"] for w in lanes.get("lane_1", {}).get("windows", []) }
    l2 = { (w["start_s"], w["end_s"]): w["count"] for w in lanes.get("lane_2", {}).get("windows", []) }
    l3 = { (w["start_s"], w["end_s"]): w["count"] for w in lanes.get("lane_3", {}).get("windows", []) }
    common = sorted(set(l1) & set(l2) & set(l3))

    prev_sched = None
    outputs = []
    for (s_t, e_t) in common:
        obs = camera_counts_to_node_observation(
            counts_by_approach={
                "N": {"motorbike": l1[(s_t, e_t)]},
                "E": {"motorbike": l2[(s_t, e_t)]},
                "W": {"motorbike": l3[(s_t, e_t)]},
                "S": {"motorbike": 0},
            },
            fsm_snapshot=fsm.snapshot(),
            window_s=win_s,
        )
        inst = build_traffic_qubo([obs])
        res = solve_fp_swap_tabu(inst, bit_width=bit_width, use_warm_start=True, prev_full_schedule=prev_sched)
        prev_sched = res.full_schedule
        tgt = inst.first_slot_targets(res.best_phases)["CAM_J00"]
        fsm.request_phase(tgt)
        for _ in range(5):
            fsm.tick_1hz()
        outputs.append({
            "window": f"{s_t}-{e_t}s",
            "counts": [l1[(s_t, e_t)], l2[(s_t, e_t)], l3[(s_t, e_t)]],
            "target_phase": f"P{tgt + 1}",
            "schedule_8slots": [f"P{p + 1}" for p in res.full_schedule["CAM_J00"]],
            "energy_obj": round(res.best_energy_obj_float, 4),
            "solve_ms": round(res.solve_time_ms, 3),
        })
    return outputs
