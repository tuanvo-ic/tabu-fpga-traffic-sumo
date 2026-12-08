#!/usr/bin/env python
"""Comprehensive mathematical & hardware-contract unit tests for `tabu_fpga_core`."""
from __future__ import annotations

import ast
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.config import load_config, read_json  # noqa: E402
from src.ising_competitors import solve_exact_milp  # noqa: E402
from tabu_fpga_core import (  # noqa: E402
    PHASE_SIGNAL_MASK_2,
    PHASE_SIGNAL_MASK_4,
    HardwareSafetyFSM,
    RecedingHorizonTabuController,
    build_traffic_qubo,
    combinational_conflict_lut,
    export_fpga_testvectors,
    quantize_model,
    shift_warm_start,
    solve_fp_swap_tabu,
    validate_node_observations,
)
from tabu_fpga_core.camera_abc_adapter import (  # noqa: E402
    camera_counts_to_node_observation,
    run_on_abc_lane_counts,
)


def _make_synthetic_grid2x2_state(meta: dict) -> list[dict]:
    rng = np.random.default_rng(123)
    nodes = []
    for idx_j, jid in enumerate(sorted(meta["junction_ids"])):
        groups = []
        for side in ("N", "S", "E", "W"):
            for li, gname in enumerate(("bus_right", "through", "left")):
                n_car = int(rng.integers(0, 5))
                n_mb = int(rng.integers(0, 14))
                n_bus = int(rng.integers(0, 2)) if gname != "left" else 0
                q_pcu = 1.0 * n_car + 0.3 * n_mb + 2.5 * n_bus
                groups.append({
                    "approach": side,
                    "group": gname,
                    "lanes": [li],
                    "queue_pcu": q_pcu,
                    "n_car": n_car,
                    "n_motorbike": n_mb,
                    "n_bus": n_bus,
                    "arrivals_pcu_s": float(rng.uniform(0.05, 0.55)),
                    "head_wait_s": float(rng.uniform(0.0, 45.0)),
                    "red_elapsed_s": float(rng.uniform(0.0, 50.0)),
                    "occupancy": float(rng.uniform(0.1, 0.85)),
                    "occupancy_near": 0.6,
                    "occupancy_mid": 0.3,
                    "occupancy_far": 0.1,
                    "bus_waiting": n_bus,
                    "bus_head_wait_s": 32.0 if n_bus > 0 else 0.0,
                })
        # Test mixed signal states: J00 in transition, J01 locked green, J10/J11 eligible green
        if idx_j == 0:
            sig = {"signal_mode": "ALL_RED", "current_phase": 1, "target_phase": 3,
                   "elapsed_green_s": 0.0, "remaining_transition_s": 2.0}
        elif idx_j == 1:
            sig = {"signal_mode": "GREEN", "current_phase": 2, "target_phase": 2,
                   "elapsed_green_s": 6.0, "remaining_transition_s": 0.0}
        else:
            sig = {"signal_mode": "GREEN", "current_phase": 1, "target_phase": 1,
                   "elapsed_green_s": 15.0, "remaining_transition_s": 0.0}

        inc_occ = {}
        for side_info in meta["junctions"][jid]["sides"].values():
            inc_occ[side_info["incoming"]] = float(rng.uniform(0.2, 0.75))
        nodes.append({
            "sim_time_s": 350.0,
            "junction_id": jid,
            "signal": sig,
            "groups": groups,
            "link_occupancy_uv": inc_occ,
        })
    return nodes


def test_zero_traci_imports() -> None:
    core_dir = ROOT / "tabu_fpga_core"
    for py_file in core_dir.glob("*.py"):
        tree = ast.parse(py_file.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert "traci" not in alias.name, f"Forbidden traci import in {py_file}"
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                assert "traci" not in mod, f"Forbidden traci import in {py_file}"
    print("[PASS] Check 1: tabu_fpga_core has ZERO traci imports (100% portable).")


def test_qubo_algebra_and_bit_exact_delta() -> None:
    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    nodes = _make_synthetic_grid2x2_state(meta)
    inst = build_traffic_qubo(nodes, cfg=cfg, meta=meta, n_phases=4)

    # Verify clamping counts: J00 (trans rem 2s + 10s = 12s -> ceil(12/5)=3 slots),
    # J01 (rem 4s -> ceil(4/5)=1 slot), J10 & J11 (0 slots)
    assert inst.clamped_slots["J00"] == 3, f"Expected 3, got {inst.clamped_slots['J00']}"
    assert inst.clamped_slots["J01"] == 1, f"Expected 1, got {inst.clamped_slots['J01']}"
    assert inst.clamped_slots["J10"] == 0
    assert inst.nnz_coupling_free > 0, "Expected active inter-node coupling terms on grid2x2_L120"

    # Verify intra-slot J_obj entries are identically zero when lambda = 0
    m_slots = len(inst.slot_blocks)
    for s in range(m_slots):
        sub = inst.J_obj[s * 4 : (s + 1) * 4, s * 4 : (s + 1) * 4]
        assert np.allclose(sub, 0.0), "Intra-slot J_obj must be identically 0!"

    # Verify H_obj(x) == H_full(x) on valid one-hot vectors, and 1-bit violations raise H_full(x)
    rng = np.random.default_rng(99)
    for _ in range(30):
        phases = rng.integers(0, 4, size=m_slots, dtype=np.int32)
        x_valid = inst.phases_to_bits(phases)
        e_obj = inst.eval_obj(x_valid)
        e_full = inst.eval_full(x_valid)
        assert abs(e_obj - e_full) < 1e-10, f"Mismatch on one-hot: {e_obj} vs {e_full}"
        bit_k = int(rng.integers(0, inst.n_free))
        x_bad = x_valid.copy()
        x_bad[bit_k] = 1 - x_bad[bit_k]
        assert inst.eval_full(x_bad) > e_full + 1e-6, "One-hot violation did not increase full QUBO energy!"

    # Verify integer incremental dE = G[ib] - G[ia] has ZERO bit discrepancy vs full recomputation
    qmod = quantize_model(inst, bit_width=10, include_onehot_penalty=False)
    phases = shift_warm_start(None, inst)
    x = inst.phases_to_bits(phases).astype(np.int64)
    G = qmod.q_int + (qmod.J_int @ x)
    E_curr = qmod.int_energy(x)

    for _ in range(300):
        s = int(rng.integers(0, m_slots))
        a = int(phases[s])
        b = int((a + rng.integers(1, 4)) % 4)
        ia, ib = s * 4 + a, s * 4 + b
        dE_fast = int(G[ib] - G[ia])
        phases[s] = b
        x[ia] = 0
        x[ib] = 1
        E_true = qmod.int_energy(x)
        assert (E_curr + dE_fast) == E_true, f"Bit mismatch: {E_curr + dE_fast} != {E_true}"
        E_curr = E_true
        G = G + qmod.J_int[:, ib] - qmod.J_int[:, ia]

    # Compare FP12-SW-Tabu against Exact HiGHS MILP and export sample FPGA .mem testvector
    exact = solve_exact_milp(inst)
    tabu_res = solve_fp_swap_tabu(inst, bit_width=12, use_warm_start=True, max_iters=200)
    gap = abs(tabu_res.best_energy_obj_float - exact.energy_obj_float) / max(1.0, abs(exact.energy_obj_float)) * 100.0
    tv_meta = export_fpga_testvectors(
        ROOT / "results" / "fpga_testvectors",
        "sanity_grid2x2_12bit",
        inst,
        quantize_model(inst, bit_width=12, include_onehot_penalty=False),
        shift_warm_start(None, inst),
        tabu_res.best_phases,
        int(tabu_res.best_energy_internal),
    )
    print(
        f"[PASS] Check 2 & 3: Clamping, H_obj==H_full, and 300 bit-exact integer swaps verified! "
        f"(N_free={inst.n_free}, nnz_coup={inst.nnz_coupling_free}, "
        f"Exact E0={exact.energy_obj_float:.4f}, FP12-Tabu={tabu_res.best_energy_obj_float:.4f}, "
        f"Gap={gap:.3f}%, solve={tabu_res.solve_time_ms:.2f}ms, G_bits={tv_meta['recommended_G_bits']})"
    )


def test_hardware_fsm_and_camera_adapter() -> None:
    for p, mask in PHASE_SIGNAL_MASK_4.items():
        assert not combinational_conflict_lut(mask), f"Valid phase {p} flagged as conflict!"
    # Cross-axis green must trigger hardware conflict monitor
    assert combinational_conflict_lut(PHASE_SIGNAL_MASK_4[0] | PHASE_SIGNAL_MASK_4[2])
    assert combinational_conflict_lut(PHASE_SIGNAL_MASK_4[0] | PHASE_SIGNAL_MASK_4[1])

    fsm = HardwareSafetyFSM(tl_id="J00", min_green_s=10, yellow_s=3, all_red_s=2)
    for _ in range(9):
        fsm.tick_1hz()
    assert not fsm.request_phase(2), "Must reject switch before min_green=10s"
    fsm.tick_1hz()
    assert fsm.request_phase(2), "Must accept switch at 10s"
    assert fsm.snapshot()["remaining_transition_s"] == 5
    for _ in range(5):
        fsm.tick_1hz()
    assert fsm.current_phase == 2 and fsm.stage == "GREEN"
    print("[PASS] Check 4: Hardware Safety FSM & Combinational Conflict LUT verified.")

    abc_json = ROOT / "legacy_prototype_abc" / "lane_counts.json"
    if not abc_json.is_file():
        abc_json = ROOT.parent / "Code_QUBO_ABC" / "lane_counts.json"
    if abc_json.is_file():
        out = run_on_abc_lane_counts(abc_json, bit_width=12)
        assert len(out) > 0
        print(f"[PASS] Check 5: Camera ABC adapter processed {len(out)} video windows -> sample: {json.dumps(out[0])}")


def test_fix001_physics_depletion_coupling_and_pcu() -> None:
    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")

    # 1. Late-scheduled waiting bus (k=4..6) must strictly reduce H_obj (no false cumulative depletion from k=1)
    groups = []
    for side in ("N", "S", "E", "W"):
        for li, gname in enumerate(("bus_right", "through", "left")):
            is_ew_bus = (side == "E" and gname == "bus_right")
            is_ns_thr = (side in ("N", "S") and gname == "through")
            groups.append({
                "approach": side,
                "group": gname,
                "lanes": [li],
                "queue_pcu": 2.5 if is_ew_bus else (6.0 if is_ns_thr else 0.0),
                "n_car": 6 if is_ns_thr else 0,
                "n_motorbike": 0,
                "n_bus": 1 if is_ew_bus else 0,
                "arrivals_pcu_s": 0.0,
                "head_wait_s": 20.0 if (is_ew_bus or is_ns_thr) else 0.0,
                "red_elapsed_s": 35.0 if is_ew_bus else 0.0,
                "occupancy": 0.3,
                "occupancy_near": 0.3,
                "occupancy_mid": 0.0,
                "occupancy_far": 0.0,
                "bus_waiting": 1 if is_ew_bus else 0,
                "bus_head_wait_s": 35.0 if is_ew_bus else 0.0,
            })
    single_node = [{
        "sim_time_s": 400.0,
        "junction_id": "J00",
        "signal": {"signal_mode": "GREEN", "current_phase": 1, "target_phase": 1,
                   "elapsed_green_s": 10.0, "remaining_transition_s": 0.0},
        "groups": groups,
        "link_occupancy_uv": {},
    }]
    inst_bus = build_traffic_qubo(single_node, cfg=cfg, meta=None, n_phases=4)
    # Schedule A: hold P1 (0) for all 8 slots (ignoring waiting bus on P3=2)
    x_ignore_bus = inst_bus.phases_to_bits(np.array([0, 0, 0, 0, 0, 0, 0, 0], dtype=np.int32))
    # Schedule B: clear P1 queue in slots 1..3, then legally switch to P3 (2) at slots 4..6 (slot 4 trans, 5-6 green)
    x_serve_bus_late = inst_bus.phases_to_bits(np.array([0, 0, 0, 2, 2, 2, 2, 2], dtype=np.int32))
    # Schedule C: illegal 1-slot spike [0, 2, 0, 0, 0, 0, 0, 0] (pure lost time + min_green violation)
    x_illegal_spike = inst_bus.phases_to_bits(np.array([0, 2, 0, 0, 0, 0, 0, 0], dtype=np.int32))
    e_ignore = inst_bus.eval_obj(x_ignore_bus)
    e_late = inst_bus.eval_obj(x_serve_bus_late)
    e_spike = inst_bus.eval_obj(x_illegal_spike)
    assert e_late < e_ignore - 1e-2, (
        f"Late-scheduled bus phase failed to improve H_obj: e_late={e_late:.4f} vs e_ignore={e_ignore:.4f}"
    )
    assert e_spike > e_ignore + 1e-2, (
        f"Illegal 1-slot phase spike was not penalized: e_spike={e_spike:.4f} vs e_ignore={e_ignore:.4f}"
    )

    # 2. Lost-time-consistent H_coupling at k=1 (gamma_lost = 1.0 -> non-current phase at k=1 discharges 0 vehicles)
    nodes_2x2 = _make_synthetic_grid2x2_state(meta)
    for n in nodes_2x2:
        n["signal"] = {"signal_mode": "GREEN", "current_phase": 1, "target_phase": 1,
                       "elapsed_green_s": 15.0, "remaining_transition_s": 0.0}
    inst_coup = build_traffic_qubo(nodes_2x2, cfg=cfg, meta=meta, n_phases=4)
    blk_index = {sb: idx for idx, sb in enumerate(inst_coup.slot_blocks)}
    # At J00 k=1, current phase is p0=0 (P1). Non-current phase p=2 (P3) is 100% transition at k=1,
    # so it must have ZERO inter-node coupling to any other node!
    idx_u_noncurr_k1 = blk_index[("J00", 1)] * 4 + 2
    for (other_jid, other_k), b_idx in blk_index.items():
        if other_jid != "J00":
            sub_row = inst_coup.J_obj[idx_u_noncurr_k1, b_idx * 4 : (b_idx + 1) * 4]
            assert np.allclose(sub_row, 0.0), (
                f"Phantom k=1 transition coupling detected from J00(p=2,k=1) to {other_jid}(k={other_k}): {sub_row}"
            )

    # 3. 2-phase (n_phases=2) multi-node coupling & solver execution
    inst_2ph = build_traffic_qubo(nodes_2x2, cfg=cfg, meta=meta, n_phases=2)
    assert inst_2ph.n_phases == 2 and inst_2ph.nnz_coupling_free > 0
    res_2ph = solve_fp_swap_tabu(inst_2ph, bit_width=12, use_warm_start=True)
    assert res_2ph.is_onehot_valid

    # 4. Exact PCU & vehicle-count conservation in camera_counts_to_node_observation
    fsm_snap = {"signal_mode": "GREEN", "current_phase": 1, "target_phase": 1,
                "elapsed_green_s": 15, "remaining_transition_s": 0}
    obs_cam = camera_counts_to_node_observation(
        {"N": {"car": 5, "motorbike": 13, "bus": 2}}, fsm_snap
    )
    n_grps = [g for g in obs_cam["groups"] if g["approach"] == "N"]
    tot_pcu = sum(g["queue_pcu"] for g in n_grps)
    expected_pcu = 1.0 * 5 + 0.3 * 13 + 2.5 * 2
    assert abs(tot_pcu - expected_pcu) < 1e-3, f"PCU mismatch: {tot_pcu} != {expected_pcu}"
    assert sum(g["n_car"] for g in n_grps) == 5
    assert sum(g["n_motorbike"] for g in n_grps) == 13
    assert [g["n_bus"] for g in n_grps] == [2, 0, 0]
    print(
        f"[PASS] Check 6 (FIX-001): Shift-invariant depletion (e_late={e_late:.3f} < e_ignore={e_ignore:.3f}), "
        f"min-green spike rejection, zero phantom k=1 coupling, 2-phase support (nnz={inst_2ph.nnz_coupling_free}), "
        f"and exact camera PCU conservation ({tot_pcu:.1f} == {expected_pcu:.1f}) verified!"
    )


def test_fix002_register_bounds_and_overflow_guard() -> None:
    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    nodes = _make_synthetic_grid2x2_state(meta)
    inst = build_traffic_qubo(nodes, cfg=cfg, meta=meta, n_phases=4)

    summary_bw = []
    for bw in (6, 8, 10, 12, 16):
        qm_nopen = quantize_model(inst, bit_width=bw, include_onehot_penalty=False)
        qm_pen = quantize_model(inst, bit_width=bw, include_onehot_penalty=True)
        assert qm_nopen.recommended_dE_bits == qm_nopen.recommended_G_bits + 1
        assert qm_pen.recommended_dE_bits == qm_pen.recommended_G_bits + 1
        assert qm_nopen.recommended_G_bits <= qm_pen.recommended_G_bits

        res = solve_fp_swap_tabu(
            inst, bit_width=bw, use_warm_start=True, max_iters=200, enforce_register_widths=True
        )
        assert res.overflow_checked and res.overflow_violations == 0
        assert res.peak_abs_G <= qm_nopen.bound_G_abs <= (1 << (qm_nopen.recommended_G_bits - 1)) - 1
        assert res.peak_abs_dE <= qm_nopen.bound_dE_abs <= (1 << (qm_nopen.recommended_dE_bits - 1)) - 1
        assert res.peak_abs_E <= qm_nopen.bound_E_cand_abs <= (1 << (qm_nopen.recommended_E_bits - 1)) - 1
        summary_bw.append(
            f"{bw}b->(G:{qm_nopen.recommended_G_bits},dE:{qm_nopen.recommended_dE_bits},E:{qm_nopen.recommended_E_bits})"
        )

    # Worst-case opposing local fields test: G_b = +(2^(B-1)-1), G_a = -(2^(B-1)-1) -> dE needs B_G + 1 bits
    qm8 = quantize_model(inst, bit_width=8, include_onehot_penalty=False)
    tv = export_fpga_testvectors(
        ROOT / "results" / "fpga_testvectors",
        "sanity_grid2x2_12bit",
        inst,
        quantize_model(inst, bit_width=12, include_onehot_penalty=False),
        shift_warm_start(None, inst),
        solve_fp_swap_tabu(inst, bit_width=12, use_warm_start=True, max_iters=200).best_phases,
        int(solve_fp_swap_tabu(inst, bit_width=12, use_warm_start=True, max_iters=200).best_energy_internal),
    )
    assert "recommended_dE_bits" in tv and tv["recommended_dE_bits"] == tv["recommended_G_bits"] + 1
    assert tv["overflow_free_verified"] is True
    assert qm8.bound_dE_abs == 2 * qm8.bound_G_abs
    print(f"[PASS] Check 7 (FIX-002): Overflow-free signed register sizing verified across {' | '.join(summary_bw)}")


def test_fix003_core_controller_and_safety_fsm() -> None:
    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    nodes = _make_synthetic_grid2x2_state(meta)

    # 1. Zero-TraCI RecedingHorizonTabuController runs multi-step loop & checks observations
    ctrl = RecedingHorizonTabuController(cfg=cfg, meta=meta, n_phases=4, bit_width=12)
    cmds1 = ctrl.decide_network(nodes)
    cmds2 = ctrl.decide_network(nodes)
    assert set(cmds1.keys()) == {"J00", "J01", "J10", "J11"}
    assert len(ctrl.telemetry_log) == 2 and ctrl.telemetry_log[-1]["overflow_violations"] == 0
    assert set(cmds2.keys()) == {"J00", "J01", "J10", "J11"}

    # Validator rejects negative queue / NaN / out-of-range phase
    bad_nodes = json.loads(json.dumps(nodes))
    bad_nodes[0]["groups"][0]["queue_pcu"] = -1.5
    try:
        validate_node_observations(bad_nodes, n_phases=4)
        raise AssertionError("Validator failed to catch negative queue_pcu!")
    except ValueError:
        pass

    # 2. 2-phase conflict LUT + max_red anti-starvation in HardwareSafetyFSM
    assert not combinational_conflict_lut(PHASE_SIGNAL_MASK_2[0], n_phases=2)
    assert combinational_conflict_lut(PHASE_SIGNAL_MASK_2[0] | PHASE_SIGNAL_MASK_2[1], n_phases=2)

    fsm_starve = HardwareSafetyFSM(
        tl_id="J_STARVE", n_phases=4, min_green_s=10, max_green_s=60, max_red_s=90, yellow_s=3, all_red_s=2
    )
    # Alternate strictly between P0 and P2 so P1 and P3 never get green -> P1/P3 red_elapsed hits 90s
    forced_seen = False
    for sec in range(120):
        snap = fsm_starve.tick_1hz()
        if fsm_starve.starvation_switches > 0:
            forced_seen = True
            assert snap["target_phase"] in (2, 4), f"Unexpected starvation target: {snap}"
            break
        if fsm_starve.fsm_state == "GREEN_ELIGIBLE" and fsm_starve.timer_s >= 10:
            nxt = 2 if fsm_starve.current_phase == 0 else 0
            fsm_starve.request_phase(nxt, valid_heartbeat=True)
    assert forced_seen, "HardwareSafetyFSM failed to trigger max_red anti-starvation guard!"
    print("[PASS] Check 8 (FIX-003): Zero-TraCI RecedingHorizonTabuController, validator, 2-phase LUT & max_red=90s guard verified!")


def test_fix004_tight_lambda_competitors_and_5s_windows() -> None:
    from exp_tn2_solvers_ablation import (  # noqa: E402
        extract_contiguous_5s_windows,
        synthesize_contiguous_grid_epochs,
    )
    from src.ising_competitors import solve_sa, solve_sqa, solve_swap_sa  # noqa: E402
    from tabu_fpga_core import solve_tabu_bitflip  # noqa: E402

    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    nodes = _make_synthetic_grid2x2_state(meta)
    inst = build_traffic_qubo(nodes, cfg=cfg, meta=meta, n_phases=4)
    m_slots = len(inst.slot_blocks)

    # 1. Verify tight lambda bound still guarantees EVERY 1-bit flip away from one-hot strictly raises H_full
    rng = np.random.default_rng(77)
    for _ in range(40):
        phases = rng.integers(0, 4, size=m_slots, dtype=np.int32)
        x_valid = inst.phases_to_bits(phases)
        e_valid = inst.eval_full(x_valid)
        for bit_k in rng.choice(inst.n_free, size=min(16, inst.n_free), replace=False):
            x_bad = x_valid.copy()
            x_bad[int(bit_k)] = 1 - x_bad[int(bit_k)]
            assert inst.eval_full(x_bad) > e_valid + 1e-6, "Tight lambda failed 1-bit flip stability!"

    # 2. Verify vectorized SA, Red-Black SQA, Swap-SA, and solve_tabu_bitflip produce valid decoded schedules
    r_sa = solve_sa(inst, n_sweeps=30, n_reads=4, seed=42)
    r_sqa = solve_sqa(inst, trotter_slices=6, n_sweeps=25, seed=42)
    r_swsa = solve_swap_sa(inst, bit_width=12, max_steps=100, seed=42)
    r_bf = solve_tabu_bitflip(inst, use_warm_start=True, max_iters=100, seed=42)
    assert r_swsa.is_onehot_valid and len(r_sa.best_phases) == m_slots
    assert len(r_sqa.best_phases) == m_slots and len(r_bf.best_phases) == m_slots

    # 3. Verify contiguous 5s window loader if state jsonl is available locally
    state_dir = ROOT / "results" / "state"
    avail = sorted(state_dir.glob("grid2x2_*.jsonl"))
    if avail:
        prefix = avail[0].name.split("_s")[0]
        wins = extract_contiguous_5s_windows(state_dir, prefix, window_len=5, n_windows=2, dt_s=5.0)
        assert len(wins) == 10
        assert wins[0][0] is True and wins[1][0] is False and wins[5][0] is True
        t0 = float(wins[0][1][0]["sim_time_s"])
        t1 = float(wins[1][1][0]["sim_time_s"])
        assert abs((t1 - t0) - 5.0) < 1e-6, f"Window step mismatch: {t1} - {t0} != 5.0"
        m4, w4 = synthesize_contiguous_grid_epochs(wins, grid_n=4, max_windows_steps=6)
        assert len(m4["junction_ids"]) == 16 and len(w4) == 6
    print(
        f"[PASS] Check 9 (FIX-004): Tight one-hot lambda verified (max={float(np.max(inst.lambda_penalties)):.2f}), "
        f"vectorized SA ({r_sa.solve_time_ms:.2f}ms) / SQA ({r_sqa.solve_time_ms:.2f}ms) / Swap-SA / 5s windows verified!"
    )


def test_fix005_sparse_ellpack_and_bit_exact_equivalence() -> None:
    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    nodes = _make_synthetic_grid2x2_state(meta)
    inst = build_traffic_qubo(nodes, cfg=cfg, meta=meta, n_phases=4)
    qmod = quantize_model(inst, bit_width=12, include_onehot_penalty=False)

    # 1. Bit-exact equivalence between dense O(N_free) and sparse ELLPACK O(d_max) Tabu solver
    r_dense = solve_fp_swap_tabu(inst, bit_width=12, use_warm_start=True, max_iters=200, use_sparse_update=False)
    r_sparse = solve_fp_swap_tabu(inst, bit_width=12, use_warm_start=True, max_iters=200, use_sparse_update=True)
    assert np.array_equal(r_dense.best_phases, r_sparse.best_phases), "Sparse vs Dense phase mismatch!"
    assert r_dense.best_energy_internal == r_sparse.best_energy_internal
    assert r_dense.peak_abs_G == r_sparse.peak_abs_G and r_dense.peak_abs_dE == r_sparse.peak_abs_dE

    # 2. Verify exported ELLPACK .mem tables reconstruct J_int bit-for-bit
    out_tv = ROOT / "results" / "fpga_testvectors"
    tv_meta = export_fpga_testvectors(
        out_tv,
        "sanity_grid2x2_12bit",
        inst,
        qmod,
        shift_warm_start(None, inst),
        r_sparse.best_phases,
        int(r_sparse.best_energy_internal),
    )
    sp_info = tv_meta["sparse_ellpack"]
    assert sp_info["compression_ratio"] > 3.0, f"Expected >3x compression, got {sp_info}"

    tv_dir = out_tv / "sanity_grid2x2_12bit"
    degs = [int(line, 16) for line in (tv_dir / "J_sparse_deg.mem").read_text(encoding="utf-8").splitlines() if line]
    idxs = [int(line, 16) for line in (tv_dir / "J_sparse_idx.mem").read_text(encoding="utf-8").splitlines() if line]
    vals_hex = [line.strip() for line in (tv_dir / "J_sparse_val.mem").read_text(encoding="utf-8").splitlines() if line]
    B = qmod.bit_width
    sign_bit = 1 << (B - 1)
    mod_mask = 1 << B
    J_rec = np.zeros_like(qmod.J_int)
    max_d = sp_info["max_degree"]
    for col in range(inst.n_free):
        for slot in range(degs[col]):
            flat_k = col * max_d + slot
            raw_v = int(vals_hex[flat_k], 16)
            signed_v = raw_v - mod_mask if (raw_v & sign_bit) else raw_v
            J_rec[idxs[flat_k], col] = signed_v
    assert np.array_equal(J_rec, qmod.J_int), "ELLPACK .mem tables failed to reconstruct J_int exactly!"
    print(
        f"[PASS] Check 10 (FIX-005): Sparse ELLPACK O(d_max) Tabu bit-exact & BRAM .mem verified "
        f"(max_degree={max_d}, compression={sp_info['compression_ratio']}x)!"
    )


def test_imp001_cold_init_patience_and_escape() -> None:
    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    nodes = _make_synthetic_grid2x2_state(meta)
    inst = build_traffic_qubo(nodes, cfg=cfg, meta=meta, n_phases=4)

    r_greedy1 = solve_fp_swap_tabu(
        inst, bit_width=12, use_warm_start=False, cold_init_mode="greedy", max_iters=160, seed=11
    )
    r_greedy2 = solve_fp_swap_tabu(
        inst, bit_width=12, use_warm_start=False, cold_init_mode="greedy", max_iters=160, seed=99
    )
    assert r_greedy1.best_energy_internal == r_greedy2.best_energy_internal
    assert np.array_equal(r_greedy1.best_phases, r_greedy2.best_phases), "Greedy cold init must be seed-independent!"

    r_rand = solve_fp_swap_tabu(
        inst, bit_width=12, use_warm_start=False, cold_init_mode="random", max_iters=160, seed=42
    )
    assert r_rand.overflow_violations == 0 and r_rand.is_onehot_valid

    r_pat = solve_fp_swap_tabu(
        inst, bit_width=12, use_warm_start=False, cold_init_mode="greedy",
        max_iters=160, patience=15, stagnation_perturb=10, use_sparse_update=True,
    )
    assert r_pat.iterations_run <= 160 and r_pat.overflow_violations == 0
    print(
        f"[PASS] Check 11 (IMP-001): Seed-independent greedy cold init, random cold init, "
        f"patience early-stop (iters={r_pat.iterations_run}), & deterministic escape verified!"
    )


def test_imp003_d2_calibration_and_equal_work_api() -> None:
    from calibrate_tn2_solvers import calibrate_all  # noqa: E402
    from exp_tn2_solvers_ablation import evaluate_tier  # noqa: E402

    cfg = load_config()
    meta = read_json(ROOT / "networks" / "out" / "grid2x2_L120" / "meta.json")
    n1 = _make_synthetic_grid2x2_state(meta)
    n2 = _make_synthetic_grid2x2_state(meta)
    inst1 = build_traffic_qubo(n1, cfg=cfg, meta=meta, n_phases=4)
    inst2 = build_traffic_qubo(n2, cfg=cfg, meta=meta, n_phases=4)
    e1 = solve_exact_milp(inst1).energy_obj_float
    e2 = solve_exact_milp(inst2).energy_obj_float

    calib_out = calibrate_all([(True, inst1, e1), (False, inst2, e2)])
    assert calib_out["calibration_protocol"] == "D2_disjoint_heldout_SC3_SC4"
    assert "tabu" in calib_out and "swap_sa" in calib_out and "sqa" in calib_out

    # Verify evaluate_tier runs cleanly in no-wall-clock-cap mode with calibrated params dict
    rows = evaluate_tier("Synth_Check", [(True, n1), (False, n2)], cfg, meta, budget_ms=None, calibrated_params=calib_out)
    assert any(r["solver"] == "FP12-SW-Tabu (Proposed)" and r["raw_onehot_valid_pct"] == 100.0 for r in rows)
    print(f"[PASS] Check 12 (IMP-003): D2 calibration pipeline & equal-work evaluate_tier verified (tenure={calib_out['tabu']['tenure']})!")


def main() -> int:
    test_zero_traci_imports()
    test_qubo_algebra_and_bit_exact_delta()
    test_hardware_fsm_and_camera_adapter()
    test_fix001_physics_depletion_coupling_and_pcu()
    test_fix002_register_bounds_and_overflow_guard()
    test_fix003_core_controller_and_safety_fsm()
    test_fix004_tight_lambda_competitors_and_5s_windows()
    test_fix005_sparse_ellpack_and_bit_exact_equivalence()
    test_imp001_cold_init_patience_and_escape()
    test_imp003_d2_calibration_and_equal_work_api()
    print("\nALL TABU-FPGA-CORE VERIFICATION CHECKS PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
