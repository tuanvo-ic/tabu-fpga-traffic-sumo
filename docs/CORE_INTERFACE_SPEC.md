# CORE INTERFACE SPECIFICATION (`tabu_fpga_core`)

`tabu_fpga_core` is the hardware-oriented optimization and signal-safety kernel. It has **zero dependency** on SUMO/TraCI (`ast`-verified).

## 1. Public Entry Points (`tabu_fpga_core/__init__.py`)
1. **`validate_node_observations(node_states, n_phases=None) -> None`**  
   Validates the 55 m ROI `NodeObservation` list (finite non-negative `queue_pcu`, `arrivals_pcu_s`, `red_elapsed_s`, `bus_head_wait_s`, `signal`, and `link_occupancy_uv`). Raises `ValueError` on malformed inputs.
2. **`build_traffic_qubo(node_states, cfg=None, meta=None, n_phases=4, overrides=None) -> ClampedQUBOInstance`**  
   Formulates clamped multi-slot QUBO matrices `(q_obj, J_obj)` ($\lambda = 0$) and `(q_full, J_full)` ($\lambda > 0$). Supports `n_phases in {2, 4}`.
3. **`quantize_model(inst, bit_width=12, include_onehot_penalty=False) -> QuantizedIsingModel`**  
   Quantizes coefficients to signed $B$-bit two's complement and derives overflow-free register widths `(recommended_G_bits, recommended_dE_bits, recommended_E_bits)`. Call `.to_sparse_table()` / `build_sparse_adjacency()` for fixed-degree `ELLPACK` BRAM packing.
4. **`solve_fp_swap_tabu(inst, bit_width=12, use_warm_start=True, prev_full_schedule=None, max_iters=160, ..., enforce_register_widths=True, use_sparse_update=False) -> TabuSolveResult`**  
   Deterministic, multiplier-free Swap-Move Tabu solver over $\Omega_{\text{onehot}}$. Verifies zero signed two's-complement overflow across `(B_G, B_dE, B_E)` at every iteration when `enforce_register_widths=True`.
5. **`RecedingHorizonTabuController(cfg=None, meta=None, n_phases=4, bit_width=12, ...)`**  
   Drop-in closed-loop controller holding `prev_schedule` and emitting `{junction_id: target_phase_0based | None}` via `.decide_network(node_dicts)`.
6. **`HardwareSafetyFSM` & `combinational_conflict_lut(signal_mask, n_phases=4)`**  
   1 Hz safety supervisor enforcing `min_green_s`, `max_green_s`, `max_red_s=90`, `yellow_s`, `all_red_s`, watchdog fallback, and conflict-mask fault trip.

## 2. Required `NodeObservation` Dictionary Contract
```json
{
  "sim_time_s": 350.0,
  "junction_id": "J00",
  "signal": {
    "signal_mode": "GREEN",
    "current_phase": 1,
    "target_phase": 1,
    "elapsed_green_s": 12.0,
    "remaining_transition_s": 0.0
  },
  "groups": [
    {
      "approach": "N", "group": "bus_right",
      "queue_pcu": 3.5, "n_car": 1, "n_motorbike": 0, "n_bus": 1,
      "arrivals_pcu_s": 0.12, "red_elapsed_s": 25.0, "bus_head_wait_s": 18.0
    }
  ],
  "link_occupancy_uv": {"E_J01_J00": 0.42}
}
```
*(1-based `current_phase`/`target_phase` in `signal`; controller output commands `{jid: phase_idx}` use 0-based phase indices `0..n_phases-1`, or `None` to hold.)*
