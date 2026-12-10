# AUDIT REPORT — `tabu-fpga-traffic-sumo`

## 1. Executive Summary
- **Scope:** Independent technical audit & Roadmap A remediation of the reusable optimization core (`tabu_fpga_core/`) and its SUMO/Ising evaluation suite (`src/`, `exp_tn*.py`, `analyze_and_plot.py`).
- **Status after Roadmap A (`FIX-001` through `FIX-006`):**
  - Core QUBO physics, bit-exact fixed-point bounds ($B_G, B_{\Delta E} = B_G+1, B_E$), Zero-TraCI core controller isolation, 2/4-phase safety FSM parity, sparse ELLPACK BRAM tables, and 5 s contiguous benchmark protocols are implemented and verified by automated unit tests (`10/10` checks passing in `tests/verify_tabu_fpga_core.py`).
  - Full-batch closed-loop `TN1`, `TN2`, and `TN3` CSV tables in `results/experiments/` reflect the **pre-fix** run and must be regenerated before citing updated numbers in publication.
  - No Verilog/HLS RTL source files or Vivado synthesis reports exist yet in this repository (FPGA readiness is currently at the verified fixed-point Golden Model & `.mem` testvector stage).

## 2. Core Architecture Assessment
- **`tabu_fpga_core/` (100% TraCI-free):**
  - `qubo_builder.py` — multi-node clamped QUBO with shift-invariant pairwise depletion, horizon-normalized delay weights, quadratic `min_green` consistency, lost-time-consistent coupling (`n_phases` in `{2, 4}`), and tight one-hot penalty bounds.
  - `quantizer.py` — symmetric signed $B$-bit quantization, slot-aware overflow bounds (`B_G`, `B_dE`, `B_E`), fixed-degree sparse `ELLPACK` packing, and `.mem` testvector export.
  - `tabu_fixed_point.py` — multiplier-free `FP-SW-Tabu` ($\lambda = 0$) supporting dense and sparse ELLPACK updates, deterministic index tie-breaking, and runtime signed register overflow checking (`enforce_register_widths=True`).
  - `hardware_fsm_model.py` — 1 Hz cycle-accurate `HardwareSafetyFSM` with 2/4-phase `combinational_conflict_lut`, `min_green`, `max_green`, `max_red=90s` anti-starvation, and heartbeat watchdog.
  - `controller.py` — `validate_node_observations` and `RecedingHorizonTabuController` decoupled completely from `traci`.
- **`src/` (SUMO/TraCI adapter & solver competitors):** Thin simulation glue (`SignalFSM`, `StateExtractor`, `Metrics`, `TabuQUBOController`, and vectorized `SA`/`SQA`/`SB`/`Exact-HiGHS`).

## 3. Out-of-Scope Boundaries
Per project scope, real-time camera/YOLO vehicle detection, density map synthesis, GUI management software, and physical cabinet power switching remain external consumers of `tabu_fpga_core/`.
