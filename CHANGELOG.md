# CHANGELOG

## Unreleased — Independent Technical Audit & Roadmap A Remediation (`FIX-001` .. `FIX-006`)

### `FIX-001` — QUBO Mathematical Formulation & Camera PCU Conservation
- Replaced cumulative-from-`k=1` `H_depletion` in `tabu_fpga_core/qubo_builder.py` with shift-invariant pairwise depletion, cumulative discounted delay weights `slot_weight`, and non-negative quadratic `min_green` consistency penalties.
- Fixed `H_coupling` green-wave and spillback terms to respect exact slot-1 transition lost-time (`eff_k1`) and added full `n_phases == 2` support.
- Fixed `camera_counts_to_node_observation` in `tabu_fpga_core/camera_abc_adapter.py` so buses (`2.5 PCU/bus`) are assigned strictly to Lane 0 (`bus_right`) without double counting.

### `FIX-002` — Fixed-Point Signed Register Bounds & Overflow Guards
- Updated `tabu_fpga_core/quantizer.py` with tight one-hot slot-aware bounds deriving `recommended_G_bits`, `recommended_dE_bits = recommended_G_bits + 1`, and `recommended_E_bits` covering aspiration candidate sums `E_curr + dE`.
- Added per-iteration two's-complement register overflow checks (`enforce_register_widths=True`) and peak telemetry (`peak_abs_G`, `peak_abs_dE`, `peak_abs_E`) in `solve_fp_swap_tabu()`.

### `FIX-003` — Core Controller Decoupling & Unified Safety FSM
- Created TraCI-free `tabu_fpga_core/controller.py` (`RecedingHorizonTabuController`, `validate_node_observations`) and delegated `TabuQUBOController` (`solver_backend="tabu"`) to it.
- Added `PHASE_SIGNAL_MASK_2`, 2/4-phase LUT checking, and `max_red_s=90` anti-starvation parity across `HardwareSafetyFSM` and `src/signal_fsm.py`.

### `FIX-004` — Experimental Protocol & Solver Fairness
- Updated `exp_tn2_solvers_ablation.py` and `exp_tn3_bitwidth_fpga.py` to use contiguous `5 s` trajectory windows (`extract_contiguous_5s_windows`), temporally coherent Tier 3 tiling, and independent per-solver `prev_sched` state; added `FP12-Swap-SA` to `TN2`.
- Tightened `lambda_penalties` in `qubo_builder.py` to the exact one-hot slot swing bound, standardized all-zero bitflip repair via `phase_benefits` in `solve_tabu_bitflip()`, and vectorized `solve_sa` & `solve_sqa` (Red-Black Trotter slices).

### `FIX-005` — Sparse ELLPACK FPGA Tables & Hardware Doc Alignment
- Added `SparseAdjacencyTable`, `build_sparse_adjacency()`, sparse `.mem` exports (`J_sparse_deg.mem`, `J_sparse_idx.mem`, `J_sparse_val.mem`), and bit-exact `use_sparse_update` mode in `solve_fp_swap_tabu()`.
- Updated `docs/PROJECT_DESIGN_SPEC.md` and `README.md` to reflect feasible sparse ELLPACK BRAM architecture (`~60-80 us` design estimate at 100 MHz, 0 DSP, RTL synthesis pending Stage 5).

### `FIX-006` — Statistical Reporting, Relative Paths & Reproducibility
- Updated `analyze_and_plot.py` to output per-scenario comparisons, blocked `Scenario × Seed` caveats when `n < 6`, `FP12-Swap-SA` curves, and relative paths synced directly to `docs/EXPERIMENT_REPORT.md`.
- Added `--auto-sim` fallback in `exp_tn2`/`exp_tn3`, flexible state lookup in `tests/verify_state_mapping.py`, and created the Section 15 engineering documentation suite.

### `IMP-001`, `IMP-002` & `IMP-003` — Algorithm Hygiene, Full Benchmark Refresh & D2 Calibration
- Separated `cold_init_mode="greedy"|"random"` plus optional `patience` and deterministic `stagnation_perturb` escape in `solve_fp_swap_tabu()`.
- Re-ran `TN1` across `grid2x2` `SC1–SC5 × 5 seeds × 5 controllers` (`125` runs, `0` failures, `0` teleports), `TN2` across `Tier 1–3` (5 s contiguous windows with `Tabu-Swap-Greedy` and `FP12-Swap-SA`), `TN3` (`6..16` bit + sparse `8-bit` golden `.mem` at `14.5×` BRAM compression), and `analyze_and_plot.py`.
- Added held-out `D2` hyperparameter calibration (`calibrate_tn2_solvers.py` on disjoint `SC3`/`SC4` snapshots) and `--no-time-cap` equal-work mode in `exp_tn2_solvers_ablation.py`, exporting `tn2_calibrated_params.json` and `tn2_calibrated_equal_work.csv`.

### `LANG-EN` — English Documentation & Repository Standardization
- Renamed Vietnamese markdown documents via `git mv`: `docs/BAO_CAO_KET_QUA_THUC_NGHIEM.md` -> `docs/EXPERIMENT_REPORT.md`, `docs/HO_SO_DU_AN_TABU_FPGA_SUMO.md` -> `docs/PROJECT_DESIGN_SPEC.md`, and `docs/DE_XUAT_NCKH_QUBO_SUMO_v4.md` -> `docs/RESEARCH_PROPOSAL_v4.md`.
- Translated `README.md`, `analyze_and_plot.py` (`generate_markdown_report()` targeting `docs/EXPERIMENT_REPORT.md`), `config/params.yaml` comments (`[SOURCE]`, `[ASSUMPTION]`, `[STRUCTURE]` with zero YAML value drift), `docs/SUMO_BASELINE_README.md`, `docs/PROJECT_DESIGN_SPEC.md`, `docs/RESEARCH_PROPOSAL_v4.md`, and `legacy_prototype_abc/*.py` comments/messages into technical English, and stripped the UTF-8 BOM from `networks/generate_network.py`.
