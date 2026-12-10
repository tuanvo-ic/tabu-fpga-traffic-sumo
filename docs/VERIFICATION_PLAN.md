# VERIFICATION PLAN & CURRENT TEST MATRIX

## 1. Automated Unit & Integrity Suite (after `FIX-001`..`FIX-006`, `IMP-001`..`IMP-003`)
| Script / Check | Scope Verified | Last Run Status |
| :--- | :--- | :---: |
| `py tests/verify_tabu_fpga_core.py` | Zero `traci` AST check (`tabu_fpga_core/`), clamping, `H_obj==H_full`, 300-step bit-exact integer `dE`, late-bus depletion & zero `k=1` transition coupling (`FIX-001`), `(B_G, B_dE, B_E)` overflow checks across `6..16` bit (`FIX-002`), `RecedingHorizonTabuController` + validator + `2-phase` LUT + `max_red=90s` (`FIX-003`), tight `lambda_s` + vectorized `SA`/`SQA`/`Swap-SA` + 5 s windows (`FIX-004`), Sparse ELLPACK `O(d_max)` bit-exact equivalence & `.mem` round-trip (`FIX-005`), greedy/random cold init + patience + deterministic escape (`IMP-001`), `D2` calibration + equal-work API (`IMP-003`). | **PASS (12/12)** |
| `py tests/verify_lane_policy.py` | Static XML verification of Lane 0 bus-only straight + mixed right turn across `single`, `grid2x2`, `grid2x2_L120`. | **PASS** |
| `py tests/verify_signal_colors.py` | Green $\to$ yellow $\to$ all-red transitions in all generated signal programs. | **PASS** |
| `py tests/verify_state_mapping.py` | Cross-checks `NodeObservation` JSONL fields against `tls_meta.json` link/phase indices (auto-selects an available `results/state/*.jsonl`, or `--auto-generate`). | **PASS** |
| `py analyze_and_plot.py` | Regenerates 5 publication PNGs and `docs/EXPERIMENT_REPORT.md` with relative paths. | **PASS** |

## 2. Closed-Loop SUMO & Offline Benchmark Status
1. **TN1:** `125` runs (`grid2x2` `SC1–SC5 × 5 seeds × 5 controllers`), `0` failures, `0` teleports.
2. **TN2:** `25 ms` budget table + `D2`-calibrated `no-time-cap` equal-work table (`tn2_calibrated_equal_work.csv`).
3. **TN3:** `6..16` bit + `Float64`, sparse ELLPACK `8-bit` golden vectors (`14.5×` compression).

## 3. Pending (Roadmap B / `IMP-004`)
- Verilog/HLS RTL co-simulation against `results/fpga_testvectors/` (`J_sparse_*.mem`, `q_int.mem`, `init_phases.mem`, `expected_phases.mem`) with bit-exact `expected_best_energy_hex` check. No RTL or synthesis results exist yet.
