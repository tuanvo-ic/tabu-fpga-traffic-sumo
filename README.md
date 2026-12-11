# Fixed-Point Swap-Move Warm-Start Tabu Search for Bus-Priority Mixed Traffic Signal Control (SUMO → FPGA)

> **Scientific Research & FPGA Hardware-Ready Golden Core:**  
> *Constraint-Preserving Fixed-Point Swap-Move Warm-Start Tabu Search (**FP-SW-Tabu**) for Bus-Priority Mixed Urban Traffic Signal Control: Benchmarking Against Quantum-Inspired Ising Solvers on SUMO Toward FPGA Deployment.*

---

## 1. Project Highlights

1. **100% Standalone Algorithm Core `tabu_fpga_core/` (`0` TraCI/SUMO dependencies):**
   - **Swap-Move ($\lambda \equiv 0$):** Searches strictly over valid per-slot phase swaps $\implies$ **100% One-Hot feasibility by construction**, completely eliminating the quadratic penalty wall $\lambda$ that distorts the energy landscape and saving **$2.6\text{–}4.2\text{ bits}$ of fixed-point precision** on FPGA hardware.
   - **Zero-DSP Multiplier-Free & Sparse-Ready Update:** Incremental energy evaluation reduces to a single integer subtraction $\Delta E_{s:a\to b} = G_b - G_a$, paired with fixed-degree sparse adjacency updates (`ELLPACK`, $O(d_{\max})$), cycle-by-cycle two's-complement register overflow guards $(B_G, B_{\Delta E} = B_G + 1, B_E)$, and deterministic tie-breaking without a PRNG $\implies$ ready for direct translation to Vitis HLS / Verilog (`0` DSP slices; RTL synthesis belongs to the subsequent hardware stage).
   - **Receding-Horizon Shift Warm-Start & Pure-Python Controller:** `RecedingHorizonTabuController` and `validate_node_observations` reside completely inside `tabu_fpga_core/`.
   - **Hardware Safety Supervisor FSM & Conflict LUT:** `1 Hz` hardware interlock (`min_green=10s`, `max_green=60s`, anti-starvation `max_red=90s`, `yellow=3s`, `all_red=2s`, and conflict LUTs supporting both 2-phase and 4-phase signals).
2. **Vietnamese Mixed-Traffic Modeling on SUMO 1.28:**
   - 3 lanes per approach (Lane 0 soft-priority bus through + all right turns; Lane 1 straight; Lane 2 left turn), 4 standard NEMA-style phases.
   - 3 vehicle classes (`motorbike 70%`, `car 25%`, `bus 5%`), `sublane` lateral model enabled (`0.8 m`), PCU conversion following TCVN 4054:2005, and passenger-weighted scoring for soft bus priority.
   - Strict separation between the `55 m` sensor/camera-compatible ROI (`NodeObservation`) and global simulation evaluation metrics.

---

## 2. Summary of Core Experimental Results (Reproduced Post-Audit `FIX-001..006` + `IMP-001..003`)

### TN1 – Closed-Loop Control on `Grid 2×2` (`125` runs: `SC1–SC5 × 5 seeds × 5 controllers`)
Blocked paired comparisons across `Scenario × Seed` (`25` pairs, two-sided Wilcoxon + Holm–Bonferroni) on `Grid 2×2` (including the `120 m` short-link spillback scenario `SC5`):
- **`FP12-SW-Tabu` vs `Fixed-Time`:** reduces mean vehicle waiting by **`-27.63%`** (`33.13 s` vs `45.78 s`), person waiting by **`-37.50%`** (`28.62 s` vs `45.80 s`), and bus waiting by **`-53.05%`** (`21.46 s` vs `45.70 s`) ($p_{\text{Holm}} = 2.38 \times 10^{-7}$, `25/25` wins).
- **`FP12-SW-Tabu` vs `Actuated` (SUMO):** reduces mean vehicle waiting by **`-13.18%`**, person waiting by **`-23.11%`**, and bus waiting by **`-39.91%`** ($p_{\text{Holm}} = 2.38 \times 10^{-7}$, `25/25` wins).
- **`FP12-SW-Tabu` vs `Queue-MPC` & `Max-Pressure`:** Mean vehicle waiting ties `Queue-MPC` (`33.13 s` vs `33.11 s`, $p_{\text{Holm}} = 0.81$, winning `4/5` seeds on `SC2` and `SC5`) and sits `+1.33%` above `Max-Pressure` (`32.69 s`, winning `4/5` seeds on `SC3`), while bus waiting still leaves headroom for further tuning (`21.46 s` vs `17.04–18.30 s`).
- **Strict Safety Guarantee:** `0` phase conflicts and **`0` teleports** across all `125` runs (`SC1–SC5`).

![TN1 Grid 2x2 Traffic & Bus Priority](results/figures/fig1_tn1_grid2x2_traffic_bus.png)

### TN2 – Tabu Variant Ablation & Ising Solver Benchmark (`25 ms` budget, contiguous `5 s` windows)
- On **`Grid 2×2` ($N_{\text{free}} \approx 116$):** `Swap-Move` ($\lambda = 0$) cuts optimality gap from `40.18%–60.91%` (1-bit flip) down to **`0.95%`** (`Tabu-Swap-Greedy`) and **`2.07%`** (`FP12-SW-Tabu` Warm-Start, `100%` valid in `5.87 ms`), outperforming `FP12-Swap-SA` (`39.12%`), `SA-Warm` (`39.70%`), `SQA-PIMC` (`115.37%`, `0%` raw valid), `dSB` (`71.86%`), and `bSB` (`31.95%`, `0%` raw valid).
- On **`Grid 4×4` ($N_{\text{free}} = 462$):** `Exact-HiGHS` takes `1.51 s` (breaking the real-time envelope), all unconstrained Ising solvers collapse to `0%` raw one-hot validity, whereas **`Tabu-Swap-Greedy`** achieves **`0.38%` gap** (`6.94 ms`) and **`FP12-SW-Tabu`** achieves **`1.96%` gap** (`7.05 ms`, **`100%` valid, `214×` faster than HiGHS**). *(Ablation isolates the dominant gain to `Swap-Move` + `Greedy` initialization, while `Shift Warm-Start` promotes step-to-step schedule stability).*

![TN2 Ablation and Scaling](results/figures/fig2_tn2_ablation_and_scaling.png)

### TN3 – Fixed-Point Bit-Width Quantization Study for FPGA (`6-bit → Float64`)
At **`8-bit` fixed-point** (`B_G = 10`, `B_dE = 11`, `B_E = 13 bit`, `0` DSP slices, **`14.5×`** ELLPACK sparse BRAM compression), **`FP-SW-Tabu` ($\lambda = 0$)** preserves `73.0%` of small coefficients (`94.8%` at `12-bit`) and achieves `OptGap = 3.40%` (`2.07%` at `12-bit`, `100%` valid), outperforming `FP-Swap-SA` (`36.64%`), `SA-Warm` (`39.70%`), `dSB` (`68.52%`), and `SQA-PIMC` (`105.21%`).

![TN3 FPGA Bit-Width Study](results/figures/fig3_tn3_fpga_bitwidth.png)

![Pareto Frontier Speed vs Optimality](results/figures/fig4_pareto_speed_optimality.png)

---

## 3. Repository Structure

```text
tabu-fpga-traffic-sumo/
├── config/params.yaml              # All SUMO parameters, PCU [SOURCE]/[ASSUMPTION], and QUBO-Tabu settings
├── tabu_fpga_core/                 # Standalone core (0 TraCI): qubo_builder, quantizer, tabu_fixed_point, hardware_fsm_model, controller, camera_abc_adapter
├── src/                            # SUMO interface: signal_fsm, state_extractor (55 m ROI), controllers, ising_competitors, metrics
├── networks/                       # 3-lane bus-priority SUMO network generator & conflict-verified net files
├── traffic/                        # vehicle_types.xml & seed-reproducible mixed-traffic demand generator
├── tests/                          # Unit tests for Tabu-FPGA core, Lane 0 bus policy, signal colors & state mapping
├── legacy_prototype_abc/           # Early QUBO-Tabu prototype reading camera lane_counts.json
├── docs/                           # Project design spec, proposal v4, experiment report & audit docs
├── results/
│   ├── experiments/                # Official TN1, TN2, TN3 CSVs & D2 calibrated equal-work outputs
│   ├── figures/                    # 5 publication-ready 300 DPI figures
│   └── fpga_testvectors/           # Two's-complement .mem testvectors for Vivado HLS / Verilog ($readmemh)
├── run_sim.py                      # Run a single SUMO scenario (supports --gui, --controller, --bit-width)
├── exp_tn1_traffic.py              # Multi-process TN1 benchmark (Fixed/Actuated/Max-Pressure/Queue-MPC/Tabu)
├── exp_tn2_solvers_ablation.py     # TN2 benchmark (4-variant Tabu ablation + SA/SQA/dSB/bSB/Exact-HiGHS)
├── exp_tn3_bitwidth_fpga.py        # TN3 benchmark (6..16-bit sweep + FPGA .mem testvector export)
├── calibrate_tn2_solvers.py        # Held-out D2 hyperparameter calibration for Ising/Tabu solvers
└── analyze_and_plot.py             # Bootstrap 95% CI, Wilcoxon + Holm-Bonferroni & report/figure generator
```

---

## 4. Setup & Reproducibility

### Prerequisites
- Python `3.10+`
- Eclipse SUMO `1.28+` (with `SUMO_HOME` configured)

```powershell
# 1. Install Python dependencies
py -m pip install -r requirements.txt

# 2. Run core unit tests, Lane 0 bus policy check, and signal/state verification
py tests\verify_tabu_fpga_core.py
py tests\verify_lane_policy.py
py tests\verify_signal_colors.py
py tests\verify_state_mapping.py

# 3. Visualize FP12-SW-Tabu controlling Grid 2x2 in SUMO-GUI
py run_sim.py --topology grid2x2 --scenario SC3 --seed 42 --controller tabu_qubo --gui

# 4. Reproduce all three experiments, figures, and report
py exp_tn1_traffic.py --topology grid2x2 --scenarios SC1 SC2 SC3 SC4 SC5 --seeds 42 43 44 45 46 --workers 5
py exp_tn2_solvers_ablation.py --max-epochs 20
py exp_tn3_bitwidth_fpga.py
py analyze_and_plot.py
```

---

## 5. Companion Documentation
- [Project Design Specification (Tabu–FPGA–SUMO)](docs/PROJECT_DESIGN_SPEC.md)
- [Comprehensive Experimental Results & Statistical Report](docs/EXPERIMENT_REPORT.md)
- [Research Proposal & Evaluation Model v4.0](docs/RESEARCH_PROPOSAL_v4.md)
- [SUMO Baseline Modeling & Validation Guide](docs/SUMO_BASELINE_README.md)
- [Engineering Audit, Bug Register & Verification Docs](docs/AUDIT_REPORT.md)
