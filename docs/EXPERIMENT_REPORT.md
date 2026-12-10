# COMPREHENSIVE EXPERIMENTAL RESULTS REPORT

## Fixed-Point Swap-Move Warm-Start Tabu Search for Bus-Priority Mixed-Traffic Signal Control (SUMO $\to$ FPGA)

### 1. Experiment TN1 – SUMO Closed-Loop Control: Grid 2×2 (Tier 2 – Primary Network)

| Scenario | Controller | Seeds | Mean Veh Wait ± 95% CI (s) | Person Wait (s) | Bus Wait (s) | Bus > 60s | Queue (PCU) | Throughput (veh/h) | Teleports |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| SC1 | fixed | 5 | 45.43 [45.05, 45.82] | 46.16 | 47.12 | 53.2 | 30.01 | 3604.4 | 0 |
| SC1 | actuated | 5 | 34.64 [34.31, 35.09] | 33.65 | 32.09 | 21.0 | 21.80 | 3599.6 | 0 |
| SC1 | max_pressure | 5 | 29.92 [29.44, 30.43] | 24.05 | 14.82 | 0.4 | 18.50 | 3591.5 | 0 |
| SC1 | queue_mpc | 5 | 30.43 [30.13, 30.84] | 24.22 | 14.50 | 0.6 | 18.54 | 3595.4 | 0 |
| SC1 | **FP12-SW-Tabu** | 5 | 30.60 [30.11, 31.04] | 26.07 | 19.05 | 2.4 | 19.14 | 3590.0 | 0 |
| SC2 | fixed | 5 | 47.56 [47.22, 47.91] | 48.35 | 49.48 | 103.2 | 55.74 | 6395.3 | 0 |
| SC2 | actuated | 5 | 39.35 [38.98, 39.80] | 38.50 | 37.16 | 59.2 | 44.52 | 6363.3 | 0 |
| SC2 | max_pressure | 5 | 32.81 [32.31, 33.40] | 27.48 | 18.95 | 5.2 | 37.07 | 6360.9 | 0 |
| SC2 | queue_mpc | 5 | 33.95 [33.50, 34.23] | 27.93 | 18.30 | 4.4 | 37.79 | 6361.1 | 0 |
| SC2 | **FP12-SW-Tabu** | 5 | 33.68 [33.40, 33.97] | 29.39 | 22.58 | 12.2 | 38.18 | 6368.9 | 0 |
| SC3 | fixed | 5 | 50.14 [49.80, 50.57] | 49.82 | 49.20 | 103.0 | 58.29 | 6445.5 | 0 |
| SC3 | actuated | 5 | 38.80 [38.42, 39.18] | 37.57 | 35.55 | 53.8 | 44.35 | 6436.6 | 0 |
| SC3 | max_pressure | 5 | 33.67 [33.41, 34.01] | 28.44 | 19.93 | 8.8 | 38.58 | 6433.3 | 0 |
| SC3 | queue_mpc | 5 | 33.20 [32.77, 33.63] | 27.38 | 17.95 | 6.4 | 37.36 | 6440.1 | 0 |
| SC3 | **FP12-SW-Tabu** | 5 | 33.36 [33.01, 33.83] | 29.06 | 22.09 | 12.2 | 38.33 | 6438.1 | 0 |
| SC4 | fixed | 5 | 47.02 [46.61, 47.38] | 45.55 | 43.22 | 46.0 | 31.92 | 3795.9 | 0 |
| SC4 | actuated | 5 | 35.75 [35.33, 36.17] | 35.03 | 33.83 | 26.4 | 24.16 | 3785.9 | 0 |
| SC4 | max_pressure | 5 | 32.90 [32.51, 33.28] | 26.56 | 16.45 | 2.2 | 21.75 | 3774.1 | 0 |
| SC4 | queue_mpc | 5 | 32.62 [32.29, 32.92] | 25.41 | 14.08 | 1.2 | 20.96 | 3773.9 | 0 |
| SC4 | **FP12-SW-Tabu** | 5 | 33.06 [32.83, 33.34] | 28.15 | 20.40 | 4.0 | 21.92 | 3778.9 | 0 |
| SC5 | fixed | 5 | 38.74 [38.23, 39.43] | 39.10 | 39.49 | 60.2 | 52.30 | 7236.4 | 0 |
| SC5 | actuated | 5 | 42.24 [41.70, 43.09] | 41.37 | 39.90 | 73.0 | 54.43 | 7208.9 | 0 |
| SC5 | max_pressure | 5 | 34.16 [33.74, 34.54] | 29.28 | 21.33 | 11.0 | 44.30 | 7216.8 | 0 |
| SC5 | queue_mpc | 5 | 35.34 [34.91, 35.77] | 29.64 | 20.38 | 10.0 | 45.12 | 7206.8 | 0 |
| SC5 | **FP12-SW-Tabu** | 5 | 34.94 [34.41, 35.47] | 30.44 | 23.16 | 13.0 | 45.06 | 7214.2 | 0 |

#### Per-Scenario Comparison & Blocked Paired Tests (`Scenario × Seed` Blocked Wilcoxon + Holm–Bonferroni, Grid 2×2 (Tier 2 – Primary Network))

> **Methodological Note (Sample Size):** Current data contains at least `5` random seeds per scenario (`SC`). Bootstrap 95% CIs on $n < 6$ are descriptive only, and a per-scenario two-sided Wilcoxon test cannot reach $p < 0.05$ when $n < 6$ (at $n=3$, $p_{\min} = 2/2^3 = 0.25$). The table below separates per-scenario outcomes alongside the blocked paired test across all `(Scenario × Seed)` pairs.

| Scenario | Baseline vs `FP12-SW-Tabu` | Seeds | Veh Wait Δ% (Wins/Total) | Person Wait Δ% | Bus Wait Δ% | Per-SC Test |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| SC1 | `fixed` | 5 | -32.66% (5/5) | -43.52% | -59.56% | Descriptive ($n=5 < 6$) |
| SC1 | `actuated` | 5 | -11.68% (5/5) | -22.53% | -40.63% | Descriptive ($n=5 < 6$) |
| SC1 | `max_pressure` | 5 | +2.24% (1/5) | +8.38% | +28.56% | Descriptive ($n=5 < 6$) |
| SC1 | `queue_mpc` | 5 | +0.53% (2/5) | +7.65% | +31.38% | Descriptive ($n=5 < 6$) |
| SC2 | `fixed` | 5 | -29.18% (5/5) | -39.21% | -54.36% | Descriptive ($n=5 < 6$) |
| SC2 | `actuated` | 5 | -14.40% (5/5) | -23.65% | -39.24% | Descriptive ($n=5 < 6$) |
| SC2 | `max_pressure` | 5 | +2.66% (1/5) | +6.95% | +19.13% | Descriptive ($n=5 < 6$) |
| SC2 | `queue_mpc` | 5 | -0.80% (4/5) | +5.22% | +23.40% | Descriptive ($n=5 < 6$) |
| SC3 | `fixed` | 5 | -33.47% (5/5) | -41.67% | -55.11% | Descriptive ($n=5 < 6$) |
| SC3 | `actuated` | 5 | -14.03% (5/5) | -22.65% | -37.87% | Descriptive ($n=5 < 6$) |
| SC3 | `max_pressure` | 5 | -0.92% (4/5) | +2.17% | +10.81% | Descriptive ($n=5 < 6$) |
| SC3 | `queue_mpc` | 5 | +0.48% (2/5) | +6.13% | +23.06% | Descriptive ($n=5 < 6$) |
| SC4 | `fixed` | 5 | -29.68% (5/5) | -38.21% | -52.80% | Descriptive ($n=5 < 6$) |
| SC4 | `actuated` | 5 | -7.52% (5/5) | -19.65% | -39.71% | Descriptive ($n=5 < 6$) |
| SC4 | `max_pressure` | 5 | +0.49% (2/5) | +5.97% | +24.00% | Descriptive ($n=5 < 6$) |
| SC4 | `queue_mpc` | 5 | +1.35% (0/5) | +10.77% | +44.93% | Descriptive ($n=5 < 6$) |
| SC5 | `fixed` | 5 | -9.80% (5/5) | -22.13% | -41.34% | Descriptive ($n=5 < 6$) |
| SC5 | `actuated` | 5 | -17.27% (5/5) | -26.40% | -41.94% | Descriptive ($n=5 < 6$) |
| SC5 | `max_pressure` | 5 | +2.30% (1/5) | +3.96% | +8.62% | Descriptive ($n=5 < 6$) |
| SC5 | `queue_mpc` | 5 | -1.13% (4/5) | +2.72% | +13.68% | Descriptive ($n=5 < 6$) |

| Metric (Blocked Scenario × Seed) | Baseline vs `FP12-SW-Tabu` | Pairs | `FP12-SW-Tabu` | Baseline | Delta (%) | $p_{\text{raw}}$ | $p_{\text{Holm}}$ | Sig. ($\alpha=0.05$) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Mean Veh Wait (s) | `fixed` | 25 | 33.13 | 45.78 | -27.63% | 5.96e-08 | 2.384e-07 | **YES** |
| Mean Veh Wait (s) | `actuated` | 25 | 33.13 | 38.16 | -13.18% | 5.96e-08 | 2.384e-07 | **YES** |
| Mean Veh Wait (s) | `max_pressure` | 25 | 33.13 | 32.69 | +1.33% | 0.01731 | 0.03462 | **YES** |
| Mean Veh Wait (s) | `queue_mpc` | 25 | 33.13 | 33.11 | +0.06% | 0.8119 | 0.8119 | **No** |
| Person Wait (s) | `fixed` | 25 | 28.62 | 45.80 | -37.50% | 5.96e-08 | 2.384e-07 | **YES** |
| Person Wait (s) | `actuated` | 25 | 28.62 | 37.22 | -23.11% | 5.96e-08 | 2.384e-07 | **YES** |
| Person Wait (s) | `max_pressure` | 25 | 28.62 | 27.16 | +5.37% | 8.345e-07 | 8.345e-07 | **YES** |
| Person Wait (s) | `queue_mpc` | 25 | 28.62 | 26.92 | +6.34% | 5.96e-08 | 2.384e-07 | **YES** |
| Bus Wait (s) | `fixed` | 25 | 21.46 | 45.70 | -53.05% | 5.96e-08 | 2.384e-07 | **YES** |
| Bus Wait (s) | `actuated` | 25 | 21.46 | 35.71 | -39.91% | 5.96e-08 | 2.384e-07 | **YES** |
| Bus Wait (s) | `max_pressure` | 25 | 21.46 | 18.30 | +17.27% | 1.788e-07 | 2.384e-07 | **YES** |
| Bus Wait (s) | `queue_mpc` | 25 | 21.46 | 17.04 | +25.92% | 5.96e-08 | 2.384e-07 | **YES** |

### 1. Experiment TN1 – SUMO Closed-Loop Control: Single (Tier 1 – Isolated Intersection)

| Scenario | Controller | Seeds | Mean Veh Wait ± 95% CI (s) | Person Wait (s) | Bus Wait (s) | Bus > 60s | Queue (PCU) | Throughput (veh/h) | Teleports |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| SC3 | fixed | 1 | 22.56 [22.56, 22.56] | 22.96 | 23.56 | 1.0 | 13.73 | 3336.0 | 0 |
| SC3 | actuated | 1 | 19.56 [19.56, 19.56] | 18.72 | 17.31 | 4.0 | 11.18 | 3320.7 | 0 |
| SC3 | max_pressure | 1 | 14.88 [14.88, 14.88] | 11.84 | 6.75 | 0.0 | 8.49 | 3321.8 | 0 |
| SC3 | queue_mpc | 1 | 16.09 [16.09, 16.09] | 12.33 | 6.10 | 0.0 | 8.99 | 3320.7 | 0 |
| SC3 | **FP12-SW-Tabu** | 1 | 15.87 [15.87, 15.87] | 13.01 | 8.27 | 0.0 | 8.98 | 3340.4 | 0 |

#### Per-Scenario Comparison & Blocked Paired Tests (`Scenario × Seed` Blocked Wilcoxon + Holm–Bonferroni, Single (Tier 1 – Isolated Intersection))

> **Methodological Note (Sample Size):** Current data contains at least `1` random seeds per scenario (`SC`). Bootstrap 95% CIs on $n < 6$ are descriptive only, and a per-scenario two-sided Wilcoxon test cannot reach $p < 0.05$ when $n < 6$ (at $n=3$, $p_{\min} = 2/2^3 = 0.25$). The table below separates per-scenario outcomes alongside the blocked paired test across all `(Scenario × Seed)` pairs.

| Scenario | Baseline vs `FP12-SW-Tabu` | Seeds | Veh Wait Δ% (Wins/Total) | Person Wait Δ% | Bus Wait Δ% | Per-SC Test |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| SC3 | `fixed` | 1 | -29.67% (1/1) | -43.35% | -64.91% | Descriptive ($n=1 < 6$) |
| SC3 | `actuated` | 1 | -18.88% (1/1) | -30.50% | -52.24% | Descriptive ($n=1 < 6$) |
| SC3 | `max_pressure` | 1 | +6.64% (0/1) | +9.91% | +22.56% | Descriptive ($n=1 < 6$) |
| SC3 | `queue_mpc` | 1 | -1.36% (1/1) | +5.50% | +35.61% | Descriptive ($n=1 < 6$) |

| Metric (Blocked Scenario × Seed) | Baseline vs `FP12-SW-Tabu` | Pairs | `FP12-SW-Tabu` | Baseline | Delta (%) | $p_{\text{raw}}$ | $p_{\text{Holm}}$ | Sig. ($\alpha=0.05$) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |

### 2. Experiment TN2 – 4-Variant Tabu Ablation & Ising/Quantum Solver Benchmark

| Scale Tier | Solver | Mean $N_{\text{free}}$ | Optimality Gap (%) | Raw One-Hot Valid (%) | Mean Solve Time (ms) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| Tier1_Single_4ph | Exact-HiGHS | 27.7 | 0.0% | 100.0% | 46.267 |
| Tier1_Single_4ph | Tabu-Vanilla (1bit,Cold) | 27.7 | 49.1351% | 100.0% | 2.817 |
| Tier1_Single_4ph | Tabu-BitFlip-Warm (1bit) | 27.7 | 37.247% | 100.0% | 2.799 |
| Tier1_Single_4ph | Tabu-Swap-Cold (FP12) | 27.7 | 3.5845% | 100.0% | 5.558 |
| Tier1_Single_4ph | Tabu-Swap-Greedy (FP12) | 27.7 | 0.6791% | 100.0% | 5.567 |
| Tier1_Single_4ph | **FP12-SW-Tabu (Proposed)** | 27.7 | 4.8447% | 100.0% | 5.605 |
| Tier1_Single_4ph | FP12-Swap-SA (lambda=0) | 27.7 | 7.2185% | 100.0% | 1.026 |
| Tier1_Single_4ph | SA-Cold | 27.7 | 57.7926% | 91.67% | 26.235 |
| Tier1_Single_4ph | SA-Warm | 27.7 | 22.1284% | 100.0% | 26.162 |
| Tier1_Single_4ph | SQA-PIMC (Quantum-Insp) | 27.7 | 80.6582% | 37.5% | 26.565 |
| Tier1_Single_4ph | dSB (Goto Ising) | 27.7 | 19.7384% | 87.5% | 2.1 |
| Tier1_Single_4ph | bSB (Goto Ising) | 27.7 | 27.0152% | 20.83% | 1.703 |
| Tier2_Grid2x2_Coupled | Exact-HiGHS | 115.7 | 0.0% | 100.0% | 529.972 |
| Tier2_Grid2x2_Coupled | Tabu-Vanilla (1bit,Cold) | 115.7 | 60.9076% | 100.0% | 2.897 |
| Tier2_Grid2x2_Coupled | Tabu-BitFlip-Warm (1bit) | 115.7 | 40.182% | 100.0% | 2.978 |
| Tier2_Grid2x2_Coupled | Tabu-Swap-Cold (FP12) | 115.7 | 6.8226% | 100.0% | 5.821 |
| Tier2_Grid2x2_Coupled | Tabu-Swap-Greedy (FP12) | 115.7 | 0.9534% | 100.0% | 5.804 |
| Tier2_Grid2x2_Coupled | **FP12-SW-Tabu (Proposed)** | 115.7 | 2.0669% | 100.0% | 5.874 |
| Tier2_Grid2x2_Coupled | FP12-Swap-SA (lambda=0) | 115.7 | 39.1186% | 100.0% | 1.049 |
| Tier2_Grid2x2_Coupled | SA-Cold | 115.7 | 113.8323% | 0.0% | 30.662 |
| Tier2_Grid2x2_Coupled | SA-Warm | 115.7 | 39.6972% | 100.0% | 31.117 |
| Tier2_Grid2x2_Coupled | SQA-PIMC (Quantum-Insp) | 115.7 | 115.3747% | 0.0% | 30.009 |
| Tier2_Grid2x2_Coupled | dSB (Goto Ising) | 115.7 | 71.8631% | 4.17% | 4.958 |
| Tier2_Grid2x2_Coupled | bSB (Goto Ising) | 115.7 | 31.9523% | 0.0% | 3.899 |
| Tier3_Grid4x4_Scaled | Exact-HiGHS | 462.0 | 0.0% | 100.0% | 1509.476 |
| Tier3_Grid4x4_Scaled | Tabu-Vanilla (1bit,Cold) | 462.0 | 40.0358% | 100.0% | 3.506 |
| Tier3_Grid4x4_Scaled | Tabu-BitFlip-Warm (1bit) | 462.0 | 23.0748% | 100.0% | 3.344 |
| Tier3_Grid4x4_Scaled | Tabu-Swap-Cold (FP12) | 462.0 | 2.7925% | 100.0% | 7.104 |
| Tier3_Grid4x4_Scaled | Tabu-Swap-Greedy (FP12) | 462.0 | 0.3775% | 100.0% | 6.942 |
| Tier3_Grid4x4_Scaled | **FP12-SW-Tabu (Proposed)** | 462.0 | 1.9627% | 100.0% | 7.046 |
| Tier3_Grid4x4_Scaled | FP12-Swap-SA (lambda=0) | 462.0 | 18.7885% | 100.0% | 1.289 |
| Tier3_Grid4x4_Scaled | SA-Cold | 462.0 | 108.4897% | 0.0% | 42.881 |
| Tier3_Grid4x4_Scaled | SA-Warm | 462.0 | 18.8307% | 100.0% | 42.901 |
| Tier3_Grid4x4_Scaled | SQA-PIMC (Quantum-Insp) | 462.0 | 114.5502% | 0.0% | 48.552 |
| Tier3_Grid4x4_Scaled | dSB (Goto Ising) | 462.0 | 77.9408% | 0.0% | 26.738 |
| Tier3_Grid4x4_Scaled | bSB (Goto Ising) | 462.0 | 20.4453% | 0.0% | 21.814 |

### 3. Experiment TN3 – Fixed-Point Bit-Width Quantization Study for FPGA (Grid 2×2)

| Bit-Width | Solver | Small-Coeff Survival (%) | $G$ Register Width | One-Hot Valid (%) | Optimality Gap (%) |
| :---: | :--- | :---: | :---: | :---: | :---: |
| 6-bit | **FP-SW-Tabu (lambda=0)** | 64.53% | 8 bit | 100.0% | 2.8722% |
| 6-bit | FP-Swap-SA (lambda=0) | 64.53% | 8 bit | 100.0% | 33.9342% |
| 6-bit | Tabu-BitFlip (lambda>0) | 35.84% | 8 bit | 100.0% | 39.7314% |
| 6-bit | SA-Warm (lambda>0) | 35.84% | 8 bit | 100.0% | 39.6972% |
| 6-bit | SQA-PIMC (lambda>0) | 35.84% | 8 bit | 0.0% | 98.5814% |
| 6-bit | dSB-Ising (lambda>0) | 35.84% | 8 bit | 4.17% | 68.3927% |
| 8-bit | **FP-SW-Tabu (lambda=0)** | 73.01% | 10 bit | 100.0% | 3.4042% |
| 8-bit | FP-Swap-SA (lambda=0) | 73.01% | 10 bit | 100.0% | 36.6426% |
| 8-bit | Tabu-BitFlip (lambda>0) | 61.04% | 10 bit | 100.0% | 40.2914% |
| 8-bit | SA-Warm (lambda>0) | 61.04% | 10 bit | 100.0% | 39.6972% |
| 8-bit | SQA-PIMC (lambda>0) | 61.04% | 10 bit | 0.0% | 105.2104% |
| 8-bit | dSB-Ising (lambda>0) | 61.04% | 10 bit | 12.5% | 68.5206% |
| 10-bit | **FP-SW-Tabu (lambda=0)** | 84.61% | 12 bit | 100.0% | 3.1572% |
| 10-bit | FP-Swap-SA (lambda=0) | 84.61% | 12 bit | 100.0% | 33.2078% |
| 10-bit | Tabu-BitFlip (lambda>0) | 69.42% | 12 bit | 100.0% | 36.2753% |
| 10-bit | SA-Warm (lambda>0) | 69.42% | 12 bit | 100.0% | 39.6972% |
| 10-bit | SQA-PIMC (lambda>0) | 69.42% | 12 bit | 0.0% | 116.8054% |
| 10-bit | dSB-Ising (lambda>0) | 69.42% | 12 bit | 4.17% | 65.0725% |
| 12-bit | **FP-SW-Tabu (lambda=0)** | 94.77% | 14 bit | 100.0% | 2.0669% |
| 12-bit | FP-Swap-SA (lambda=0) | 94.77% | 14 bit | 100.0% | 32.8308% |
| 12-bit | Tabu-BitFlip (lambda>0) | 79.36% | 14 bit | 100.0% | 39.8223% |
| 12-bit | SA-Warm (lambda>0) | 79.36% | 14 bit | 100.0% | 39.6972% |
| 12-bit | SQA-PIMC (lambda>0) | 79.36% | 14 bit | 0.0% | 115.6683% |
| 12-bit | dSB-Ising (lambda>0) | 79.36% | 14 bit | 4.17% | 63.4906% |
| 16-bit | **FP-SW-Tabu (lambda=0)** | 99.92% | 18 bit | 100.0% | 3.1762% |
| 16-bit | FP-Swap-SA (lambda=0) | 99.92% | 18 bit | 100.0% | 32.0301% |
| 16-bit | Tabu-BitFlip (lambda>0) | 98.09% | 18 bit | 100.0% | 39.5252% |
| 16-bit | SA-Warm (lambda>0) | 98.09% | 18 bit | 100.0% | 39.6972% |
| 16-bit | SQA-PIMC (lambda>0) | 98.09% | 18 bit | 0.0% | 114.5785% |
| 16-bit | dSB-Ising (lambda>0) | 98.09% | 18 bit | 4.17% | 66.0067% |
| Float64 | **FP-SW-Tabu (lambda=0)** | 100.0% | 64 bit | 100.0% | 3.171% |
| Float64 | FP-Swap-SA (lambda=0) | 100.0% | 64 bit | 100.0% | 34.109% |
| Float64 | Tabu-BitFlip (lambda>0) | 100.0% | 64 bit | 100.0% | 40.182% |
| Float64 | SA-Warm (lambda>0) | 100.0% | 64 bit | 100.0% | 39.6972% |
| Float64 | SQA-PIMC (lambda>0) | 100.0% | 64 bit | 0.0% | 114.5785% |
| Float64 | dSB-Ising (lambda>0) | 100.0% | 64 bit | 4.17% | 67.1282% |

### 4. Exported Figures Index (300 DPI)

- `fig1_tn1_grid2x2_traffic_bus.png` (`results/figures/fig1_tn1_grid2x2_traffic_bus.png`)
- `fig1_tn1_single_traffic_bus.png` (`results/figures/fig1_tn1_single_traffic_bus.png`)
- `fig2_tn2_ablation_and_scaling.png` (`results/figures/fig2_tn2_ablation_and_scaling.png`)
- `fig3_tn3_fpga_bitwidth.png` (`results/figures/fig3_tn3_fpga_bitwidth.png`)
- `fig4_pareto_speed_optimality.png` (`results/figures/fig4_pareto_speed_optimality.png`)

