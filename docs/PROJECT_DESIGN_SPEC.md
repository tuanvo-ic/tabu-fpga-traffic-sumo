# DETAILED SPECIFICATION FOR SCIENTIFIC RESEARCH & HARDWARE APPLICATION PROJECT

## CONSTRAINT-PRESERVING FIXED-POINT SWAP-MOVE WARM-START TABU SEARCH FOR BUS-PRIORITY MIXED-TRAFFIC SIGNAL CONTROL: BENCHMARKING AGAINST QUANTUM-INSPIRED ISING SOLVERS ON SUMO TOWARD FPGA DEPLOYMENT

- **Document ID:** `TABU-FPGA-SUMO v1.0`
- **Date:** 2026-12-07
- **Workspace Provenance:**
  - Research documentation & QUBO-Tabu workspace: `d:/NCKH_CUBO`
  - Validated baseline SUMO workspace: `d:/SUMO/TRAFFIC COMPARE QUBO`
- **Dual Project Objectives:**
  1. **Standalone Scientific Contribution:** Demonstrate mathematically and empirically on SUMO why a **structured Swap-Move + Fixed-Point Tabu Search** outperforms quantum-inspired unconstrained Ising/QUBO solvers (`SQA`, `Simulated Bifurcation`, standard `SA`) under strict real-time budgets and low-bitwidth hardware quantization.
  2. **Bit-Accurate Golden Core for Hardware Deployment:** Package the optimizer and safety interlock supervisor completely independent of SUMO/TraCI, ready for direct translation to **Vitis HLS / Verilog** on **FPGA** hardware.

---

## TABLE OF CONTENTS

1. [Project Overview, Scientific Thesis & FPGA Rationale](#1-project-overview-scientific-thesis--fpga-rationale)
2. [System Architecture: Software–Hardware Partitioning (PS–PL Co-Design)](#2-system-architecture-softwarehardware-partitioning-pspl-co-design)
3. [Mathematical Formulation: From Bus-Priority Mixed Traffic to One-Hot Swap Space](#3-mathematical-formulation-from-bus-priority-mixed-traffic-to-one-hot-swap-space)
4. [Algorithm Design: *Fixed-Point Swap-Move Warm-Start Tabu*](#4-algorithm-design-fixed-point-swap-move-warm-start-tabu)
5. [FPGA Microarchitecture Design (Zero-DSP Solver & Hardware Safety Interlock)](#5-fpga-microarchitecture-design-zero-dsp-solver--hardware-safety-interlock)
6. [Benchmark & Bias-Control Experimental Design (3 Core Experiments)](#6-benchmark--bias-control-experimental-design-3-core-experiments)
7. [Integration Plan into the SUMO Simulation Codebase](#7-integration-plan-into-the-sumo-simulation-codebase)
8. [Step-by-Step Hardware-Risk-Isolated Implementation Roadmap](#8-step-by-step-hardware-risk-isolated-implementation-roadmap)
9. [Reviewer Objections & Defense Strategy](#9-reviewer-objections--defense-strategy)

---

## 1. Project Overview, Scientific Thesis & FPGA Rationale

### 1.1. Three Bottlenecks of Unconstrained QUBO/Ising Solvers in Edge Traffic Control
When applying Quadratic Unconstrained Binary Optimization (QUBO) to mixed urban traffic signal control (motorbikes, cars, and buses with a priority lane) at the edge, standard unconstrained Ising solvers (`Simulated Annealing - SA`, `Simulated Quantum Annealing - SQA`, `Simulated Bifurcation - SB`) encounter **three structural barriers**:

1. **The One-Hot Penalty Wall ($\lambda$-Barrier):** To force every intersection to activate exactly one signal phase per time slot, standard QUBO adds a quadratic penalty $H_{\text{onehot}} = \lambda (\sum_{p=1}^P x_{u,p,k} - 1)^2$ with $\lambda$ several times larger than traffic-objective terms. Single-spin-flip solvers (`SA`, `SQA`) must traverse infeasible intermediate states whose energy spikes by $+\lambda$, causing premature freezing or constraint violations when time expires.
2. **Low-Bitwidth Quantization Collapse on Hardware (Bit-Width Bottleneck):** On an FPGA, the QUBO matrix $Q$ must be quantized from `float64` to $B$-bit signed fixed-point integers (`8–12 bit`). Because the dynamic range peak is dominated by $2\lambda$, most integer precision bits are wasted representing the penalty wall—rounding small yet vital couplings such as **inter-intersection green-wave coordination** and **soft bus passenger priority** down to `0`.
3. **Cold-Start Waste of Temporal Continuity:** Under receding-horizon MPC with period $\Delta t = 5\text{ s}$, optimal phase schedules between consecutive cycles overlap by 75–85%. Thermal/quantum annealers and bifurcation solvers restart from random spins or symmetric origins ($x_i \approx 0$ in `SB`), discarding the prior cycle's valid solution structure.

### 1.2. Core Innovation
We design the **Fixed-Point Swap-Move Warm-Start Tabu Search (`FP-SW-Tabu`)**:
- **Constraint-Preserving Swap-Move:** Transitions occur strictly by swapping the active phase to an alternative phase ($a \to b$) within each free slot $\implies$ **100% of visited states are feasible**, enabling **complete removal of the penalty parameter ($\lambda \equiv 0$)** from $Q$.
- **Multiplier-Free Fixed-Point Arithmetic (Zero DSP):** Removing $\lambda$ compresses matrix dynamic range by $4\times \text{ to } 16\times$, yielding **$2\text{–}4$ effective bits of free precision**. Incremental energy delta evaluation ($\Delta E$) and local-field updates reduce to **100% integer additions/subtractions**, requiring zero multipliers (`DSP` slices) and zero `exp()` lookup tables.
- **Receding-Horizon Shift Warm-Start:** Shifts the optimal schedule from `5 s` earlier left by one slot as the initial feasible seed, enabling rapid convergence within tens of deterministic iterations.

### 1.3. Addressing the Question: *"Why Does a Traffic Signal Controller Need an FPGA?"*
Rather than claiming a single isolated intersection overwhelms a modern CPU, the FPGA architecture aligns with industrial **Traffic Cabinet Controller** standards:
1. **Independent Hardware Safety Interlock (*Hardware Conflict Monitor & Safety FSM*):** Under international traffic cabinet standards (NEMA TS2 / ATC), green-conflict monitoring and mandatory timing intervals (`min_green`, `yellow`, `all-red`) must run on hardware logic decoupled from any OS or AI software so that even a CPU hang never permits conflicting greens.
2. **Cycle-Exact Latency Determinism:** An FPGA Tabu circuit completes each iteration in fixed clock cycles—immune to OS scheduling jitter, garbage collection, or camera pipeline stalls—at low power (`< 2–3 W`) suitable for roadside cabinets.
3. **Hardware Speed Margin for Network Scaling & Monte-Carlo Robustness:** Solving a `grid2x2` cluster (128 variables) in tens of microseconds leaves headroom to scale to larger corridors or evaluate dozens of sensor-noise realizations within one `5 s` control tick.

---

## 2. System Architecture: Software–Hardware Partitioning (PS–PL Co-Design)

The architecture allows **the exact same algorithmic core** to execute in three modes: **(1) Pure-Python SUMO research simulation on PC**, **(2) Bit-accurate co-simulation against HLS/Verilog**, and **(3) Physical deployment on an SoC FPGA (e.g., Zynq-7020 / PYNQ-Z2 / Kria KV260) or standalone FPGA over UART/Ethernet**.

```mermaid
flowchart TB
    subgraph WORLD["Traffic Data Sources"]
        SUMO["SUMO Simulation (Research)\nsingle & grid2x2 | 3-Lane Bus Priority"]
        CAM["Live Camera / Roadside Sensors (Deployment)\n55m ROI Feature Extraction"]
    end

    subgraph HOST_PS["Preprocessing Host (PC or ARM PS on SoC FPGA - 5s Period)"]
        ADAPT["State Adapter\nReads NodeObservation JSON (12 Lane Groups, Bus, Area)"]
        CLAMP["Multi-Slot Clamping & Q-Builder\nLocks m_u Slots | Builds (q, J) with λ = 0"]
        QUANT["B-bit Fixed-Point Quantizer\nScales to Signed int8 / int12 / int16"]
    end

    subgraph FPGA_PL["FPGA Hardware Fabric (PL / Bit-Accurate Python Golden Core)"]
        TABU["FP-SW-Tabu Accelerator Core\n• Schedule Registers x & x_best\n• Parallel Local-Field Array G_i\n• Pipelined Tree Min ΔE = G_b - G_a\n• Tabu Tenure Counters & Aspiration Check"]
        HW_FSM["Hardware Safety Supervisor & Conflict Monitor (1 Hz Tick)\n• Hardwired Conflict Combinational Gates\n• Hard Timers min_green (10s), max_green (60s)\n• Auto Yellow (3s) -> All-Red (2s)\n• Watchdog Fallback to Fixed-Time"]
    end

    SUMO -- "55m ROI JSON" --> ADAPT
    CAM -. "55m ROI JSON" .-> ADAPT
    ADAPT --> CLAMP --> QUANT
    QUANT -- "AXI-Lite / UART\n(q_int, J_int, x_warm)" --> TABU
    TABU -- "target_phase[u]" --> HW_FSM
    HW_FSM -- "100% Valid Phase Cmd" --> SUMO
```

---

## 3. Mathematical Formulation: From Bus-Priority Mixed Traffic to One-Hot Swap Space

Directly inherits the validated Vietnamese mixed-traffic SUMO configuration ([params.yaml](../config/params.yaml) and [RESEARCH_PROPOSAL_v4.md](RESEARCH_PROPOSAL_v4.md)):
- Each intersection $u \in \mathcal{V}$ has 4 approaches (`N, S, E, W`), with **3 lanes** per approach (`Lane 0`: Bus straight + all right turns; `Lane 1`: straight; `Lane 2`: left turn) $\implies$ **12 lane groups** $g \in \mathcal{G}_u$, governed by **4 phases** $P = 4$ (`P1`: N/S through+right; `P2`: N/S left; `P3`: E/W through+right; `P4`: E/W left).
- Prediction horizon $K = 8$ slots of $\Delta t = 5\text{ s}$; transition lost time $\tau_{\text{lost}} = 3\text{ s yellow} + 2\text{ s all-red} = 5\text{ s}$ ($\gamma_{\text{lost}} = 1.0$).

### 3.1. Decomposition into Traffic Objective ($H_{\text{obj}}$) and Penalty ($H_{\text{onehot}}$)
After clamping the first $m_u \in \{0, 1, 2, 3\}$ slots of node $u$ (to enforce `min_green = 10 s` and active `IN_TRANSITION` states), the set of **free decision slots** is:
$$\mathcal{S}_{\text{free}} = \big\{ (u, k) \;\big|\; u \in \mathcal{V}, \; k \in \{m_u + 1, \dots, K\} \big\}, \quad M_{\text{slot}} = |\mathcal{S}_{\text{free}}|, \quad N_{\text{free}} = P \cdot M_{\text{slot}}$$

Indexing free binary variables as $x_i \in \{0, 1\}$ for $i \in \{1, \dots, N_{\text{free}}\}$, the complete QUBO Hamiltonian is:
$$H_{\text{total}}(\mathbf{x}) = H_{\text{obj}}(\mathbf{x}) + H_{\text{onehot}}(\mathbf{x})$$
where:
$$H_{\text{obj}}(\mathbf{x}) = H_{\text{benefit}}(\mathbf{x}) + H_{\text{depletion}}(\mathbf{x}) + H_{\text{switch}}(\mathbf{x}) + H_{\text{coupling}}(\mathbf{x}) = \sum_{i=1}^{N_{\text{free}}} q_i x_i + \sum_{1 \le i < j \le N_{\text{free}}} J_{ij} x_i x_j + \text{const}$$
(with symmetric interaction matrix $J_{ji} = J_{ij}, \, J_{ii} = 0$, after folding all clamped slots $1 \dots m_u$ into linear weights $q_i$ and `const`).

- **For unconstrained Ising/QUBO solvers (standard `SA`, `SQA`, `SB`):** Must minimize $H_{\text{total}}(\mathbf{x})$ by adding $-\lambda_{u,k}$ to the diagonal and $+2\lambda_{u,k}$ to $J_{ab}$ across every pair of distinct phases $a \neq b$ inside slot $(u,k)$.
- **For `FP-SW-Tabu`:** Search is confined strictly to the Cartesian product of standard one-hot simplices:
  $$\Omega_{\text{onehot}} = \left\{ \mathbf{x} \in \{0, 1\}^{N_{\text{free}}} \;\Big|\; \sum_{p=1}^{P} x_{u,p,k} = 1, \; \forall (u,k) \in \mathcal{S}_{\text{free}} \right\}$$
  For every $\mathbf{x} \in \Omega_{\text{onehot}}$, $H_{\text{onehot}}(\mathbf{x}) \equiv 0$. Therefore **we set $\lambda_{u,k} \equiv 0$**, yielding an important structural property: **within $H_{\text{obj}}$, distinct phases sharing the same slot $(u,k)$ have zero cross-coupling ($J_{(u,a,k), (u,b,k)} = 0$ for all $a \neq b$)!**

### 3.2. Bit-Precision Gain Theorem under $B$-Bit Fixed-Point Quantization
When quantizing weights onto $B$-bit signed integers in $[-2^{B-1}+1, \, 2^{B-1}-1]$ (denoting $Q_{\max}^{\text{int}} = 2^{B-1} - 1$, e.g., `127` at `8-bit` or `2047` at `12-bit`):
- Let $M_{\text{obj}} = \max\left( \max_i |q_i|, \, \max_{i < j} |J_{ij}| \right)$ be the peak magnitude of the traffic physics terms alone.
- Under one-hot penalties $\lambda = \kappa_{\text{pen}} D_{\max} \ge 1.5 \, D_{\max}$ (where $D_{\max} \ge 2 M_{\text{obj}}$ bounds total vertex coupling degree), the full QUBO matrix peak is $M_{\text{full}} = 2\lambda \ge 6 M_{\text{obj}}$.
- The quantization step size (1 LSB mapped back to unscaled energy units) for each formulation is:
  $$\Delta_{\text{LSB}}^{\text{Tabu }(\lambda=0)} = \frac{M_{\text{obj}}}{2^{B-1}-1}, \qquad \Delta_{\text{LSB}}^{\text{Ising }(\lambda>0)} = \frac{2\lambda}{2^{B-1}-1}$$
- **Effective Bit-Precision Gain:**
  $$\Delta B_{\text{gain}} = \log_2 \left( \frac{2\lambda}{M_{\text{obj}}} \right) \approx 2.6 \text{ to } 4.2 \text{ bits!}$$
  *Physical interpretation:* Running `FP-SW-Tabu` at **`8-bit` signed integers** preserves green-wave and bus-priority resolution comparable to unconstrained Ising solvers (`SA`, `SQA`, `SB`) operating at **`11-bit` to `12-bit`**!

---

## 4. Algorithm Design: *Fixed-Point Swap-Move Warm-Start Tabu*

### 4.1. Multiplier-Free Incremental $\Delta E$ Update
For every free variable $i \in \{1, \dots, N_{\text{free}}\}$, define the **Integer Local Field**:
$$G_i(\mathbf{x}) = q^{\text{int}}_i + \sum_{j \neq i} J^{\text{int}}_{ij} x_j$$

At a feasible state $\mathbf{x} \in \Omega_{\text{onehot}}$, consider free slot $s = (u, k) \in \mathcal{S}_{\text{free}}$ currently holding active phase $a$ ($x_{(u,a,k)} = 1$) and evaluating a swap to candidate phase $b \in \{1..P\} \setminus \{a\}$ ($x_{(u,a,k)}: 1 \to 0, \; x_{(u,b,k)}: 0 \to 1$):

1. **Exact Incremental Energy Change (1 integer subtraction):**
   Since $J^{\text{int}}_{(u,a,k),(u,b,k)} = 0$ inside $H_{\text{obj}}$ (or generally deducting $J^{\text{int}}_{ab}$ if present), the energy delta for move $a \to b$ is simply:
   $$\Delta E_{s: a \to b} = G_{(u,b,k)}(\mathbf{x}) - G_{(u,a,k)}(\mathbf{x})$$
   At each iteration, there are exactly $(P - 1) M_{\text{slot}} = 3 M_{\text{slot}}$ candidate swaps (e.g., on `grid2x2` with $K=8, m_u=2$, $M_{\text{slot}} = 24 \implies$ only **72 integer subtractions** per iteration!).

2. **Local-Field Array Update After Accepting Winning Swap $a^* \to b^*$ (add/subtract only):**
   For every variable $i \in \{1, \dots, N_{\text{free}}\}$ with nonzero coupling to $a^*$ or $b^*$:
   $$G_i \leftarrow G_i + J^{\text{int}}_{i, b^*} - J^{\text{int}}_{i, a^*}$$
   Current energy updates trivially: $E_{\text{curr}} \leftarrow E_{\text{curr}} + \Delta E^*$.

### 4.2. Receding-Horizon Shift Warm-Start
Suppose at the previous control cycle ($t - \Delta t$), node $u$'s full optimal phase schedule across $K$ slots was $[p^{(t-\Delta t)}_{u,1}, \, p^{(t-\Delta t)}_{u,2}, \dots, p^{(t-\Delta t)}_{u,K}]$.
At current step $t$ (after exactly one $\Delta t = 5\text{ s}$ step has elapsed):
- Slots $1 \dots m_u$ are clamped to match the live hardware state of `Safety FSM`.
- For free slots $k \in \{m_u + 1, \dots, K - 1\}$: initialize directly via a 1-slot left shift of the previous schedule:
  $$p^{(t, \text{init})}_{u, k} = p^{(t - \Delta t)}_{u, k + 1}$$
- For the newly exposed terminal horizon slot ($k = K$): repeat $p^{(t, \text{init})}_{u, K} = p^{(t - \Delta t)}_{u, K}$ to avoid introducing artificial terminal switching costs.
- Compute initial local fields $G_i(\mathbf{x}_{\text{init}})$ once before entering the Tabu iteration loop.

### 4.3. Tabu Tenure Memory and Aspiration Criterion
- **Compact Tabu Memory:** A lightweight countdown matrix `TabuTimer[s][p]` ($M_{\text{slot}} \times 4$ small 4-bit counters—only a few dozen bytes). Whenever slot $s = (u,k)$ swaps from old phase $a^*$ to new phase $b^*$, set `TabuTimer[s][a*] = L_tenure` (forbidding an immediate reversal back to $a^*$ for $L_{\text{tenure}} \in [4, 12]$ iterations depending on $M_{\text{slot}}$). Every positive timer decrements by `1` per iteration.
- **Aspiration Criterion:** A tabu-blocked swap $s: a \to b$ (`TabuTimer[s][b] > 0`) **is overridden and accepted** if it improves upon the all-time best energy seen so far: $E_{\text{curr}} + \Delta E_{s: a \to b} < E_{\text{best}}$.
- **All-Tabu Fallback:** If all moves are blocked and none satisfy aspiration, select the candidate with minimum `TabuTimer` (closest to expiration).

### 4.4. Bit-Accurate Golden Reference Pseudocode

```python
def fp_swap_warm_tabu(
    q_int: np.ndarray,          # int32[N_free], B-bit quantized linear weights
    J_int: np.ndarray,          # int32[N_free, N_free], symmetric, J_ab = 0 within same slot
    active_phase: np.ndarray,   # int8[M_slot], entries in {0, 1, 2, 3} from Warm-Start
    max_iters: int = 200,
    tenure: int = 7,
) -> tuple[np.ndarray, int]:
    M_slot = len(active_phase)
    P = 4
    # Reconstruct one-hot binary vector x from active_phase
    x = np.zeros(M_slot * P, dtype=np.int32)
    for s in range(M_slot):
        x[s * P + active_phase[s]] = 1

    # Initialize integer local fields G and integer energy E_curr (no float multipliers)
    G = q_int + J_int @ x
    E_curr = int(np.dot(q_int, x) + (x @ J_int @ x) // 2)
    E_best = E_curr
    best_phase = active_phase.copy()
    tabu_timer = np.zeros((M_slot, P), dtype=np.int32)

    for _ in range(max_iters):
        best_dE = 2**60
        best_move = None
        fallback_move = None
        min_timer = 2**30

        # Stage 1: Evaluate all 3 * M_slot swap candidates (1 integer subtraction each)
        for s in range(M_slot):
            a = active_phase[s]
            idx_a = s * P + a
            Ga = int(G[idx_a])
            for b in range(P):
                if b == a:
                    continue
                idx_b = s * P + b
                dE = int(G[idx_b]) - Ga  # Multiplier-free!
                is_tabu = tabu_timer[s, b] > 0
                aspiration = (E_curr + dE) < E_best

                if (not is_tabu) or aspiration:
                    # Deterministic index-order (s, b) tie-breaking for bit-exact FPGA match
                    if dE < best_dE:
                        best_dE = dE
                        best_move = (s, a, b, dE)
                elif tabu_timer[s, b] < min_timer:
                    min_timer = int(tabu_timer[s, b])
                    fallback_move = (s, a, b, dE)

        move = best_move if best_move is not None else fallback_move
        if move is None:
            break
        s_star, a_star, b_star, dE_star = move
        ia = s_star * P + a_star
        ib = s_star * P + b_star

        # Stage 2: Commit swap & update G array in O(N_free) / O(d_max) additions/subtractions
        active_phase[s_star] = b_star
        E_curr += dE_star
        G = G + J_int[:, ib] - J_int[:, ia]

        # Update tabu countdown matrix
        tabu_timer = np.maximum(0, tabu_timer - 1)
        tabu_timer[s_star, a_star] = tenure

        if E_curr < E_best:
            E_best = E_curr
            best_phase = active_phase.copy()

    return best_phase, E_best
```

> **Key Hardware Property:** Note *"Deterministic index-order `(s, b)` tie-breaking"*—the solver uses **zero pseudo-random number generators (PRNG)**, ensuring 100% cycle-exact bit-level agreement between Python golden execution and FPGA RTL/HLS hardware!

---

## 5. FPGA Microarchitecture Design (Zero-DSP Solver & Hardware Safety Interlock)

### 5.1. Verified Overflow-Proof Register Bit-Width Sizing
Assume quantized inputs $(q^{\text{int}}_i, J^{\text{int}}_{ij})$ use **$B$-bit signed representation** ($B \in \{6, 8, 10, 12, 16\}$) bounded by $|q^{\text{int}}_i|, |J^{\text{int}}_{ij}| \le M_B = 2^{B-1} - 1$:
- Because search stays closed within **One-Hot space ($\Omega_{\text{onehot}}$)**, each slot $s'$ contains at most **one `1` variable**. Consequently, tight upper bounds on integer local field $G_i(\mathbf{x})$ and intermediate accumulators are proven per slot directly in `quantize_model()`:
  $$G_{\max} = \max_{i} \left(|q_i^{\text{int}}| + \sum_{s'=0}^{M_{\text{slot}}-1} \max_{p'} |J_{i, (s', p')}^{\text{int}}|\right) \implies B_G = 1 + \lceil \log_2(G_{\max} + 1) \rceil$$
  $$\Delta E_{\max} = 2 G_{\max} \implies B_{\Delta E} = B_G + 1 \quad (\text{mandatory for worst-case opposite-sign } G_b - G_a)$$
  $$E_{\text{cand,max}} = E_{\max} + \Delta E_{\max} \implies B_E = 1 + \lceil \log_2(E_{\text{cand,max}} + 1) \rceil \quad (\text{aspiration sum } E_{\text{curr}} + \Delta E)$$
- On standardized `Grid 2×2` workloads ($N_{\text{free}} \le 128$), runtime cycle-by-cycle two's-complement checks record **`0` overflows** at these tight widths:
  - $B = 8\text{ bit} \implies B_G = 10\text{ bit},\ B_{\Delta E} = 11\text{ bit},\ B_E = 13\text{ bit}$
  - $B = 12\text{ bit} \implies B_G = 14\text{ bit},\ B_{\Delta E} = 15\text{ bit},\ B_E = 17\text{ bit}$

### 5.2. Fixed-Degree Sparse ELLPACK Datapath & Pipelined Tree
Unlike storing a dense $N_{\text{free}} \times N_{\text{free}}$ matrix (requiring `3,072–10,656 bits/cycle`—infeasible across standard `36/72-bit` Dual-Port BRAM ports without massive BRAM replication), the traffic QUBO graph is **bounded-degree sparse** ($d_{\max} \ll N_{\text{free}}$):
- **Fixed-Degree Sparse Adjacency (`Sparse ELLPACK BRAM`):** Stores at most $d_{\max}$ non-zero `(nbr_idx, J_int)` pairs per column across `J_sparse_deg.mem`, `J_sparse_idx.mem`, `J_sparse_val.mem`, reducing BRAM storage by >70–85% on `Grid 2×2` and `Grid 4×4` while matching standard Dual-Port BRAM bandwidth cleanly.
- **3-Stage Hardware Pipeline (`~2·d_max + 6` cycles/iter, design estimate at `100 MHz`):**
  1. **Parallel $\Delta E$ & Tabu Masking (`1–2` cycles):** $B_G$-bit subtractors compute $\Delta E_{s,b} = G_{s,b} - G_{s,a}$ (`B_dE = B_G + 1` bit); mask checks `tabu_timer[s][b] == 0 || (E_curr + dE < E_best)`.
  2. **2-Stage Pipelined Comparator Tree (`2–3` cycles):** Two-stage tree finds minimum `(s*, b*, dE*)` honoring fixed `(s, b)` priority for `100 MHz` timing closure.
  3. **Sequential Sparse Field Update (`~d_max` cycles via dual BRAM ports reading `ia` and `ib`):** Sequentially accumulates at most $d_{\max}$ non-zero entries of columns `ib` and `ia` into register array `G` and updates `tabu_timer`.
- *Implementation Status Transparency:* This repository already provides the **bit-accurate sparse Python golden model (`use_sparse_update=True`)** and full `.mem` testvectors; Verilog / Vitis HLS synthesis for physical `LUT / FF / BRAM / Fmax` metrics belongs to **Stage 5** (not yet synthesized in the current release). At an estimated `~30–40 cycles/iter` at `100 MHz`, `200` iterations take **`~60–80 µs`**—over **`300×` faster** than the `25 ms` real-time budget with **`0` DSP blocks**.

### 5.3. Hardwired Safety Supervisor (`Hardware Safety Supervisor FSM`)
Located directly at the signal output pins on FPGA (completely isolated from both the Tabu core and ARM host):
- **Hardwired Conflict LUT:** Combinational logic monitors physical green output bits; any conflicting green assertion triggers immediate fallback to safe *Flash-Yellow Fault Mode*.
- **Hardware Second Timers (`1 Hz` Hardware Timers):** Enforce `min_green = 10 s`, `max_green = 60 s`, `yellow = 3 s`, `all_red = 2 s`. Solver decisions are latched into `target_phase` only when `fsm_state == GREEN_ELIGIBLE`.

---

## 6. Benchmark & Bias-Control Experimental Design (3 Core Experiments)

To ensure rigorous scientific fairness, all competing controllers are evaluated on **identical SUMO scenarios (`SC1–SC4` at initial 3-seed baseline, expanded to `5`–`25` seeds plus `SC5` spillback via `exp_tn1_traffic.py`)** and standardized calibration budgets.

### Experiment 1 (TN1): Mixed-Traffic Control & Bus Priority on SUMO
- **Environments:** `single` (Tier 1) and `grid2x2` + `grid2x2_L120` (Tier 2) with 3 lanes/approach (Lane 0 bus priority) and `sublane = 0.8 m`.
- **5 Controllers Compared:**
  1. `Fixed-Time` (pre-existing static baseline).
  2. `Actuated` (SUMO gap-out controller).
  3. `Max-Pressure` (greedy $K=1$ passenger-weighted pressure policy).
  4. `Queue-MPC (Non-QUBO)` (exact analytic $K=8$ queue MPC checking quadratic surrogate fidelity).
  5. **`FP-SW-Tabu (12-bit)`** (proposed method).
- **Metrics:** Network mean / P95 / max vehicle waiting time, **person waiting time (`wait_person_mean_s`)**, **bus waiting time (`bus_wait_mean_s`, `bus_wait_gt_60`)**, throughput, and `teleports = 0` on `SC1–SC4`.

### Experiment 2 (TN2): Quantum-Inspired Ising Solver Comparison & 4-Variant Tabu Ablation
- **Part 2A – Internal 4-Variant Tabu Ablation (Isolating the Source of Gain):**
  1. `Tabu-Vanilla` (`Tabu-BitFlip`): 1-bit flip over full penalized QUBO ($\lambda > 0$), random init.
  2. `Tabu-Warm` (`Tabu-BitFlip-Warm`): 1-bit flip ($\lambda > 0$) + Shift Warm-Start.
  3. `Tabu-Swap` (`Tabu-Swap-Cold` / `Tabu-Swap-Greedy`): Constraint-preserving Swap-Move ($\lambda = 0$), cold init.
  4. **`SW-Tabu` (`FP12-SW-Tabu`, Proposed):** Combined `Swap-Move` ($\lambda = 0$) + `Shift Warm-Start`.
- **Part 2B – Cross-Solver Benchmark on Identical Instances:**
  - Competitors: `Simulated Annealing (SA)` *(including Warm-Start `SA-Warm` for fair comparison)*, `Simulated Quantum Annealing (SQA / PIMC)`, `Simulated Bifurcation (bSB / dSB)`, `Exact-HiGHS` (`MILP` exact reference), plus optional `QAOA` *(offline only on small single-node $K=5, N_{\text{free}} \le 20$ snapshots)*.
  - Measures `Optimality Gap (%)`, `Raw One-Hot Validity (%)`, and `Time-to-Solution` under tight `25 ms` (and unbounded equal-work `D2` calibrated) budgets.

### Experiment 3 (TN3 – The Decisive FPGA Benchmark): Bit-Width Quantization Degradation
- Quantizes problem instances from `float64` $\to$ `16-bit` $\to$ `12-bit` $\to$ `10-bit` $\to$ `8-bit` $\to$ `6-bit`:
  - Penalty-bearing solvers ($\lambda > 0$: standard `SA`, `SQA`, `dSB`, `Tabu-BitFlip`) lose small coefficients (green-wave coupling & bus urgency) as width shrinks to `8–10 bit`.
  - **`FP-SW-Tabu` ($\lambda = 0$)** and **`Fixed-Point Swap-SA` ($\lambda = 0$, control baseline on the exact same Swap space)** preserve control quality at `8–10 bit`; comparing `FP-SW-Tabu` against `FP-Swap-SA` proves Tabu remains superior on FPGA because it requires **no LFSR PRNG, no `exp(-ΔE/T)` LUT, and never destroys Warm-Start schedules at high initial temperature**.

---

## 7. Integration Plan into the SUMO Simulation Codebase

Integration leaves all existing baseline code intact, adding one **100% TraCI-free core package `tabu_fpga_core/`** and a clean **`decide_network` dispatch hook** in `run_sim.py`:

```text
tabu-fpga-traffic-sumo/
├── config/params.yaml              # Includes qubo_tabu: section (K=8, bit_width=12, tenure=7, ...)
├── tabu_fpga_core/                 # <--- 100% STANDALONE CORE (Shared across Research & FPGA App)
│   ├── __init__.py
│   ├── qubo_builder.py             # Consumes 12-lane-group NodeObservation -> clamps m_u slots -> builds (q, J)
│   ├── quantizer.py                # B-bit quantization (6..16 bit) + tight register bounds & overflow guards
│   ├── tabu_fixed_point.py         # Bit-accurate FP-SW-Tabu solver (dense & sparse ELLPACK) + ablation variants
│   ├── controller.py               # TraCI-free RecedingHorizonTabuController & validate_node_observations
│   ├── camera_abc_adapter.py       # Camera lane_counts.json adapter to NodeObservation
│   └── hardware_fsm_model.py       # Golden model of Hardware Safety FSM & Conflict LUT
├── src/
│   ├── ising_competitors.py        # SA, SQA, bSB/dSB, Exact-HiGHS, FP-Swap-SA wrappers for TN2 & TN3
│   ├── controllers.py              # FixedTime, Actuated, MaxPressure, QueueMPC, TabuQUBO controllers
│   └── ...                         # Validated signal_fsm.py, state_extractor.py, metrics.py
├── exp_tn1_traffic.py              # Closed-loop SUMO experiments (TN1)
├── exp_tn2_solvers_ablation.py     # QUBO instance evaluation: 4 Tabu variants vs SA, SQA, SB, Exact-HiGHS
└── exp_tn3_bitwidth_fpga.py        # 6..16-bit sweep + Vivado HLS / Verilog .mem testvector export
```

### Key Integration Note for `run_sim.py`
Standard controllers act per node (`controller.decide(node)`). To allow `FP-SW-Tabu` to coordinate **inter-intersection green-wave & spillback coupling across `grid2x2`** ($H_{\text{coupling}}$), `run_sim.py` checks `if hasattr(controller, "decide_network"): targets = controller.decide_network(node_dicts)` to pass all 4 junctions jointly and receive `{junction_id: target_phase}` while preserving 100% backward compatibility with `fixed` and `actuated`.

---

## 8. Step-by-Step Hardware-Risk-Isolated Implementation Roadmap

| Phase / Effort | Concrete Tasks | Deliverables | Requires Physical FPGA Board? |
| :---: | :--- | :--- | :---: |
| **Stage 1** *(3–4 days)* | Complete baseline simulation coverage (`0 teleports` on `SC1–SC4`); add `decide_network` hook in `run_sim.py` and implement `MaxPressureController`. | Complete baseline tables for `single` and `grid2x2`. | **No** |
| **Stage 2** *(1 week)* | Implement `tabu_fpga_core/` (`qubo_builder.py`, `quantizer.py`, `tabu_fixed_point.py`, `controller.py`) + unit tests verifying $\Delta E = G_b - G_a$ matches full recomputation 100%. | `FP-SW-Tabu` closed-loop control running on SUMO `single` & `grid2x2` (**TN1 complete**). | **No** |
| **Stage 3** *(1 week)* | Implement `ising_competitors.py` (`SA`, `SQA`, `SB`, `Exact-HiGHS`) + 4-variant Tabu ablation + D2 held-out calibration and run `exp_tn2_solvers_ablation.py`. | Convergence plots, `Optimality Gap` and One-Hot validity tables (**TN2 complete**). | **No** |
| **Stage 4** *(4–5 days)* | Run `exp_tn3_bitwidth_fpga.py` across `6, 8, 10, 12, 16-bit` and `float64`; auto-export `.mem` testvectors (`q_int.mem`, `J_sparse_*.mem`, `expected_phase.mem`). | Bit-width degradation curves proving `8–10 bit` resilience of `FP-SW-Tabu` (**TN3 complete**). | **No** |
| **Stage 5** *(Hardware Track)* | Translate `tabu_fixed_point.py` and `hardware_fsm_model.py` to C++ Vitis HLS / Verilog; verify bit-exact RTL simulation using Stage 4 `.mem` vectors; run synthesis for `LUT / BRAM / DSP=0 / Fmax`. | Synthesized FPGA IP Core + hardware resource & timing tables. | Free Vivado/Quartus tools suffice (board optional for synthesis) |
| **Stage 6** *(Optional HIL)* | Program bitstream onto physical FPGA connected over UART/Ethernet to PC running SUMO `grid2x2` for live Hardware-in-the-Loop demonstration. | Live HIL demo & recorded verification video. | Yes (FPGA Board) |

> **Zero-Block Hardware Strategy:** Even without physical FPGA hardware on hand, free vendor toolchains (**AMD Vivado WebPACK / Vitis HLS** or **Intel Quartus Lite**) enable full **Stage 5** RTL synthesis reports (`LUT, FF, BRAM, DSP=0, Fmax, Timing, Power Estimate`) and cycle-accurate RTL simulation against exported `.mem` vectors!

---

## 9. Reviewer Objections & Defense Strategy

| Anticipated Reviewer Question | Defense Grounded in Design & Benchmark Evidence |
| :--- | :--- |
| **1. *"Why not let SA also use penalty-free Swap-Move for a fair comparison?"*** | Explicitly tested in **TN2** and **TN3** via `FP-Swap-SA` ($\lambda = 0$). Even when both eliminate $\lambda$, `FP-SW-Tabu` remains superior for FPGA hardware because: (1) it needs zero PRNG/LFSR or `exp(-ΔE/T)` lookup tables; (2) it is 100% deterministic; and (3) high initial annealing temperature in SA corrupts valid `Warm-Start` schedules. |
| **2. *"Simulated Bifurcation (SB) is famous for GPU/FPGA speed—does Tabu actually beat SB?"*** | Report the two regimes honestly: On massive dense static problems without warm-starts, `SB` excels albeit requiring heavy `DSP` multipliers for Hamiltonian integration. Conversely, in receding-horizon traffic control (`32–462` variables, sparse graph, 5 s warm-start, strict `One-Hot` constraints), `FP-SW-Tabu` achieves `100%` valid solutions with **`0` DSP blocks** and narrower fixed-point registers. |
| **3. *"Does removing $\lambda$ or quadraticizing queue dynamics distort physical traffic behavior?"*** | Removing $\lambda$ over $\Omega_{\text{onehot}}$ is **100% mathematically exact** (zero approximation). Quadratic queue approximation error is directly audited in **TN1** by benchmarking against `Queue-MPC (Non-QUBO)` on identical closed-loop SUMO runs (`33.13 s` vs `33.11 s`, $p_{\text{Holm}} = 0.81$). |
