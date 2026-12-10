# SCIENTIFIC RESEARCH PROPOSAL & IMPLEMENTATION PLAN (REVISED V4.0)

## BENCHMARK TESTBED FOR EVALUATING QUBO/ISING SOLVERS (CLASSICAL, MATHEMATICAL PROGRAMMING & QUANTUM-INSPIRED) IN MULTI-INTERSECTION MIXED TRAFFIC SIGNAL CONTROL ON SUMO TOWARD EDGE DEPLOYMENT

**Specification of the experimental testbed, surrogate-objective fidelity verification, multi-solver benchmarking under mixed traffic with bus priority lanes, and edge-sensor extension interface**

- **Version:** 4.0 (Revised for benchmark-testbed scope, 3-lane bus-priority layout, Vietnamese mixed traffic, and 6 QUBO formulation fixes)
- **Updated:** 2026-12-06
- **Project Workspace:** `d:/NCKH_CUBO`

---

## CHANGELOG TABLE (V3.0 $\to$ V4.0)

| Section | Concrete Revisions | Rationale |
| :--- | :--- | :--- |
| **Document-Wide** | Tagged every physical constant, traffic parameter, signal timing, and algorithm parameter as `[SOURCE: ...]` or `[ASSUMPTION: ...]`; standardized 3-lane layout (`Lane 0` Bus/Right, `Lane 1` Straight, `Lane 2` Left). | Ensure parameter provenance transparency without ungrounded magic numbers; eliminate legacy lane suffixes (`_L`, `_S`, `_SR`). |
| **Sections 1, 4, 10, 11 & Appendix B** | Refocused scope from building a general-purpose software framework to an **experimental benchmark testbed**; dropped multi-layer `Base*` abstractions and Stage-6 public data packaging; simplified layout to focused modules, 3 experiment runners (`e1, e2, e3`), 1 analysis script, `benchmarks/`, and `results/`. | Align with team experiment goals (Part A4), reducing software engineering overhead unrelated to the research questions while keeping all 4 tiers, solvers, E2 dumps, and Stage-B schema intact (Parts A1, A2). |
| **Sections 3 & 11** | Marked the two active implementation tiers (`[ACTIVE PRIORITY TIERS: Tier 1 and Tier 2 – Primary 2×2 Grid]`); preserved Tier 0, remaining Tier 2 variants, and Tier 3; added practical free-variable counts $N_{\text{free}}$ to the scaling table. | Reflect the team's phased execution priority without narrowing overall design scope (Parts A1, A3, C4). |
| **Section 5 (Rewritten)** | Specified right-hand 3-lane network (SUMO lane index right-to-left: `0` bus priority + right turn, `1` through, `2` left turn); 3 vehicle classes (`car`, `motorbike`, `bus`) with TCVN 4054:2005 PCU table & assumed occupancies; `sublane` enabled as primary mode; 12 lane groups/junction inside `55 m` ROI using area occupancy, bus-specific features, and zero long-term ID tracking; added Section 5.4 field survey calibration plan. | Capture Vietnamese mixed-traffic physics, integrate soft bus priority, guarantee compatibility with Stage-B camera pipelines, and define an explicit empirical calibration protocol (Parts B1–B7). |
| **Sections 6.1 & 6.2** | Added contraction analysis from $N$ down to $N_{\text{free}}$ via variable clamping; inserted explicit slot-1 effective green fraction $\max(0, \Delta t - t_{\text{trans\_rem}})/\Delta t$ during `IN_TRANSITION` in $H_{\text{benefit}}$; formally defined $B_{u,p}$ over 12 lane groups using queue-capped discharge, passenger/PCU soft bus weights, and dimensionless scaling. | Fix missing $B_{u,p}$ definition (C1), slot-1 benefit overcounting during yellow/all-red transitions (C5), and clarify exact free-variable counts (C4). |
| **Section 6.3** | Fixed $H_{\text{depletion}}$ around residual queue after $(k-1)$ consecutive green slots $\max(0, Q + (k-1)\Delta t \cdot A - (k-1)\Delta t \cdot s)$ so penalty increases monotonically as queues clear; documented continuous-from-start assumption and pairwise limitation. | Fix inverted kinetic sign in v3 (where numerator accumulated arrivals without subtracting prior green discharge) (C2). |
| **Sections 6.4 & 6.5** | Defaulted $C_{u,pq} = 0$ to prevent double-counting transition lost time already captured in $H_{\text{benefit}}$ (moving $C_{u,pq} > 0$ to ablation); computed inter-node travel delay table $\tau_{uv}$, selecting `120 m` links and $K=8$ to preserve rich green-wave couplings; remapped $\Phi(u,p), f, r$ for 3 lanes and 12 lane groups with mandatory post-clamping coupling count logging. | Fix lost-time double counting (C6), green-wave coupling collapse at small $K$ (C3), and turning-flow mapping under 3 lanes (C7). |
| **Sections 7 & 9** | Dropped unrealistic `2 ms` budget; separated pure `solve_time_ms` from `end_to_end_time_ms` on fixed hardware; added equal-budget hyperparameter tuning protocol on a separate set; specified Tier 1–2 snapshot provenance and Tier 3 structural checks; replaced exhaustive E1 SUMO rollouts with stratified sampling + `saveState/loadState`; detailed integer scaling & `CP-SAT` rounding bound; defined explicit Holm hypothesis families; added class-wise, bus, and person-level metrics. | Guarantee computational feasibility, prevent solver-benchmarking bias, and establish rigorous statistical inference (Parts D1–D7). |
| **Appendix A & Closing Sections** | Updated `TrafficStateMessage` JSON for 12 lane groups and bus features; added mandatory **"Unapplied Proposals"** and **"Open Uncertainties"** sections. | Meet specification completeness and scope control requirements (Part E2, Deliverables 3 & 4). |

---

## TABLE OF CONTENTS

1. [Scientific Problem Statement and Two-Stage Scope](#1-scientific-problem-statement-and-two-stage-scope)
2. [Core Research Questions](#2-core-research-questions)
3. [Four-Tier Experimental Scaling Design](#3-four-tier-experimental-scaling-design)
4. [Fair Benchmark Testbed Architecture (Controller & Solver Agnostic)](#4-fair-benchmark-testbed-architecture-controller--solver-agnostic)
5. [3-Lane Mixed-Traffic Network, Vehicle Model, and ROI Feature Standardization](#5-3-lane-mixed-traffic-network-vehicle-model-and-roi-feature-standardization)
6. [Revised QUBO Mathematical Formulation (Signal Physics, Soft Bus Priority & 3-Lane Coupling)](#6-revised-qubo-mathematical-formulation-signal-physics-soft-bus-priority--3-lane-coupling)
7. [Accurate Taxonomy of QUBO/Ising Solvers and Non-QUBO Baselines](#7-accurate-taxonomy-of-quboising-solvers-and-non-qubo-baselines)
8. [Multi-Slot Clamping Synchronization and Safety Supervisor](#8-multi-slot-clamping-synchronization-and-safety-supervisor)
9. [Experimental Design: Model vs. Solver Decoupling, Ablation & Statistics](#9-experimental-design-model-vs-solver-decoupling-ablation--statistics)
10. [Minimal Source Structure of the Benchmark Testbed](#10-minimal-source-structure-of-the-benchmark-testbed)
11. [Feasible Execution Roadmap and Risk Control](#11-feasible-execution-roadmap-and-risk-control)
- [Appendix A. `TrafficStateMessage` Specification (12 Lane Groups & Bus Features)](#appendix-a-trafficstatemessage-specification-12-lane-groups--bus-features)
- [Appendix B. Closed-Loop Benchmark & Offline Instance Export Pseudocode](#appendix-b-closed-loop-benchmark--offline-instance-export-pseudocode)
- [Unapplied Proposals](#unapplied-proposals)
- [Open Uncertainties](#open-uncertainties)

---

## 1. Scientific Problem Statement and Two-Stage Scope

### 1.1. Combinatorial Complexity Structure and Justification for Rigorous Benchmarking
In multi-step lookahead traffic signal control, computational complexity depends sharply on network scale:
- **At an isolated intersection:** With few phases ($P = 4$) and finite prediction horizon ($K = 5\text{–}8$ slots `[ASSUMPTION: sensitivity evaluated in Section 9.1]`), the valid phase-schedule space satisfying one-hot selection per slot has size only $P^K = 1{,}024 \text{ to } 65{,}536$ combinations (even smaller after clamping `min_green` slots). A single intersection with small fixed $P, K$ is **not meaningfully NP-hard** and can be solved exactly in milliseconds via vectorized enumeration, Dynamic Programming, or Mixed-Integer Programming (`CP-SAT`).
- **At a coupled multi-intersection network scale:** Jointly optimizing $|\mathcal{V}|$ adjacent intersections coupled via through, left, and right turns across short urban links introduces frustration between bus priority, local queue dissipation, and inter-node green waves, expanding the valid search space exponentially as $P^{|\mathcal{V}| \cdot K}$.

Many studies map signal control into **QUBO (Quadratic Unconstrained Binary Optimization)** or **Ising** Hamiltonians for quantum-inspired or variational bifurcation solvers. However, under **mixed motorbike-heavy traffic with bus priority lanes**, an objective testbed is needed to answer three empirical questions:
1. **Quadratic Surrogate Fidelity:** Real queue dynamics are piecewise nonlinear and bounded below at `0`. When approximated as a quadratic QUBO polynomial, do **low-QUBO-energy schedules** truly yield **low vehicle and person waiting times** relative to optimizing an exact analytic queue model (`Queue-MPC / DP`)?
2. **True Solver Crossover Threshold:** Across tens to hundreds of variables, classical exact solvers (`CP-SAT`, branch-and-bound) and classical metaheuristics (`Simulated Annealing`, `Tabu Search`) are highly competitive. At what free-variable scale $N_{\text{free}}$ and runtime budget (`10–100 ms` `[ASSUMPTION: empirically tested in Section 9.1]`) do quantum-inspired solvers (`Simulated Quantum Annealing`, `Simulated Bifurcation`) separate from classical baselines?
3. **Closed-Loop Robustness under Edge Execution Constraints:** Under realistic transition lost time, soft bus priority, bounded compute budgets, and edge-sensor estimation noise, how does closed-loop traffic efficiency vary across controllers?

### 1.2. Two-Stage Research Partitioning (Two-Paper Strategy)
The program is split into **two sequential stages connected via a standardized state interface**, where this document specifies an **experimental testbed for comparative data collection** (rather than a commercial framework):
- **Stage A (Scope of v4.0 – Paper 1):** Construct the mixed-traffic SUMO QUBO testbed; audit QUBO surrogate fidelity against exact queue dynamics; benchmark QUBO/Ising solvers (classical exact, classical metaheuristics, quantum-inspired Monte Carlo, bifurcation dynamics, and offline simulated QAOA) across 4 tiers under time budgets and controlled sensor noise.
- **Stage B (Follow-on Track – Paper 2):** Integrate a real computer-vision pipeline (`YOLO + local tracking / zone counts + BEV Homography`) and **Hardware-in-the-Loop (HIL)** deployment on edge hardware. Stage A fixes the `55 m` ROI `TrafficStateMessage` contract without long-term object ID tracking (Appendix A) for seamless Stage-B coupling.

---

## 2. Core Research Questions

- **RQ1 (QUBO Surrogate Fidelity):** *What is the rank correlation (Spearman's $\rho$, Kendall's $\tau$) and decision regret between the QUBO Hamiltonian (with 12-lane-group soft bus priority) and exact analytic queue dynamics (`Queue-MPC / DP`) plus SUMO rollouts? Which quadratic components (transition lost-time deduction, saturation depletion, switching penalties, 3-lane network coupling) genuinely matter in ablation studies?*
- **RQ2 (Ising/QUBO Solver Scaling & Crossover):** *From isolated intersections (Tier 1) through mid-size grids (Tier 2) up to large traffic-structured synthetic grids (Tier 3, nominal $N \to 2560$), under identical hyperparameter tuning and time budgets (`10 ms, 25 ms, 50 ms, 100 ms`), at what $N_{\text{free}}$ do exact solvers (`Vectorized Enum`, integer-quantized `CP-SAT`) concede to `SA`, `Tabu`, `SQA`, and `Simulated Bifurcation`? For offline classical `QAOA` simulation (Tier 1 only, $N \le 20$), how does approximation ratio scale with circuit depth $p$?*
- **RQ3 (Closed-Loop Robustness in Mixed Traffic):** *In closed-loop SUMO control under tight compute budgets and simulated sensor noise, how do solvers and traffic controllers (`Fixed-Time`, `Actuated`, `Max-Pressure`, `Queue-MPC`) compare across vehicle-class waiting times, bus delay, and person-weighted waiting?*

---

## 3. Four-Tier Experimental Scaling Design

The testbed maintains 4 architectural tiers separating unit checks, surrogate validation, closed-loop traffic evaluation, and scaling crossover analysis.

> **Active Implementation Priority (per Part A3):**  
> **`[ACTIVE TIERS: Tier 1 (4-Phase Single Intersection) and Tier 2 (Primary 2×2 Grid)]`** *(See "Open Uncertainties" at the end if the team alters priority pair labels; Tier 0, remaining Tier 2 grids, and Tier 3 remain in the full blueprint).*

Given decision period $\Delta t = 5\text{ s}$ `[ASSUMPTION: sensitivity checked in Section 9.1]`, minimum green $t_{\text{min\_green}} = 10\text{ s}$ (`2` slots) `[ASSUMPTION: verify against local signal timing in Section 5.4]`, and transition lost time `3 s yellow + 2 s all-red` ($\tau_{\text{lost}} = 5\text{ s} = 1$ slot) `[ASSUMPTION: verify in Section 5.4]`, each node locks up to $m_u \in \{0, 1, 2, 3\}$ leading slots (Section 6.1). Thus actual free variables $N_{\text{free}}$ never exceed nominal $N = |\mathcal{V}| P K$:

| Tier | Implementation Status | Network Topology | Phases $P$ & Horizon $K$ | Nominal Variables $N = |\mathcal{V}| P K$ | Free Variables $N_{\text{free}}$ ($m_u \in \{0..3\}$) | Role in Benchmark Testbed |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Tier 0** | Baseline sanity plan | Isolated 1-node (no turns, from v3) | $P=2$, $K=4$ | **$8$ vars** | **$2 \text{ – } 8$ vars** | Exhaustive unit verification of $Q$ algebra, multi-slot clamping, and signal safety FSM. |
| **Tier 1** | **`[ACTIVE – PRIORITY TIER 1]`** | Isolated 4-phase intersection, 3 lanes/approach (bus lane) | $P=4$, $K=8$ *(sub-config $K=5$ for offline `QAOA`)* | **$32$ vars** *(sub: **$20$ vars** at $K=5$)* | **$20 \text{ – } 32$ vars** *(sub: **$8 \text{ – } 20$ vars** at $K=5$)* | **Core E1 (RQ1) & Small-Scale E2:** Verify QUBO vs. Queue-MPC/SUMO alignment, `min_green` violation rate, real-time `Exact Enum`, and offline `QAOA` ($K=5$). |
| **Tier 2** | **`[ACTIVE – PRIORITY TIER 2: Grid 2×2]`** *(Corridor $1\times 4$ & Grid $3\times 3$ planned)* | Corridor $1\times 4$, **Grid $2\times 2$** ($|\mathcal{V}|=4$), Grid $3\times 3$ ($|\mathcal{V}|=9$), 3 lanes/approach | $P=4$, $K=8$ *(plus $K \in \{4,6,8\}$)* | **$128$ vars** (`2x2`, `1x4`) to **$288$ vars** (`3x3`) | **$80 \text{ – } 128$ vars** (`2x2`, `1x4`); **$180 \text{ – } 288$ vars** (`3x3`) | **Core Closed-Loop E3 (RQ3) & Mid-Scale E2:** Closed-loop `RHC-QUBO` vs. `Queue-MPC`, `Max-Pressure`, `Actuated`, `Fixed-Time` with green waves and bus priority. |
| **Tier 3** | Scaling plan (E2) | Scaled grids $4\times 4 \to 8\times 8$ ($|\mathcal{V}| \in [16, 64]$) & Traffic-Structured Synthetic QUBO | $P=4$, $K \in \{8, 10\}$ | **$512 \to 2560$ vars** | **$320 \to 2560$ vars** *(at $8\times 8, K=10$: $1792 \text{ – } 2560$ vars)* | **Crossover Stress-Test (RQ2):** Locate exact-vs-heuristic performance crossover (`CP-SAT`/`SCIP` vs. `SA / Tabu / SQA / SB`) under `10–100 ms` caps. |

---

## 4. Fair Benchmark Testbed Architecture (Controller & Solver Agnostic)

Following streamlined engineering guidelines (Part A4), the codebase avoids deep OOP hierarchies or redundant `Base*` layers, organizing functions directly around standardized interfaces (`TrafficStateMessage` and matrix `Q`) so every controller and solver consumes identical inputs under the exact same Safety Supervisor:

1. **SUMO Interface & Signal FSM Module (`sumo_sim.py`):** Steps simulation at `1 s`, extracts `55 m` ROI observations across 12 lane groups/node (strictly isolated from global evaluation metrics), and operates `Safety Supervisor` (yellow/all-red insertion and `teleport` telemetry).
2. **QUBO Formulation & Clamping Module (`qubo_model.py`):** Consumes state messages, locks $m_u$ leading slots per live signal state, builds reduced matrix $Q$ over $N_{\text{free}}$ variables, decodes schedules, and optionally dumps `.npz` + `.json` snapshots to `benchmarks/` for offline E2 runs.
3. **Controllers Module (`controllers.py`):** Uniform input/output policies for `Fixed-Time`, `Actuated`, `Max-Pressure`, `Queue-MPC (Non-QUBO)`, and `RHC-QUBO`.
4. **Solvers Wrapper Module (`solvers.py`):** Thin wrappers invoking `ExactEnum`, `CP-SAT / SCIP` (with integer quantization), `SA`, `Tabu`, `SQA`, `SB`, and offline `QAOA`, logging pure solve time separately from end-to-end latency.

```mermaid
flowchart LR
    SUMO["SUMO Simulation\n(3 Lanes/Approach | Bus Priority | Sublane)"]
    ROI["55m ROI Extractor\n(TrafficStateMessage: 12 Lane Groups, Bus, Area)"]
    CTRL["Control Policies (controllers.py)\nFixed | Actuated | MaxPressure | QueueMPC | RHC-QUBO"]
    QMOD["qubo_model.py\n(Clamp m_u Slots + Build Q over N_free)"]
    DUMP[("benchmarks/\n(.npz QUBO instances)")]
    SOLV["solvers.py\nEnum | CP-SAT/SCIP | SA | Tabu | SQA | SB | QAOA(offline)"]
    SAFE["Safety Supervisor FSM (1s tick)\n(Min/Max Green, 3s Yellow, 2s All-Red, Conflict Check)"]

    SUMO --> ROI --> CTRL
    CTRL --> QMOD --> SOLV --> CTRL
    QMOD -. "Dump snapshot" .-> DUMP
    DUMP -. "Run E2" .-> SOLV
    CTRL --> SAFE --> SUMO
```

---

## 5. 3-Lane Mixed-Traffic Network, Vehicle Model, and ROI Feature Standardization

*(Applied uniformly across all 4-phase tiers: Tier 1, Tier 2, and Tier 3; Tier 0 retains 1-node 2-phase straight-only geometry for formula unit tests).*

### 5.1. Three-Lane Standard Layout (with Bus Priority Lane) and 4-Phase Permutations
- **Right-Hand Driving & SUMO Lane Indexing:** Vehicles drive on the right. In SUMO, approach `lane index` numbers run **right to left**: **`Lane 0` is the rightmost curb lane**, `Lane 1` is the center lane, and `Lane 2` is the leftmost median lane `[SOURCE: SUMO Road Networks Documentation; verify visually in netedit and via linkIndex logs on the installed SUMO build]`. Lane width is $w_{\text{lane}} = 3.5\text{ m}$ `[ASSUMPTION: cross-check against surveyed reference geometry in Section 5.4]`.
- **Movement Permissions Across the 3 Approach Lanes:**
  - **`Lane 0` (Rightmost Curb Lane – BUS PRIORITY LANE):** Soft-priority shared lane rather than strict bus-only. `bus` is allowed **through and right turn**. `car` and `motorbike` may enter `Lane 0` **only to turn right** and are prohibited from going straight across the intersection from `Lane 0`.
  - **`Lane 1` (Middle Lane):** Straight-through only, open to all vehicle classes (`bus`, `car`, `motorbike`).
  - **`Lane 2` (Leftmost Lane):** Protected left turn only, open to all vehicle classes (`bus`, `car`, `motorbike`).
- **SUMO Realization and Contingency Fallback:**
  1. *Standard XML Configuration (`netconvert`):* In `.edg.xml`, all 3 lanes permit `bus passenger motorcycle` so non-bus traffic can legally merge into `Lane 0` to turn right. In `.con.xml`, two connections depart `fromLane="0"`: the right-turn connection permits `allow="bus passenger motorcycle"`, while the straight connection restricts `allow="bus"`.
  2. *Verification & Contingency:* Because sublane strategic routing can stall cars/motorbikes on `Lane 0` if a SUMO version ignores connection-level `allow` upstream, automated verification checks non-bus through crossings and `Lane 0` stalls/teleports. If issues occur on another build, a contingency splits edge geometry across the last `55 m` or adjusts route assignment (noting reduced late-merge flexibility).

#### Mapping Table: Lane $\to$ Movement $\to$ Lane Group $\to$ Signal Phase (at node $u$)
| Approach | SUMO Lane Index | Lane Group ID $g$ (1..12) | Allowed Classes & Movements | Served Green Phase |
| :--- | :---: | :---: | :--- | :---: |
| **North (`N_in`)** | `Lane 0` (Right) | `N_0` (Bus/Right) | `bus`: Straight + Right (to West); `car, motorbike`: Right turn only | **P1** |
| **North (`N_in`)** | `Lane 1` (Middle) | `N_1` (Straight) | `bus, car, motorbike`: Straight (to South) | **P1** |
| **North (`N_in`)** | `Lane 2` (Left) | `N_2` (Left) | `bus, car, motorbike`: Protected left turn (to East) | **P2** |
| **South (`S_in`)** | `Lane 0` (Right) | `S_0` (Bus/Right) | `bus`: Straight + Right (to East); `car, motorbike`: Right turn only | **P1** |
| **South (`S_in`)** | `Lane 1` (Middle) | `S_1` (Straight) | `bus, car, motorbike`: Straight (to North) | **P1** |
| **South (`S_in`)** | `Lane 2` (Left) | `S_2` (Left) | `bus, car, motorbike`: Protected left turn (to West) | **P2** |
| **East (`E_in`)** | `Lane 0` (Right) | `E_0` (Bus/Right) | `bus`: Straight + Right (to North); `car, motorbike`: Right turn only | **P3** |
| **East (`E_in`)** | `Lane 1` (Middle) | `E_1` (Straight) | `bus, car, motorbike`: Straight (to West) | **P3** |
| **East (`E_in`)** | `Lane 2` (Left) | `E_2` (Left) | `bus, car, motorbike`: Protected left turn (to South) | **P4** |
| **West (`W_in`)** | `Lane 0` (Right) | `W_0` (Bus/Right) | `bus`: Straight + Right (to South); `car, motorbike`: Right turn only | **P3** |
| **West (`W_in`)** | `Lane 1` (Middle) | `W_1` (Straight) | `bus, car, motorbike`: Straight (to East) | **P3** |
| **West (`W_in`)** | `Lane 2` (Left) | `W_2` (Left) | `bus, car, motorbike`: Protected left turn (to North) | **P4** |

### 5.2. Mixed Vehicle Parameters and Sublane Model

#### Parameter Table for the 3 Vehicle Classes
| Parameter Group | Motorbike (`motorbike`) | Passenger Car (`car`) | Transit Bus (`bus`) | Provenance Tag & Calibration Plan |
| :--- | :---: | :---: | :---: | :--- |
| **PCU Factor ($\alpha^{\text{pcu}}_c$)** | `0.3` | `1.0` | Default `2.5` *(sweep: `2.0 – 3.0`)* | Motorbike `0.3` & car `1.0`: `[SOURCE: TCVN 4054:2005 standard PCU conversion table]`. Bus: TCVN 4054:2005 lists `2.0` (<25 seats, level/rolling) and `2.5` (mountain); urban large buses ($\ge 25$ seats) lack a verified citation, so `2.5` is set as default with sensitivity `[2.0 – 3.0]` `[ASSUMPTION: cross-check TCVN 4054:2005 & TCVN 13592:2022, then calibrate via Section 5.4]`. |
| **Mean Occupancy ($\text{occ}_c$)** | `1.4` *(sweep: `1.2 – 1.6`)* | `1.7` *(sweep: `1.3 – 2.2`)* | `20` *(sweep: `12 – 30`, empirical load rather than max capacity)* | `[ASSUMPTION: unsourced placeholder; calibrate via Section 5.4 field survey with sensitivity in Section 9.1]` |
| **Fleet Share (Count)** | `70%` | `25%` | `5%` | `[ASSUMPTION: calibrate via reference intersection classified counts in Section 5.4]` |
| **Footprint (Length $\times$ Width)** | `2.0 m × 0.8 m` | `4.5 m × 1.8 m` | `12.0 m × 2.5 m` | `[ASSUMPTION: initial vType dimensions for SUMO & Section 5.3 area occupancy; verify in Section 5.4]` |
| **Turn Proportions** | `20%` L, `60%` S, `20%` R | `20%` L, `60%` S, `20%` R | `20%` L, `60%` S, `20%` R *(route-configurable)* | `[ASSUMPTION: calibrate via directional turn counts in Section 5.4]` |
| **Speed Limit & Clearance** | $v_{\max} = 13.89\text{ m/s}$; Yellow `3 s`; All-red `2 s` | $v_{\max} = 13.89\text{ m/s}$; Yellow `3 s`; All-red `2 s` | $v_{\max} = 13.89\text{ m/s}$; Yellow `3 s`; All-red `2 s` | $v_{\max}$: `[ASSUMPTION: check posted corridor speed in Section 5.4]`; Yellow `3 s`, All-red `2 s`: `[ASSUMPTION: verify signal timing in Section 5.4]` |

- **Academic Caveat on Static PCU Constants:** As noted by the Vietnam Institute of Transport Science and Technology (2024), TCVN 4054:2005 PCU weights reflect rural/highway design conditions; at motorbike-dense signalized urban intersections, effective saturation equivalents depend on stop-line filtering and lateral packing. Accordingly:
  1. **Mandatory Sensitivity Analysis:** Sweep $\alpha^{\text{pcu}}_{\text{moto}} \in \{0.2, 0.3, 0.4\}$ and $\alpha^{\text{pcu}}_{\text{bus}} \in \{2.0, 2.5, 3.0\}$ to check whether controller/solver rankings shift.
  2. **Scope of PCU:** PCU factors apply **only inside state feature aggregation, QUBO / Queue-MPC scoring, and metrics**. SUMO itself microsimulates individual physical vehicle geometry and car-following/sublane physics without PCU multipliers.
- **Motorbike Filtering (`Sublane Model`):**
  - *Primary Mode (`Sublane ON`):* `--lateral-resolution 0.8` `[ASSUMPTION: matches 0.8 m motorbike width; sensitivity checked in Section 9.1]`, permitting multiple motorbikes side-by-side inside `3.5 m` lanes and gap filtering to the stop line.
  - *Control Ablation (`Sublane OFF`):* Single-file lane-centered flow quantifying changes in **saturation discharge $s_{u,g}$** and **wall-clock runtime**.

### 5.3. State Features in the $L_{\text{ROI}} = 55\text{ m}$ Observation Zone (12 Lane Groups, Camera-Compatible)
- **Information Isolation Rule:** Controllers may observe only vehicles within $L_{\text{ROI}} = 55\text{ m}$ upstream of the stop line `[ASSUMPTION: effective fixed-camera field of view; calibrate in Section 5.4]`. All final traffic metrics are measured **globally** across the entire SUMO network.
- **No Long-Term Individual ID Tracking (ID-Tracking Free):** To support Stage-B deployment (where motorbike occlusion fragments multi-object tracks), individual accumulated waiting histories are omitted in favor of stateless/short-window ROI features per lane group $g \in \{1..12\}$ at node $u$:
  1. **PCU Queue and Class Counts:** Slow/queued vehicles with speed $v < 1.5\text{ m/s}$ `[ASSUMPTION: queue speed threshold; sensitivity checked in Section 9.1]` inside `55 m`, recorded as $(n^{\text{moto}}_{u,g}, n^{\text{car}}_{u,g}, n^{\text{bus}}_{u,g})$ and $Q^{\text{pcu}}_{u,g} = \sum_{c} \alpha^{\text{pcu}}_c n^{(c)}_{u,g}$.
  2. **PCU Arrival Flow ($A^{\text{pcu}}_{u,g}$, PCU/s):** Summed PCU crossing the `55 m` upstream tripwire over sliding window $\Delta t$.
  3. **Plan-View Area Occupancy ($\tilde{O}^{\text{area}}_{u,g,z} \in [0, 1]$):** Splits the `55 m` lane into 3 segments $z \in \{\text{Near } (0\text{–}18\text{ m}), \text{Mid } (18\text{–}36\text{ m}), \text{Far } (36\text{–}55\text{ m})\}$ `[ASSUMPTION: uniform BEV segmentation]`. Rather than unweighted vehicle headcounts (which equate a `1.6 m²` motorbike with a `30 m²` bus), occupancy measures **summed plan-view vehicle area divided by segment road area**:
     $$\tilde{O}^{\text{area}}_{u,g,z} = \min\left(1, \; \frac{\sum_{i \in \text{Zone}(u,g,z)} L_i \cdot W_i}{L_z \cdot w_{\text{lane}}}\right)$$
     Similarly, inter-node link occupancy on $(u, v)$ is $O^{\text{area}}_{uv} \in [0, 1]$.
  4. **Bus-Specific Urgency Features:** Waiting bus count inside `55 m` ($n^{\text{bus\_wait}}_{u,g}$) and head bus waiting time ($W^{\text{bus\_head}}_{u,g}$ in seconds, `0` when no bus waits). *(See "Open Uncertainties" regarding ID-free dwell measurement in Stage B).*
  5. **Phase Red Duration ($t^{\text{red}}_{u,p}$, s) & Confidence Score ($c_{u,g} \in [0, 1]$):** $t^{\text{red}}_{u,p}$ comes directly from the signal controller; $c_{u,g} = 1.0$ when noiseless and attenuates under sensor degradation experiments.

### 5.4. Field Survey Calibration Protocol
Every `[ASSUMPTION]` item in Sections 5.1–5.3 must be replaced strictly after physical data collection (never relabeling assumed constants as survey measurements):
1. **Site Selection:** Choose a 4-leg signalized urban intersection in Vietnam with 2–3 lanes/approach and frequent transit bus service.
2. **Dual-Period Video Recording:** Capture elevated overhead/pedestrian-bridge video for at least `60 min` peak and `60 min` off-peak.
3. **Classified Volume, Turning & Occupancy Counts:** Tally `motorbike / car / bus` across left/through/right per signal cycle and sample average passengers per vehicle class.
4. **Signal Timing & Speed Audit:** Time actual green, yellow ($t_{\text{yellow}}$), and all-red ($t_{\text{all\_red}}$) intervals and verify posted $v_{\max}$.
5. **Empirical Saturation Flow & Urban PCU Regression:** Measure saturated green stop-line discharge counts by class, regress per-group saturation $s_{u,g}$ and empirical urban PCUs, update YAML values, and relabel tags to `[SOURCE: Field survey <date>]`.

---

## 6. Revised QUBO Mathematical Formulation (Signal Physics, Soft Bus Priority & 3-Lane Coupling)

### 6.1. Decision Variables, Multi-Slot Clamping, and $N_{\text{free}}$ Contraction
Consider intersections $u \in \mathcal{V}$, phases $p \in \{1, \dots, P\}$ ($P=4$), and horizon slots $k \in \{1, \dots, K\}$ of length $\Delta t = 5\text{ s}$ `[ASSUMPTION: sensitivity checked in Section 9.1]`, with binary decisions $x_{u,p,k} \in \{0, 1\}$.

At decision epoch $t$, the Safety Supervisor reports junction $u$'s state:
1. **Active Green in phase $p_{\text{curr}}$ with elapsed green $t_{\text{elapsed}}$:**
   - Past boundary: $x_{u, p_{\text{curr}}, 0} = 1$ and $x_{u, q \neq p_{\text{curr}}, 0} = 0$.
   - Remaining mandatory green: $t_{\text{rem}, u} = \max(0, \, t_{\text{min\_green}} - t_{\text{elapsed}})$.
   - Clamped leading slots: $m_u = \min\left(K, \, \left\lceil \frac{t_{\text{rem}, u}}{\Delta t} \right\rceil\right)$, fixing $x_{u, p_{\text{curr}}, k} = 1$ for $k \in \{1, \dots, m_u\}$.
2. **In Transition (`IN_TRANSITION`: `3 s` yellow or `2 s` all-red) toward $p_{\text{target}}$ with remaining time $t_{\text{trans\_rem}} \in (0, \tau_{\text{lost}}]$:**
   - Boundary: $x_{u, p_{\text{target}}, 0} = 1$.
   - Total committed lock duration before another switch becomes legal: $t_{\text{lock}, u} = t_{\text{trans\_rem}} + t_{\text{min\_green}}$.
   - Clamped leading slots: $m_u = \min\left(K, \, \left\lceil \frac{t_{\text{lock}, u}}{\Delta t} \right\rceil\right)$, fixing $x_{u, p_{\text{target}}, k} = 1$ for $k \in \{1, \dots, m_u\}$.

**Free-Variable Contraction ($N_{\text{free}}$):** With $t_{\text{min\_green}} = 10\text{ s}$, $\Delta t = 5\text{ s}$, $\tau_{\text{lost}} = 5\text{ s}$ `[ASSUMPTION]`:
- `GREEN_ELIGIBLE` ($t_{\text{elapsed}} \ge 10\text{ s}$): $m_u = 0 \implies$ all $K$ slots free.
- Newly switched green ($0 < t_{\text{elapsed}} < 10\text{ s}$): $m_u \in \{1, 2\}$ locked slots.
- `IN_TRANSITION` ($0 < t_{\text{trans\_rem}} \le 5\text{ s}$): $t_{\text{lock}, u} \in (10, 15]\text{ s} \implies m_u = 3$ locked leading slots!
Hence $K=4$ (v3) leaves only 1 free slot (4 variables) whenever $m_u = 3$. Raising standard horizon to **$K = 8$ slots (`40 s`)** guarantees at least $5$ free slots ($20$ free vars/node) even under worst-case locking, folding all $1 \dots m_u$ constants cleanly into $N_{\text{free}} = \sum_{u \in \mathcal{V}} P(K - m_u)$ variables.

### 6.2. Explicit Definition of $B_{u,p}$ (12 Lane Groups, Soft Bus Priority) & Slot-1 Effective Green in $H_{\text{benefit}}$

#### a) Lane-Group Saturation Flow $s^{\text{pcu}}_{u,g}$ and Expected Single-Slot Benefit $B_{u,p}$
Let $\mathcal{G}_{u,p} \subset \{1..12\}$ denote lane groups receiving green during phase $p$ at node $u$ (`P1`: `{N_0, N_1, S_0, S_1}`; `P2`: `{N_2, S_2}`; `P3`: `{E_0, E_1, W_0, W_1}`; `P4`: `{E_2, W_2}`).

- **Mixed-Flow Saturation Discharge ($s^{\text{pcu}}_{u,g}$, PCU/s):** Empirical per-group saturation depends on lane function (`Lane 1` straight, `Lane 2` left, `Lane 0` bus-straight + right), `sublane` mode, and fleet composition: $s^{\text{pcu}}_{u,g} = s_{0, g} \cdot \psi_{\text{mix}}(u, g)$ `[ASSUMPTION: calibrated against SUMO saturation runs with/without sublane and Section 5.4 field survey; typical reference ~0.45–0.60 PCU/s/lane]`.
- **Queue-Capped Single-Slot Physical Discharge ($d^{\text{pcu}}_{u,g}$, PCU):** In one full green slot $\Delta t$:
  $$d^{\text{pcu}}_{u,g} = \min\Big( Q^{\text{pcu}}_{u,g} + \Delta t \cdot A^{\text{pcu}}_{u,g}, \; \Delta t \cdot s^{\text{pcu}}_{u,g} \Big)$$
- **Passenger/PCU Soft Bus Priority Weights:** Let $w_c$ weight vehicle class $c \in \{\text{moto, car, bus}\}$. In **passenger-priority mode (default)**, $w_c = \text{occ}_c$ (`1.4`, `1.7`, `20` persons/veh `[ASSUMPTION: Section 5.2]`); in **PCU control mode**, $w_c = \alpha^{\text{pcu}}_c$. Average priority weight per PCU queued in group $g$ is:
  $$\bar{\omega}_{u,g} = \begin{cases} \dfrac{\sum_{c} w_c \, n^{\text{queue}}_{u,g,c}}{Q^{\text{pcu}}_{u,g}}, & \text{if } Q^{\text{pcu}}_{u,g} > 0, \\[8pt] \dfrac{\sum_{c} w_c \, \pi_c}{\sum_{c} \alpha^{\text{pcu}}_c \, \pi_c}, & \text{if } Q^{\text{pcu}}_{u,g} = 0 \text{ (baseline composition } \pi_c \text{)}. \end{cases}$$
  *(Arithmetic illustration: On `Lane 0`, 1 bus at `2.5 PCU` carrying `20` riders yields $20 / 2.5 = 8.0\text{ persons/PCU}$, which is $4.7\times$ a `1.0 PCU` car with `1.7` riders—granting soft priority without overriding extreme perpendicular person queues).*
- **Aggregation and Normalization of $B_{u,p}$:** Combines confidence $c_{u,g}$, anti-starvation red pressure, and head-bus waiting urgency:
  $$B^{\text{raw}}_{u,p} = \sum_{g \in \mathcal{G}_{u,p}} c_{u,g} \, \bar{\omega}_{u,g} \, d^{\text{pcu}}_{u,g} \left( 1 + \beta_{\text{red}} \frac{t^{\text{red}}_{u,p}}{T_{\text{ref}}} + \beta_{\text{bus}} \frac{W^{\text{bus\_head}}_{u,g}}{T_{\text{ref}}} \right)$$
  Dimensionless normalization by fixed scale $B_{\text{scale}} = 4 \cdot \Delta t \cdot s_{\max} \cdot \bar{\omega}_{\text{ref}}$ `[ASSUMPTION: shared constant across nodes; weights calibrated via E1]`:
  $$B_{u,p} = \frac{B^{\text{raw}}_{u,p}}{B_{\text{scale}}}$$
  *Approximation caveat:* Uses smoothed arrival rate $A^{\text{pcu}}_{u,g}$ and assumes uniform class density $\bar{\omega}_{u,g}$ within the `55 m` ROI.

#### b) Slot-1 Effective Green Fraction and $H_{\text{benefit}}$
Define transition loss factor $\gamma_{\text{lost}} = \min\left(1, \frac{\tau_{\text{lost}}}{\Delta t}\right)$ (`5 s / 5 s = 1.0` `[ASSUMPTION]`).
To fix v3's slot-1 overcounting during `IN_TRANSITION`, define **slot-1 effective green when keeping boundary phase**:

$$g^{(1)}_{\text{keep}, u} = \begin{cases} 1, & \text{if node } u \text{ is actively green } (\text{GREEN\_LOCKED / GREEN\_ELIGIBLE}), \\[6pt] \dfrac{\max(0, \, \Delta t - t_{\text{trans\_rem}, u})}{\Delta t}, & \text{if node } u \text{ is in } \text{IN\_TRANSITION}. \end{cases}$$

With discount factor $\rho = 0.85$ `[ASSUMPTION: sweep {0.7, 0.85, 1.0} in Section 9.2]`:

$$H_{\text{benefit}} = - \sum_{u \in \mathcal{V}} \sum_{p=1}^{P} B_{u,p} \Big[ g^{(1)}_{\text{keep}, u} \, x_{u,p,0} + (1 - \gamma_{\text{lost}})(1 - x_{u,p,0}) \Big] x_{u,p,1} - \sum_{u \in \mathcal{V}} \sum_{k=2}^{K} \sum_{p=1}^{P} \rho^{k-1} B_{u,p} \Big[ (1 - \gamma_{\text{lost}}) x_{u,p,k} + \gamma_{\text{lost}} \, x_{u,p,k-1} x_{u,p,k} \Big]$$

### 6.3. Saturation Queue Depletion ($H_{\text{depletion}}$ – Kinetic Sign Fixed)
Suppose phase $p$ stays continuously green from the horizon start across $(k-1)$ slots ($k \ge 2$). Residual PCU queue before slot $k$ is:

$$Q^{\text{rem}}_{u,g,k} = \max\Big( 0, \; Q^{\text{pcu}}_{u,g} + (k-1)\Delta t \cdot A^{\text{pcu}}_{u,g} - (k-1)\Delta t \cdot s^{\text{pcu}}_{u,g} \Big)$$

When arrivals are below saturation ($A^{\text{pcu}}_{u,g} < s^{\text{pcu}}_{u,g}$), $Q^{\text{rem}}_{u,g,k}$ decreases monotonically toward `0`, capping slot-$k$ physical discharge to:

$$d^{\text{rem}}_{u,g,k} = \min\Big( Q^{\text{rem}}_{u,g,k} + \Delta t \cdot A^{\text{pcu}}_{u,g}, \; \Delta t \cdot s^{\text{pcu}}_{u,g} \Big) \le d^{\text{pcu}}_{u,g}$$

The over-credited benefit in $H_{\text{benefit}}$ at slot $k$ is penalized via pairwise consecutive-green coupling:

$$D_{u,p,k} = \frac{\eta_{\text{dep}} \, \rho^{k-1}}{B_{\text{scale}}} \sum_{g \in \mathcal{G}_{u,p}} c_{u,g} \, \bar{\omega}_{u,g} \left( 1 + \beta_{\text{red}} \frac{t^{\text{red}}_{u,p}}{T_{\text{ref}}} + \beta_{\text{bus}} \frac{W^{\text{bus\_head}}_{u,g}}{T_{\text{ref}}} \right) \max\Big( 0, \; d^{\text{pcu}}_{u,g} - d^{\text{rem}}_{u,g,k} \Big)$$

$$H_{\text{depletion}} = \sum_{u \in \mathcal{V}} \sum_{k=2}^{K} \sum_{p=1}^{P} D_{u,p,k} \, x_{u,p,k-1} x_{u,p,k}$$

- **Algebraic check:** While queues remain saturated ($Q^{\text{rem}}_{u,g,k} + \Delta t A^{\text{pcu}}_{u,g} \ge \Delta t s^{\text{pcu}}_{u,g}$), $d^{\text{rem}}_{u,g,k} = d^{\text{pcu}}_{u,g} \implies D_{u,p,k} = 0$ (no penalty). As queues deplete toward `0`, $d^{\text{rem}}_{u,g,k}$ shrinks to arrival rate $\Delta t A^{\text{pcu}}_{u,g}$ and $D_{u,p,k}$ maximizes to cancel phantom green benefit.
- **Approximation caveat:** Pairwise QUBO without ancillas assumes continuous green from horizon start; correlation against exact step-by-step `Queue-MPC` is audited in E1 (and HUBO/ancilla alternatives are recorded under *"Unapplied Proposals"*).

### 6.4. Non-Lost-Time Phase Switching Penalty ($H_{\text{switch}}$)
Since yellow/all-red lost time ($\tau_{\text{lost}}$) is already accounted via $\gamma_{\text{lost}}$ inside $H_{\text{benefit}}$, we default $C_{u,pq} = 0$ (`[ASSUMPTION: avoid double-counting lost time; test C_{u,pq} > 0 in ablation]`):

$$H_{\text{switch}} = \sum_{u \in \mathcal{V}} \sum_{p=1}^{P} \sum_{q=1}^{P} C_{u,pq} \, x_{u,p,0} x_{u,q,1} + \sum_{u \in \mathcal{V}} \sum_{k=2}^{K} \sum_{p=1}^{P} \sum_{q=1}^{P} C_{u,pq} \, x_{u,p,k-1} x_{u,q,k}$$

### 6.5. Inter-Intersection Coupling Under 3-Lane Layout & $(L_{\text{link}}, K)$ Selection ($H_{\text{coupling}}$)

#### a) Travel-Delay Table $\tau_{uv}$ and Configuration Choice
At free-flow speed $v_{\text{free}} = 13.89\text{ m/s}$ `[ASSUMPTION: Section 5.2]` and $\Delta t = 5\text{ s}$, one slot covers $69.45\text{ m}$, giving $\tau_{uv} = \left\lceil \frac{L_{\text{link}}}{v_{\text{free}} \cdot \Delta t} \right\rceil$:

| Link Length $L_{\text{link}}$ | $\tau_{uv}$ (slots) | Green-Wave Pairs $(K - \tau_{uv})$ at $K=4$ | Pairs at $K=6$ | Pairs at $K=8$ | Activity of $H_{\text{coupling}}$ |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `100 m – 120 m` | **$2$ slots** | 2 | 4 | **$6$** | Strong at $K=8$ (3–6 active pairs remain even after clamping 2–3 leading slots). |
| `140 m – 200 m` | **$3$ slots** | 1 (mostly dead) | 3 | **$5$** | Vanishes at $K=4$; well-coupled at $K=8$. |
| `250 m` | **$4$ slots** | 0 (zero) | 2 | **$4$** | Completely zeroed at $K=4$; sparse pairs survive after clamping. |

$\Rightarrow$ **Baseline Tier 2–3 Configuration:** Select $K=8$ slots, supporting both $L_{\text{link}} = 200\text{ m}$ ($\tau_{uv} = 3$) and congested urban short-block $L_{\text{link}} = 120\text{ m}$ ($\tau_{uv} = 2$), logging `nnz_coupling_free` per QUBO instance.

#### b) 3-Lane Upstream/Downstream Flow Mapping ($\Phi(u,p), f_{u, m \to (u,v)}, r_{(u,v) \to (v, m')}$)
For directed link $(u, v) \in \mathcal{E}$ where $v$ lies **South** of $u$ (carrying `S_out` of $u$ into `N_in` of $v$):
1. **Upstream Feed into $(u, v)$:** Three movements contribute from 3 phases at $u$:
   - *Phase `P1` (`N_in` through to South):* Straight group `N_1` plus bus through portion on priority `N_0`:
     $$f_{u, \text{P1} \to (u,v)} = d^{\text{pcu}}_{u, \text{N\_1}} + \theta^{\text{bus\_straight}}_{u, \text{N\_0}} \, d^{\text{pcu}}_{u, \text{N\_0}}$$
   - *Phase `P3` (`W_in` right turn onto `S_out`):* Right-turning flow on `W_0`:
     $$f_{u, \text{P3} \to (u,v)} = \left(1 - \theta^{\text{bus\_straight}}_{u, \text{W\_0}}\right) d^{\text{pcu}}_{u, \text{W\_0}}$$
   - *Phase `P4` (`E_in` protected left turn onto `S_out`):* Left-turn group `E_2`:
     $$f_{u, \text{P4} \to (u,v)} = d^{\text{pcu}}_{u, \text{E\_2}}$$
   - *Phase `P2`:* $f_{u, \text{P2} \to (u,v)} = 0$. *(Symmetric for N/E/W exits).*
2. **Downstream Distribution at $v$ (`N_in` of $v$):** Split by $r_{\text{left}}, r_{\text{straight}}, r_{\text{right}}$ (`20%, 60%, 20%` `[ASSUMPTION: Section 5.2]`):
   - Groups `N_0` (bus through + all right turns) and `N_1` (all straight) share **`P1`** at $v$: $R^{\text{out}}_{uv, \text{P1}} = r_{\text{straight}} + r_{\text{right}} = 0.80$.
   - Group `N_2` (left turn) maps to **`P2`**: $R^{\text{out}}_{uv, \text{P2}} = r_{\text{left}} = 0.20$; $R^{\text{out}}_{uv, \text{P3}} = R^{\text{out}}_{uv, \text{P4}} = 0$.

Defining normalized $F^{\text{in}}_{uv, p} = \frac{f_{u, p \to (u,v)}}{4 \Delta t s_{\max}}$ and $W^{\text{wave}}_{uv, pq} = F^{\text{in}}_{uv, p} \cdot R^{\text{out}}_{uv, q}$:

$$H_{\text{coupling}} = - \eta_{\text{wave}} \sum_{(u,v) \in \mathcal{E}} \sum_{k=1}^{K - \tau_{uv}} \sum_{p=1}^{P} \sum_{q=1}^{P} \rho^{k + \tau_{uv} - 1} W^{\text{wave}}_{uv, pq} \, x_{u,p,k} x_{v,q,k+\tau_{uv}} + \eta_{\text{spill}} \sum_{(u,v) \in \mathcal{E}} \mathbb{I}\!\left(O^{\text{area}}_{uv} > \theta_{\text{crit}}\right) \sum_{k=1}^{K} \sum_{p=1}^{P} F^{\text{in}}_{uv, p} \, x_{u,p,k} \left(1 - \sum_{q=1}^{P} R^{\text{out}}_{uv, q} \, x_{v,q,k}\right)$$

### 6.6. One-Hot Slot Penalty and Total Objective
Over unclamped slots $k \in \{m_u + 1, \dots, K\}$:

$$H_{\text{onehot}} = \sum_{u \in \mathcal{V}} \sum_{k = m_u + 1}^{K} \lambda_{u,k} \left( \sum_{p=1}^{P} x_{u,p,k} - 1 \right)^2$$

$$H_{\text{total}}(\mathbf{x}) = H_{\text{benefit}} + H_{\text{depletion}} + H_{\text{switch}} + H_{\text{coupling}} + H_{\text{onehot}}$$

Penalty $\lambda_{u,k}$ is set per slot-node pair to $\kappa_{\text{pen}} = 1.5$ `[ASSUMPTION]` times the worst-case incident weight sum at $(u, k)$ for unconstrained solvers, and $\lambda_{u,k} \equiv 0$ for constraint-preserving Swap-Move Tabu / Swap-SA.

---

## 7. Accurate Taxonomy of QUBO/Ising Solvers and Non-QUBO Baselines

### 7.1. QUBO/Ising Solvers and Integer Quantization Bound for `CP-SAT` / `HiGHS`

| Code | Solver | Computational Taxonomy | Evaluation Mode | Role in Benchmark |
| :--- | :--- | :--- | :--- | :--- |
| **S0-Enum** | **Vectorized Exact Enumeration** | Classical vectorized brute force over $P^{K_{\text{free}}}$ | **Real-Time & Offline** (Tier 0–1) | Global optimum $E_0$ reference on Tier 0–1. |
| **S0-MIP** | **Exact Mathematical Programming** (`OR-Tools CP-SAT` / `HiGHS` MILP) | Classical branch-and-cut with exact linearization | **Real-Time (capped) & Offline** (Tier 1–3) | Exact global optimum reference & scaling breakdown benchmark. |
| **S1-SA / Tabu** | **Simulated Annealing & Tabu Search** | Classical thermal Metropolis & memory-guided swap/flip search | **Real-Time & Offline** (Tier 1–3) | High-speed classical metaheuristics & proposed `FP-SW-Tabu`. |
| **S2-SQA** | **Simulated Quantum Annealing (PIMC)** | **Quantum-inspired classical algorithm:** path-integral Monte Carlo across Trotter slices | **Real-Time & Offline** (Tier 1–3) | Benchmarks quantum tunneling emulation vs. thermal `SA` and Swap `Tabu`. |
| **S3-SB** | **Simulated Bifurcation (`bSB` / `dSB`)** | **Quantum-inspired classical oscillator dynamics:** symplectic Hamiltonian integration | **Real-Time & Offline** (Tier 1–3) | Matrix-parallel continuous-spin baseline. |
| **S4-QAOA** | **Simulated QAOA (Offline)** | **Classical statevector simulation of variational quantum circuit** ($2^{N_{\text{free}}}$) | **Offline only on Tier 1 ($K=5, N_{\text{free}} \le 20$)** | Depth-$p$ approximation-ratio analysis; excluded from live loop. |

#### Integer Scaling Error Bound for `CP-SAT` / `HiGHS` (Part D5)
Quantizing $Q \in \mathbb{R}^{N_{\text{free}} \times N_{\text{free}}}$ with scale factor $M_{\text{scale}}$ (`Q_int = round(M_scale * Q)`) satisfies per-entry rounding error $\le \frac{1}{2 M_{\text{scale}}}$. Across $m_{\text{nnz}}$ nonzero entries, energy discrepancy is tightly bounded by:
$$\big| H(\mathbf{x}) - \hat{H}(\mathbf{x}) \big| \le \frac{m_{\text{nnz}}}{2 M_{\text{scale}}}$$
Every returned solution is always re-evaluated against the original unscaled objective $Q$.

### 7.2. Non-QUBO Traffic Signal Baselines
1. **C0 – Fixed-Time** & **C1 – SUMO Actuated Control (Gap-out)**.
2. **C2 – Max-Pressure (Varaiya, 2013):** Myopic $K=1$ pressure across the 12 lane groups using identical passenger/PCU weights and safety constraints.
3. **C3 – Analytic Queue-MPC (`Queue-MPC`, Non-QUBO):** Same `55 m` ROI, weights, and horizon $K=8$, updating exact piecewise queues $Q_{g, k+1} = \max(0, Q_{g, k} + \Delta t A_g - g_{\text{eff}, k} \Delta t s_g)$ directly without quadratic approximation.

---

## 8. Multi-Slot Clamping Synchronization and Safety Supervisor

`Safety Supervisor` runs an independent `1 Hz` FSM per intersection with states `GREEN_LOCKED` ($t_{\text{elapsed}} < 10\text{ s}$ `[ASSUMPTION]`), `GREEN_ELIGIBLE` ($10\text{ s} \le t_{\text{elapsed}} < 60\text{ s}$ `[ASSUMPTION]`), and `IN_TRANSITION` (`3 s` yellow + `2 s` all-red `[ASSUMPTION]`). It overrides controller requests only on invalid actions, `max_green = 60 s` / `max_red = 90 s` starvation limits, or malformed telemetry.

---

## 9. Experimental Design: Model vs. Solver Decoupling, Ablation & Statistics

### 9.1. Timing Protocol, Equal-Budget Calibration & Instance Provenance
1. **Timing Separation (Part D1):** Report pure `solve_time_ms` separately from `end_to_end_time_ms` on fixed hardware using `time.perf_counter()`, evaluating budgets `10, 25, 50, 100 ms` `[ASSUMPTION]`.
2. **Disjoint Hyperparameter Calibration (`Calibration Set` vs. `Test Set`, Part D2):** Tune solver hyperparameters on a held-out calibration set using equal tuning budgets before freezing parameters for test benchmarking.
3. **Stratified Snapshot Provenance & Tier 3 Structural Validation (Part D3):** Collect snapshots evenly across multiple driving controllers (`Fixed-Time`, `Max-Pressure`, exploratory sampling) with metadata `(driving_controller, scenario_id, sim_time_s, seed, N, N_free, nnz_coupling_free)`.

### 9.2. Core Experiments (`E1 / TN1`, `E2 / TN2`, `E3 / TN3`)
- **Surrogate & Ablation Verification:** Verify rank correlation against exact queue dynamics (`Queue-MPC`), lost-time subtraction, depletion sign, and 3-lane coupling.
- **Offline Solver Scaling (`TN2`):** Compare 4 Tabu variants (`Tabu-BitFlip`, `Tabu-BitFlip-Warm`, `Tabu-Swap-Cold`/`Greedy`, `FP12-SW-Tabu`) against `SA`, `SA-Warm`, `FP-Swap-SA`, `SQA`, `dSB`, `bSB`, and `Exact-HiGHS` across Tiers 1–3 (`25 ms` budget + unbounded equal-work `D2` calibrated sweep).
- **Closed-Loop SUMO & Fixed-Point Hardware Quantization (`TN1`, `TN3`):** Run closed-loop comparisons across `SC1–SC5` and sweep bit-widths `6..16 bit` + `float64` alongside sparse ELLPACK `.mem` testvector generation.

### 9.3. Statistical Standards (Holm Families & Person/Bus Metrics)
- Report means, bootstrap **95% CIs**, and blocked paired two-sided **Wilcoxon tests with Holm–Bonferroni correction** grouped strictly by hypothesis family (Family A: `FP12-SW-Tabu` vs. closed-loop baselines; Family B: pairwise solver benchmarks; Family C: formulation ablations).
- Track vehicle-class wait (`car`, `motorbike`, `bus`), bus wait (`bus_wait_mean_s`, `bus_wait_gt_60`), person-weighted waiting (`wait_person_mean_s`), throughput, emergency braking, and teleports.

---

## 10. Minimal Source Structure of the Benchmark Testbed

The finalized codebase structure implements this plan via standalone `tabu_fpga_core/` + SUMO harness `src/` + `exp_tn1_traffic.py`, `exp_tn2_solvers_ablation.py`, `exp_tn3_bitwidth_fpga.py`, `calibrate_tn2_solvers.py`, and `analyze_and_plot.py` (see [README.md](../README.md) for the exact implemented directory tree).

---

## 11. Feasible Execution Roadmap and Risk Control

1. **Stage 1:** Generate 3-lane bus-priority networks (`single`, `grid2x2`, `L120`, `single_2ph`), validate `0` phase conflicts, and baseline `Fixed-Time` / `Actuated` / `Max-Pressure`.
2. **Stage 2:** Verify `tabu_fpga_core/` algebra (`dE = G_b - G_a`), register bit-width bounds, and `Queue-MPC` fidelity.
3. **Stage 3 (`TN1`):** Run closed-loop multi-seed benchmarks across `SC1–SC5`.
4. **Stage 4 (`TN2` + `D2`):** Run solver scaling & ablation benchmarks with disjoint held-out calibration.
5. **Stage 5 (`TN3`):** Run `6..16-bit` quantization sweep and export bit-exact ELLPACK `.mem` testvectors.
6. **Stage 6:** Statistical reporting, publication figures, and documentation handoff for RTL HLS/Verilog synthesis.

---

## Appendix A. `TrafficStateMessage` Specification (12 Lane Groups & Bus Features)

```json
{
  "timestamp_s": 425.0,
  "source": "sumo_roi_55m_sublane_on",
  "observation_delay_ms": 0.0,
  "intersections": {
    "J00": {
      "signal_mode": "IN_TRANSITION",
      "active_or_prev_phase": 1,
      "target_phase": 3,
      "remaining_transition_s": 2.0,
      "elapsed_green_s": 0.0,
      "min_green_s": 10.0,
      "phase_red_elapsed_s": {"1": 2.0, "2": 35.0, "3": 42.0, "4": 55.0},
      "lane_groups": {
        "N_0": {"role": "bus_straight_and_all_right", "queue_pcu": 4.1, "raw_queue": {"moto": 2, "car": 1, "bus": 1}, "arrivals_pcu_s": 0.22, "area_occ_zones": [0.78, 0.35, 0.00], "bus_waiting_count": 1, "bus_head_wait_s": 18.0, "bus_straight_share": 0.61, "confidence": 1.0},
        "N_1": {"role": "all_straight",               "queue_pcu": 3.2, "raw_queue": {"moto": 4, "car": 2, "bus": 0}, "arrivals_pcu_s": 0.30, "area_occ_zones": [0.52, 0.20, 0.00], "bus_waiting_count": 0, "bus_head_wait_s": 0.0,  "bus_straight_share": 0.00, "confidence": 1.0},
        "N_2": {"role": "all_left",                   "queue_pcu": 2.6, "raw_queue": {"moto": 2, "car": 2, "bus": 0}, "arrivals_pcu_s": 0.12, "area_occ_zones": [0.44, 0.15, 0.00], "bus_waiting_count": 0, "bus_head_wait_s": 0.0,  "bus_straight_share": 0.00, "confidence": 1.0},
        "S_0": {"role": "bus_straight_and_all_right", "queue_pcu": 1.6, "raw_queue": {"moto": 2, "car": 1, "bus": 0}, "arrivals_pcu_s": 0.15, "area_occ_zones": [0.25, 0.00, 0.00], "bus_waiting_count": 0, "bus_head_wait_s": 0.0,  "bus_straight_share": 0.00, "confidence": 1.0},
        "S_1": {"role": "all_straight",               "queue_pcu": 2.9, "raw_queue": {"moto": 3, "car": 2, "bus": 0}, "arrivals_pcu_s": 0.25, "area_occ_zones": [0.48, 0.18, 0.00], "bus_waiting_count": 0, "bus_head_wait_s": 0.0,  "bus_straight_share": 0.00, "confidence": 1.0},
        "S_2": {"role": "all_left",                   "queue_pcu": 1.9, "raw_queue": {"moto": 3, "car": 1, "bus": 0}, "arrivals_pcu_s": 0.10, "area_occ_zones": [0.31, 0.05, 0.00], "bus_waiting_count": 0, "bus_head_wait_s": 0.0,  "bus_straight_share": 0.00, "confidence": 1.0},
        "E_0": {"role": "bus_straight_and_all_right", "queue_pcu": 6.4, "raw_queue": {"moto": 3, "car": 0, "bus": 2}, "arrivals_pcu_s": 0.45, "area_occ_zones": [0.92, 0.81, 0.20], "bus_waiting_count": 2, "bus_head_wait_s": 41.0, "bus_straight_share": 0.78, "confidence": 1.0},
        "E_1": {"role": "all_straight",               "queue_pcu": 8.1, "raw_queue": {"moto": 12,"car": 2, "bus": 1}, "arrivals_pcu_s": 0.58, "area_occ_zones": [0.89, 0.74, 0.42], "bus_waiting_count": 1, "bus_head_wait_s": 36.0, "bus_straight_share": 0.00, "confidence": 1.0},
        "E_2": {"role": "all_left",                   "queue_pcu": 3.5, "raw_queue": {"moto": 5, "car": 2, "bus": 0}, "arrivals_pcu_s": 0.18, "area_occ_zones": [0.58, 0.22, 0.00], "bus_waiting_count": 0, "bus_head_wait_s": 0.0,  "bus_straight_share": 0.00, "confidence": 1.0},
        "W_0": {"role": "bus_straight_and_all_right", "queue_pcu": 3.8, "raw_queue": {"moto": 1, "car": 1, "bus": 1}, "arrivals_pcu_s": 0.30, "area_occ_zones": [0.68, 0.25, 0.00], "bus_waiting_count": 1, "bus_head_wait_s": 29.0, "bus_straight_share": 0.66, "confidence": 1.0},
        "W_1": {"role": "all_straight",               "queue_pcu": 7.2, "raw_queue": {"moto": 9, "car": 2, "bus": 1}, "arrivals_pcu_s": 0.50, "area_occ_zones": [0.85, 0.65, 0.30], "bus_waiting_count": 1, "bus_head_wait_s": 22.0, "bus_straight_share": 0.00, "confidence": 1.0},
        "W_2": {"role": "all_left",                   "queue_pcu": 2.8, "raw_queue": {"moto": 6, "car": 1, "bus": 0}, "arrivals_pcu_s": 0.14, "area_occ_zones": [0.46, 0.12, 0.00], "bus_waiting_count": 0, "bus_head_wait_s": 0.0,  "bus_straight_share": 0.00, "confidence": 1.0}
      }
    }
  },
  "link_area_occupancies": {
    "J00_to_J01": 0.83,
    "J01_to_J00": 0.31
  }
}
```

---

## Appendix B. Closed-Loop Benchmark & Offline Instance Export Pseudocode

```python
sim_ctx = init_sumo_and_fsm(params, network_name, scenario_id, seed)

for t_s in range(0, params.sim_duration_s):
    if t_s % params.decision_interval_s == 0:
        # 1. Extract 12-lane-group state within 55 m ROI (isolated from global metrics)
        state_msg = extract_roi_state(sim_ctx, params)

        # 2. Invoke selected controller (fixed | actuated | max_pressure | queue_mpc | rhc_qubo)
        if controller_name == "rhc_qubo":
            t0 = perf_counter()
            qubo_data = build_clamped_qubo(state_msg, params)   # Lock m_u slots, build Q on N_free vars
            if dump_instances_dir is not None:
                save_qubo_npz(dump_instances_dir, t_s, qubo_data)

            sol = run_ising_solver(qubo_data, solver_name, budget_ms=params.budget_ms)
            target_phases = decode_first_slot_action(sol.bits, qubo_data)
            e2e_ms = (perf_counter() - t0) * 1000.0
            log_step_solver_stats(t_s, qubo_data.n_free, qubo_data.nnz_coupling_free, sol.solve_ms, e2e_ms)
        else:
            target_phases = compute_baseline_action(controller_name, state_msg, params)

        # 3. Forward target phase requests to Safety FSM (min_green, max_green, conflict checks)
        submit_phase_requests(sim_ctx.fsm, target_phases)

    # 4. 1 Hz tick: auto-insert yellow (3 s) -> all-red (2 s) and step SUMO by 1 s
    apply_fsm_tick_1s(sim_ctx)
    traci.simulationStep()
    update_global_metrics_1s(sim_ctx, warmup_s=params.warmup_s)

save_run_summary_csv(sim_ctx, output_dir="results/")
```

---

## Unapplied Proposals

*(Recorded separately for strict scope isolation rather than modifying core v4.0 equations):*

1. **Exact Mid-Horizon Depletion via Cubic HUBO or Ancilla Variables:**
   - *Higher-order HUBO + Rosenberg quadratization:* Triple products $x_{u,p,k-2} x_{u,p,k-1} x_{u,p,k}$ detect consecutive green runs beginning mid-horizon via ancilla $y_{u,p,k} = x_{u,p,k-2} x_{u,p,k-1}$ penalized by $M$, at the cost of extra free variables and poor matrix conditioning.
   - *Ancilla cumulative counter:* Binary indicator $z_{u,p,k} \in \{0, 1\}$ marking when cumulative green $\sum_{t=1}^k x_{u,p,t}$ exhausts $Q_{u,p}$.
2. **Transition Lost-Time Adjustment Inside $H_{\text{coupling}}$:** When $\gamma_{\text{lost}} = 1$, newly switched slot $k$ ($x_{u,p,k-1} = 0, x_{u,p,k} = 1$) delays platoon release until slot $k+1$, requiring a 4-way product or boundary-adjusted offset $\tau_{uv}$.
3. **Separating Near-Intersection `busStop` Dwell Time:** If mid-block stops are enabled inside the `55 m` segment of `Lane 0`, boarding dwell at $v = 0$ would need subtraction from `bus_head_wait_s` and stop-line queues.
4. **Early Right-Turn Lane-Change Solid Marking Before `55 m`:** Field layouts with `20–30 m` solid vs. dashed `Lane 0` lane lines could be modeled explicitly if local surveys require split lane segments.

---

## Open Uncertainties

*(Explicitly listed points requiring field verification or external specification checks):*

1. **Exact Pair of Priority Tiers (Part A3):** Sections 3 and 11 mark **Tier 1** and **Tier 2 (`Grid 2×2`)**; update labels if `(Tier 0, Tier 1)` or additional Tier 2 variants are prioritized.
2. **SUMO Build Compatibility Between `connection allow="bus"` and `sublane`:** Behavior under `--lateral-resolution` on older SUMO versions may vary (`Eclipse SUMO 1.28.0` passes `tests/verify_lane_policy.py` with 0 conflicts).
3. **Official Vietnamese PCU for Urban Buses ($\ge 25$ Seats):** Requires direct inspection of full TCVN 4054:2005 and TCVN 13592:2022 standards beyond the `2.0–2.5` reference range.
4. **ID-Tracking-Free Stage-B Camera Measurement of `bus_head_wait_s` & `bus_straight_share`:** Without local object IDs, dwell timer reset between back-to-back buses and pre-intersection bus route turning share require stop-zone occupancy heuristics or route-number recognition.
5. **Host RAM Limits for Offline Statevector `S4-QAOA`:** Standard $K=8$ ($N_{\text{free}} = 28\text{–}32$ qubits) exceeds typical PC statevector RAM, motivating the $K=5$ ($N_{\text{free}} \le 20$) sub-benchmark for offline QAOA studies.
