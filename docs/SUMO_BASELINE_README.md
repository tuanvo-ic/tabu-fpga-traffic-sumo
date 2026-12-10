# TRAFFIC COMPARE QUBO — SUMO Baseline Modeling Guide

Reproducible SUMO model establishing the **baseline dataset** for comparing signal controllers under Vietnamese mixed-traffic conditions.

> **Scope Note (Baseline Stage Reference):** This guide documents the original baseline network, signal FSM, demand scenarios, baseline controllers, ROI state extraction, and evaluation metrics before adding the QUBO-Tabu controller.
> In this workspace:
> - Validated SUMO version: `Eclipse SUMO sumo 1.28.0`
> - Validated Python version: `Python 3.13.15` (requires `3.10+`)
> - `python` may not be in `PATH`; use `py` and ensure `SUMO_HOME` is configured (e.g., `D:\SUMO`).

---

## 1. Project Layout

```text
TRAFFIC COMPARE QUBO/
├── config/params.yaml          # Single source of truth for all traffic parameters
├── networks/
│   ├── generate_network.py     # Generates node/edge/connection/net/TLS/detector files
│   └── out/<network>/          # net.xml, meta.json, tls_meta.json, ...
├── traffic/
│   ├── generate_traffic.py     # Seed-reproducible discrete demand generator
│   ├── vehicle_types.xml       # 3 vTypes: car, motorbike, bus
│   └── out/                    # Route .rou.xml and demand .json files
├── src/
│   ├── signal_fsm.py           # request_phase + safety FSM + actuated reader
│   ├── controllers.py          # fixed-time, actuated, and decide(state) hook
│   ├── state_extractor.py      # 55 m ROI extractor, JSONL schema, e2 comparison
│   ├── metrics.py              # Global & per-node / per-vehicle-type metrics
│   └── config.py               # YAML loader, SUMO paths, PCU & person weights
├── tests/
│   ├── verify_lane_policy.py   # Verifies Lane 0 prohibits non-bus straight traffic
│   ├── verify_state_mapping.py # Cross-checks JSONL state against tls_meta.json
│   ├── check_reproducibility.py
│   └── compare_sublane.py
├── results/                    # runs.csv, state/, tripinfo/, logs/, ...
├── run_sim.py                  # Runs a single simulation experiment
├── run_batch.py                # Runs scenario × seed × controller batch matrix
├── run_gui.cmd                 # Opens SUMO-GUI
├── requirements.txt
└── README.md
```

---

## 2. Environment Setup & Checks

```powershell
# Verify SUMO binaries
& "$env:SUMO_HOME\bin\sumo.exe" --version
& "$env:SUMO_HOME\bin\netconvert.exe" --version

# If SUMO_HOME is unset:
setx SUMO_HOME "D:\SUMO"

# Python and packages
py --version
py -m pip install -r requirements.txt
```

Scripts automatically prepend `%SUMO_HOME%\tools` to `sys.path` to import `traci` and `sumolib`; no separate `traci` installation is required.

---

## 3. Quick Start

```powershell
# Generate default networks + 120 m spillback variants + 2-phase formula-check variant
py networks\generate_network.py --all

# Headless single run
py run_sim.py --topology single --scenario SC1 --seed 42 --controller fixed

# SUMO-GUI run
py run_sim.py --topology grid2x2 --scenario SC3 --seed 42 --controller actuated --gui

# Or launch run_gui.cmd
```

`--use-sublane` / `--no-sublane` enables or disables the lateral sublane model. The default comes from `config/params.yaml -> sublane.enabled_default` (enabled at `0.8 m` lateral resolution).

---

## 4. Networks and Lane Policy

### 4.1 Generated Networks

`generate_network.py` produces:

| Name | Description |
|---|---|
| `single` | Isolated intersection, 4 approaches, 200 m links |
| `grid2x2` | 2 × 2 intersections, 200 m links |
| `grid2x2_L120` | 2 × 2 intersections, 120 m links (`SC5`) |
| `single_L120` | Isolated intersection, 120 m links (`SC5`) |
| `single_2ph` | Isolated intersection, 2 phases, straight-only (formula verification) |

- Right-hand driving rules; **Lane 0 is SUMO's rightmost lane**.
- Free-flow speed limit: `13.89 m/s` (`50 km/h`).
- Boundary approaches connect cleanly to entry/exit endpoints with zero orphan lanes.
- Each 4-phase approach has 3 lanes, `3.5 m` wide each.
- Interior junctions are `traffic_light`; perimeter stubs are `priority`.
- Post-generation validation reports `orphan_problems=0` and `conflict_violations=0`.

### 4.2 Lane $\to$ Movement $\to$ Phase Mapping

For 4-phase intersections:

| Lane | Allowed Movements | Green Phase |
|---|---|---|
| 0 | Right turn for car/motorbike/bus **and** straight-through for **bus only** | P1 (N/S) or P3 (E/W) |
| 1 | Straight-through for all vehicle classes | P1 (N/S) or P3 (E/W) |
| 2 | Protected left turn for all vehicle classes | P2 (N/S) or P4 (E/W) |

Complete tables are exported to `networks/out/<network>/lane_movements.csv`; link-index-to-phase mappings are stored in `tls_meta.json`. Example (`single`):

```text
J00_N_in  lane0: right(P1_NS_THROUGH_RIGHT, passenger bus motorcycle)
                 + straight(P1_NS_THROUGH_RIGHT, bus)
          lane1: straight(P1_NS_THROUGH_RIGHT, passenger bus motorcycle)
          lane2: left(P2_NS_LEFT_PROTECTED, passenger bus motorcycle)
```

### 4.3 Blocking Non-Bus Straight Traffic on Lane 0

Straight connections originating from Lane 0 specify `allow="bus"`, preventing `passenger` cars and `motorcycle`s from going straight from Lane 0. Non-bus straight vehicles must change into Lane 1, while right-turning vehicles share Lane 0 via connections with `allow="passenger bus motorcycle"`.

Static check:

```powershell
py tests\verify_lane_policy.py
# PASS: non-bus vehicles cannot go straight from lane 0; ...
```

If an alternative SUMO build lacked connection-level `allow`, a route-level fallback would restrict car/motorbike departures; in Eclipse SUMO `1.28`, connection-level permissions work cleanly and the fallback is unnecessary.

---

## 5. Signal Timing & FSM

4 green phases:

| Phase | Axis | Movements |
|---|---|---|
| P1 | N, S | Through + right turn |
| P2 | N, S | Protected left turn |
| P3 | E, W | Through + right turn |
| P4 | E, W | Protected left turn |

Signal colors follow standard sequencing: **green $\to$ yellow $\to$ all-red** between phases.

| SUMO Code | Color | Meaning |
|---|---|---|
| `G` / `g` | Green | Discharge (priority / permissive) |
| `y` | Yellow | Clearance interval |
| `r` | Red | Stop |

The `vietnam_default` program is embedded inside `.net.xml` so opening any network directly in SUMO-GUI still displays full green-yellow-all-red sequences. Controlled simulations load `compare_fsm` and `compare_actuated` from `signals.add.xml`.

- Each green phase expands into 3 slots: green $\to$ `3 s` yellow $\to$ `2 s` all-red.
- `min_green_s = 10`, `max_green_s = 60` (`[ASSUMPTION]`, subject to local field survey).
- Signal state strings are generated programmatically from each node's actual `linkIndex` (never hand-edited). Built-in conflict checks confirm `0` violations across all 4-phase networks.
- `Fixed-Time` allocates `60 s` total green per cycle (weighted by PCU demand), plus `4 × (3 + 2) s` transitions $\to$ `80 s` cycle length.
- FSM drives phases strictly via `setPhase(index)` rather than raw `setRedYellowGreenState` overrides.
- `request_phase(tl_id, target_phase)` initiates a switch only when:
  - not in `IN_TRANSITION`;
  - requested phase differs from active phase;
  - `min_green` has elapsed;
  - if `max_green` is exceeded, the FSM forces advance to the next phase and logs `FORCED_MAX_GREEN`.
- FSM states: `GREEN_LOCKED`, `GREEN_ELIGIBLE`, `IN_TRANSITION`.
- FSM trace logs: `results/logs/fsm_<run_id>_<junction>.csv`.

---

## 6. Demand and Scenarios

Vehicles are spawned discretely (never continuous `<flow>`) using deterministic PRNG seeds so identical seeds yield identical vehicle schedules. Buses depart at fixed headways; cars and motorbikes follow Poisson arrivals.

| Parameter | Value | Classification |
|---|---|---|
| Share motorbike / car / bus | 70% / 25% / 5% | `[ASSUMPTION]` |
| Turn split left / straight / right | 20% / 60% / 20% | `[ASSUMPTION]` |
| PCU motorbike / car / bus | 0.3 / 1.0 / 2.5 | `[SOURCE]` + `[ASSUMPTION]` |
| Persons per motorbike / car / bus | 1.4 / 1.7 / 20 | `[ASSUMPTION]` |
| Simulation duration | 3600 s | `[STRUCTURE]` |
| Warm-up excluded from metrics | 300 s | `[STRUCTURE]` |

| Scenario | Description | Base Flow per Entry |
|---|---|---|
| `SC1` | Low balanced demand | 450 veh/h |
| `SC2` | High balanced demand | 800 veh/h |
| `SC3` | Asymmetric arterial: major 3× minor | 400 veh/h (minor axis) |
| `SC4` | Second-half left-turn surge | 450 veh/h, 45% left in second half |
| `SC5` | Short `120 m` links + stressed flow | 900 veh/h |

`SC5` automatically selects the `*_L120` topology variants and represents an intentionally overloaded spillback testbed where teleports may occur for static controllers. `Fixed-Time` was verified deadlock-free across `SC1–SC4` (see Section 11).

---

## 7. Baseline Controllers

### Fixed-Time
- Splits green duration proportionally to per-phase PCU demand.
- Respects `min_green` / `max_green` and aligns splits to the `5 s` grid.
- `decide(state)` requests the next phase when green time expires; FSM handles yellow/all-red.

### Actuated
- Uses SUMO's built-in `type="actuated"` signal program.
- Parameters `max-gap`, `detector-gap`, `passing-time` reside in YAML.
- `SignalReader` passively observes signal state for logging/metrics without overriding actuation.

### Extension Hook for QUBO / Optimization Controllers
`src/controllers.py` defines `BaseController.decide(state) -> int | None`. Every controller receives only `NodeObservation` within the `55 m` ROI and returns a 0-based phase index without reading global simulator state, and every phase request passes through `SignalFSM.request_phase`.

---

## 8. State Extraction (55 m Camera-Compatible ROI)

- Restricts observation strictly to vehicles within **55 m upstream of the stop line**.
- Logs JSONL snapshots every **5 s**, one line per controlled junction.
- Controllers only observe ROI data; evaluation metrics read global SUMO statistics.
- Output path: `results/state/<run_id>.jsonl` with fixed schema `results/state_schema.json`.

### 8.1 Core Fields

| Field | Unit | Meaning |
|---|---|---|
| `sim_time_s` | s | Simulation timestamp |
| `junction_id` | — | Intersection identifier |
| `signal.*` | — | Phase, mode, FSM state, forced switches |
| `groups[].queue_pcu` | PCU | Queued PCU load |
| `groups[].n_car`, `n_motorbike`, `n_bus` | veh | Raw queued/ROI vehicle counts |
| `groups[].arrivals_pcu_s` | PCU/s | Arrival rate over 5 s sliding window |
| `groups[].head_wait_s` | s | Waiting time of frontmost vehicle |
| `groups[].red_elapsed_s` | s | Elapsed red interval |
| `groups[].occupancy*` | 0–1 | Area occupancy (overall / near / mid / far) |
| `groups[].bus_waiting` | veh | Count of waiting buses |
| `groups[].bus_head_wait_s` | s | Waiting time of leading stopped bus |
| `link_occupancy_uv` | 0–1 | Mean occupancy of incoming approach link |

`queue_pcu` is computed strictly for state/metric aggregation while SUMO simulates every vehicle individually.

### 8.2 TraCI vs. `e2` Area Detector Cross-Check

Command:

```powershell
py run_sim.py --topology single --scenario SC1 --seed 42 --controller fixed --compare-detectors
```

Single-run results (`10,800` lane-step samples):
- Exact per-lane vehicle count match: **`10,579 / 10,800 = 97.96%`**.
- Within `±1` vehicle: **`10,763 / 10,800 = 99.66%`**.
- Maximum discrepancy: **`2` vehicles**.
- Exact motorbike count match: **`10,708 / 10,800 = 99.15%`** (max discrepancy `2`).
- Detailed trace: `results/detector_compare/<run_id>.csv`.

Small boundary differences arise from interval semantics (`e2` integrates across the step whereas TraCI queries end-of-step front positions). State extraction therefore uses TraCI front positions consistently, confirming motorbikes in sublane mode are neither dropped nor double-counted.

---

## 9. Metrics and Outputs

Each run produces:

| Path | Contents |
|---|---|
| `results/runs/<run_id>.csv` | Single-row summary metrics |
| `results/runs.csv` | Appended multi-run table |
| `results/detail/<run_id>_by_node.csv` | Per-junction metrics |
| `results/detail/<run_id>_by_type.csv` | Per-vehicle-class metrics |
| `results/detail/<run_id>_by_node_type.csv` | Per-junction × class breakdown |
| `results/state/<run_id>.jsonl` | 5 s ROI state log |
| `results/tripinfo/<run_id>.xml` | SUMO tripinfo XML |
| `results/logs/fsm_<run_id>_*.csv` | Safety FSM transition logs |
| `results/logs/sumo_<run_id>.log` | SUMO console/warning log |

Summary metrics include:
- Waiting time mean / P95 / max;
- Queue mean / max (both PCU and raw vehicle counts);
- Throughput (`veh/h`), arrivals in window, active vehicles at horizon end;
- Green phase switches / total transitions;
- Teleports started / ended;
- Emergency braking events & affected vehicles;
- Supervisor forced interventions & FSM rejections;
- Completed buses, bus waiting mean / P95, buses delayed `> 60 s`, mean waiting buses;
- Mean link area occupancy;
- Person-level waiting time and person-wait-hours.

The `300 s` warm-up interval is excluded using baseline subtraction from `getAccumulatedWaitingTime` at warm-up completion.

---

## 10. Batch Execution

```powershell
# Full baseline matrix: single + grid2x2, SC1–SC5, seeds 42/43/44, fixed + actuated
py run_batch.py

# Subset run
py run_batch.py --topologies single --scenarios SC1 SC4 --seeds 42 --controllers fixed

# Resume skipping completed runs
py run_batch.py --skip-existing

# Strict mode: exit code 2 if SC1–SC4 experience any teleport
py run_batch.py --strict
```

Aggregated results are written to `results/runs.csv` and `results/batch_summary.csv`. `--strict` enforces zero teleports on `SC1–SC4`; `SC5` permits overload teleports for baseline fixed-time comparisons.

---

## 11. Acceptance Verification

Run sequentially:

```powershell
# 1. Networks, lane policy, and signal safety colors
py networks\generate_network.py --all
py tests\verify_lane_policy.py
py tests\verify_signal_colors.py

# 2. State mapping against tls_meta.json
py tests\verify_state_mapping.py

# 3. Deterministic seed reproducibility
py tests\check_reproducibility.py

# 4. Sublane sensitivity check
py tests\compare_sublane.py

# 5. Strict batch execution
py run_batch.py --strict --skip-existing
```

Recorded baseline verification outcomes:
- `orphan_problems=0` across `single`, `grid2x2`, `grid2x2_L120`, `single_L120`, `single_2ph`.
- `conflict_violations=0` across all 4-phase networks.
- `tests/verify_lane_policy.py`: PASS across all 4 approaches on `single` and 16 approaches on `grid2x2` / `grid2x2_L120` (Lane 0 straight restricted to `bus`).
- `tests/verify_signal_colors.py`: PASS for all programs (including embedded `.net.xml` fallback) verifying green $\to$ yellow $\to$ all-red transitions.
- `tests/verify_state_mapping.py`: PASS (`720` records matched phase index, name, mode, lane group, and color state).
- SUMO `1.28` validated `vehicle_types.xml` with XML validation enabled (exit code `0`).
- `tests/check_reproducibility.py`: PASS (identical runs share `sha256=7869f5fa...98fa915`).
- `tests/compare_sublane.py` (`single`, `SC2`, seed `42`, `fixed`):

  | Sublane | Runtime (s) | Throughput (veh/h) | Wait mean (s) |
  |---|---|---|---|
  | Enabled (`0.8 m`) | 59.94 | 3108.00 | 21.79 |
  | Disabled | 68.31 | 3126.55 | 28.33 |

  Throughput remains nearly unchanged while mean wait decreases under sublane mixed flow.
- `Fixed-Time` `SC1–SC4`: `0` teleports and no gridlock on baseline seeds `42/43/44` (`single`).

---

## 12. Field Calibration Protocol

Every `[ASSUMPTION]` parameter in `config/params.yaml` must only be overwritten with verified field survey measurements:
1. **Classified Turning-Movement Counts:** Survey 2–3 representative 4-approach intersections over at least 2 peak hours in 15-minute bins (`car`, `motorbike`, `bus` × `left`, `straight`, `right`). Update `traffic.scenarios.*.base_vph_per_entry`, `traffic.turn_rates_default`, `vehicle_types.*.share`, then regenerate routes with `--force-generate`.
2. **Signal Cycle & Interval Audit:** Record green/yellow/all-red timestamps and update `signal.yellow_s`, `signal.all_red_s`, `signal.min_green_s`, `signal.max_green_s`, `signal.fixed_time.*`.
3. **Saturation Flow & PCU Calibration:** Measure queue discharge headways per vehicle class; sweep motorbike PCU (`0.2–0.4`) and bus PCU (`2.0–3.0`) via `metrics.pcu_map` and cross-check motorbike filtering against `e2` + video.
4. **`vType` Calibration:** Measure empirical vehicle footprints and acceleration/deceleration profiles; update `vehicle_types.*` in YAML only.
5. **Audit Trail:** Log date, site, sample sizes, and old/new parameter values in `config/params.yaml` without mixing uncalibrated assumptions and field data in one table.

---

## 13. Key Baseline Assumptions

Full details appear in [params.yaml](../config/params.yaml) (annotated with `[SOURCE]`, `[ASSUMPTION]`, or `[STRUCTURE]`):
- Speed limit `50 km/h` (`13.89 m/s`), lane width `3.5 m`, standard link length `200 m` (`120 m` spillback variant).
- Vehicle footprints (`length × width`): motorbike `2.0 × 0.8 m` (red), passenger car `4.5 × 1.8 m` (white), bus `12.0 × 2.5 m` (blue/green GUI styling).
- Bus PCU `2.5` (sensitivity `[2.0, 2.5, 3.0]`); bus occupancy `20` persons/bus.
- Yellow `3 s`, all-red `2 s`, `min_green = 10 s`, `max_green = 60 s`.
- Demand split: `70%` motorbike, `25%` car, `5%` bus; turns: `20%` left / `60%` straight / `20%` right.
- `Fixed-Time`: `60 s` green budget per `80 s` cycle.
- Bus stops disabled by default (`bus_stop_dwell_s = 20 s` when enabled).

---

## 14. Known Baseline Limitations

- Represents a reproducible simulation baseline prior to field survey calibration.
- Minor single-step boundary differences exist between `e2` interval detectors and TraCI end-of-step snapshots; controllers consume TraCI front-position state exclusively.
- SUMO may emit emergency-braking warnings—particularly when through buses interact with right-turning cars/motorbikes sharing Lane 0; these events are logged rather than suppressed.
- `SC5` is intentionally congested; overload teleports under static baseline timing do not reflect normal non-saturated regimes.
- Simulation outcomes vary with random seed; always evaluate across multiple seeds and statistical distributions.

---

## 15. Reference CLI Commands

```powershell
# Single Fixed-Time run
py run_sim.py --topology grid2x2 --scenario SC3 --seed 42 --controller fixed

# Single Actuated run
py run_sim.py --topology grid2x2 --scenario SC3 --seed 42 --controller actuated

# Single SC5 run (auto-selects L120 network)
py run_sim.py --topology grid2x2 --scenario SC5 --seed 42 --controller fixed

# PCU sensitivity override
py run_sim.py --topology single --scenario SC2 --seed 42 --controller fixed `
  --pcu-motorbike 0.4 --pcu-bus 3.0

# Baseline batch execution
py run_batch.py --topologies single grid2x2 --scenarios SC1 SC2 SC3 SC4 SC5 `
  --seeds 42 43 44 --controllers fixed actuated --skip-existing --strict
```
