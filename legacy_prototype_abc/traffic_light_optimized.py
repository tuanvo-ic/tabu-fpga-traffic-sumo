"""
3-lane traffic signal optimization using QUBO + Tabu Search.
Reads camera detection windows directly from lane_counts.json.

Defaults:
- Data aggregation window: 15 seconds (from JSON)
- Control cycle: 12 slots x 5 seconds = 60 seconds
- Only optimizes time windows containing valid counts for all 3 lanes
- Counts act as traffic demand proxies rather than queue-length claims
"""

import argparse
import json
from pathlib import Path

import numpy as np


def build_qubo(counts, T=12, min_green=1, A=10.0, B=2.0, D=0.5):
    """Build QUBO matrix for 3 lanes; counts holds vehicle detections per lane."""
    L = len(counts)
    n = L * T
    Q = np.zeros((n, n))
    idx = lambda lane, slot: lane * T + slot

    def add(i, j, value):
        if i == j:
            Q[i, i] += value
        else:
            Q[min(i, j), max(i, j)] += value

    total = float(sum(counts))
    if total <= 0:
        targets = [T / L] * L
    else:
        targets = [T * count / total for count in counts]
        targets = [
            max(target, min_green) if count > 0 else 0.0
            for target, count in zip(targets, counts)
        ]
        target_sum = sum(targets)
        targets = [target * T / target_sum for target in targets]

    # One-hot constraint: exactly one lane receives green in each slot.
    for slot in range(T):
        for lane in range(L):
            add(idx(lane, slot), idx(lane, slot), -A)
            for other in range(lane + 1, L):
                add(idx(lane, slot), idx(other, slot), 2 * A)

    # Allocate green slots proportionally to observed demand.
    for lane in range(L):
        for slot in range(T):
            add(idx(lane, slot), idx(lane, slot),
                B * (1 - 2 * targets[lane]))
            for later_slot in range(slot + 1, T):
                add(idx(lane, slot), idx(lane, later_slot), 2 * B)

    # Penalize unnecessary phase switching between consecutive slots.
    for slot in range(T - 1):
        for lane in range(L):
            for other in range(L):
                if lane != other:
                    add(idx(lane, slot), idx(other, slot + 1), D)

    return Q, targets


def qubo_energy(Q, x):
    return float(x @ Q @ x)


def tabu_search(Q, n_iter=3000, tenure=None, n_restarts=5, seed=None):
    n = Q.shape[0]
    rng = np.random.default_rng(seed)
    tenure = tenure or max(5, n // 6)
    S = (Q + Q.T) / 2.0
    diagonal = np.diag(S).copy()

    best_x = None
    best_energy = np.inf

    for _ in range(n_restarts):
        x = rng.integers(0, 2, n).astype(float)
        gradient = S @ x
        current_energy = float(x @ S @ x)
        tabu = np.zeros(n, dtype=int)
        restart_best_energy = current_energy
        restart_best_x = x.copy()

        for iteration in range(1, n_iter + 1):
            flip = 1 - 2 * x
            delta = flip * (
                diagonal + 2 * (gradient - diagonal * x)
            )
            allowed = (
                (tabu < iteration)
                | (current_energy + delta < restart_best_energy - 1e-12)
            )
            if not allowed.any():
                allowed[:] = True

            candidates = np.where(allowed, delta, np.inf)
            minimum = candidates.min()
            chosen = rng.choice(
                np.flatnonzero(candidates <= minimum + 1e-12)
            )

            gradient += flip[chosen] * S[:, chosen]
            x[chosen] = 1 - x[chosen]
            current_energy += delta[chosen]
            tabu[chosen] = iteration + tenure + rng.integers(0, 3)

            if current_energy < restart_best_energy - 1e-12:
                restart_best_energy = current_energy
                restart_best_x = x.copy()

        if restart_best_energy < best_energy:
            best_energy = restart_best_energy
            best_x = restart_best_x.copy()

    return best_x.astype(int), qubo_energy(Q, best_x)


def control_traffic_lights(counts, T=12, slot_seconds=5, seed=42):
    """Return green-signal schedule for three lanes from vehicle counts."""
    lane_names = ["Lane 1", "Lane 2", "Lane 3"]

    if len(counts) != 3:
        raise ValueError("Exactly 3 lane counts are required.")
    if any(count < 0 for count in counts):
        raise ValueError("Vehicle counts must be non-negative.")
    if sum(counts) == 0:
        return {
            "no_demand": True,
            "green_seconds": {name: 0 for name in lane_names},
            "phase_order": [],
            "slot_schedule": [],
            "targets_slots": {},
            "energy": None,
            "cycle_seconds": T * slot_seconds,
        }

    Q, targets = build_qubo(counts, T=T)
    x, energy = tabu_search(Q, seed=seed)
    X = x.reshape(3, T)

    # Repair one-hot constraints if needed so every slot selects one green lane.
    schedule = []
    for slot in range(T):
        active = np.flatnonzero(X[:, slot])
        if len(active) == 1:
            selected = int(active[0])
        else:
            candidates = active if len(active) else range(3)
            selected = int(max(candidates, key=lambda lane: counts[lane]))
        schedule.append(selected)

    green_slots = [schedule.count(lane) for lane in range(3)]
    phase_order = []
    for lane in schedule:
        if lane not in phase_order:
            phase_order.append(lane)

    return {
        "no_demand": False,
        "green_seconds": {
            lane_names[lane]: green_slots[lane] * slot_seconds
            for lane in range(3)
        },
        "phase_order": [lane_names[lane] for lane in phase_order],
        "slot_schedule": [lane_names[lane] for lane in schedule],
        "targets_slots": {
            lane_names[lane]: round(targets[lane], 2)
            for lane in range(3)
        },
        "energy": energy,
        "cycle_seconds": T * slot_seconds,
    }


def load_and_optimize(json_path, T=12, slot_seconds=5, seed=42):
    with open(json_path, "r", encoding="utf-8") as file:
        data = json.load(file)

    lane_keys = ["lane_1", "lane_2", "lane_3"]
    lane_data = data["lanes"]
    window_maps = {}

    for lane_key in lane_keys:
        window_maps[lane_key] = {
            (window["start_s"], window["end_s"]): window
            for window in lane_data[lane_key].get("windows", [])
        }

    all_intervals = sorted(
        set().union(*(set(windows) for windows in window_maps.values()))
    )

    print(f"Video: {data.get('video', 'unknown')}")
    print(f"Video duration: {data.get('duration_s')} s")
    print(f"Aggregation window: {data.get('window_s')} s")
    print("Total detected vehicles:")
    for lane_key in lane_keys:
        print(f"  {lane_key}: {lane_data[lane_key].get('total', 0)} vehicles")

    print(
        f"\nOptimization cycle: {T} slots x {slot_seconds} s "
        f"= {T * slot_seconds} s"
    )

    for start_s, end_s in all_intervals:
        missing = [
            lane_key for lane_key in lane_keys
            if (start_s, end_s) not in window_maps[lane_key]
        ]
        if missing:
            print(
                f"\nSkipping {start_s}-{end_s}s: missing data for "
                f"{', '.join(missing)}."
            )
            continue

        counts = [
            window_maps[lane_key][(start_s, end_s)]["count"]
            for lane_key in lane_keys
        ]

        print(f"\n--- Window {start_s}-{end_s}s ---")
        print(f"Vehicle counts [lane_1, lane_2, lane_3]: {counts}")

        result = control_traffic_lights(
            counts, T=T, slot_seconds=slot_seconds, seed=seed
        )

        if result["no_demand"]:
            print("Zero vehicles detected: keeping no green recommendation.")
            continue

        print("Green duration (s):", result["green_seconds"])
        print("Phase order:", " -> ".join(result["phase_order"]))
        print("Slot schedule:", " | ".join(result["slot_schedule"]))
        print("Target slots:", result["targets_slots"])
        print("QUBO energy:", round(result["energy"], 3))


def main():
    parser = argparse.ArgumentParser(
        description="Optimize traffic signals from lane_counts.json"
    )
    parser.add_argument(
        "json_file", nargs="?",
        default=str(Path(__file__).with_name("lane_counts.json")),
        help="Path to lane_counts.json"
    )
    parser.add_argument("--slots", type=int, default=12)
    parser.add_argument("--slot-seconds", type=int, default=5)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    load_and_optimize(
        args.json_file,
        T=args.slots,
        slot_seconds=args.slot_seconds,
        seed=args.seed,
    )


if __name__ == "__main__":
    main()
