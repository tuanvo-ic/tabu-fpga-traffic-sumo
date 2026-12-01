"""
3-lane traffic signal optimization (Lanes A, B, C) via QUBO + Tabu Search.

Model: partitions one signal cycle into T time slots. Binary variable
x[l, t] = 1 iff lane l receives green light during slot t.

Energy function E(x) = x^T Q x comprises 3 terms:
  1) One-hot constraint   : exactly 1 lane green per slot   -> A * (sum_l x[l,t] - 1)^2
  2) Demand proportionality: green slots per lane match share -> B * (sum_t x[l,t] - target_l)^2
     where target_l = T * n_l / sum(n)
  3) Switching penalty     : consecutive slot lane change     -> D * x[l,t] * x[m,t+1]
     (reduces transition/yellow lost time by grouping contiguous green blocks)
"""
import numpy as np


# --------------------------------------------------------------------------
# 1. Build QUBO Matrix
# --------------------------------------------------------------------------
def build_qubo(counts, T=12, min_green=1, A=10.0, B=2.0, D=0.5):
    """counts: [nA, nB, nC] -> upper-triangular QUBO matrix Q of size (3T x 3T)."""
    L = len(counts)
    n = L * T
    Q = np.zeros((n, n))
    idx = lambda l, t: l * T + t

    def add(i, j, v):
        if i == j:
            Q[i, i] += v
        else:
            Q[min(i, j), max(i, j)] += v

    total = float(sum(counts))
    if total == 0:
        targets = [T / L] * L
    else:
        targets = [T * c / total for c in counts]
        # Ensure lanes with waiting demand receive at least min_green slots
        targets = [max(tg, min_green) if c > 0 else 0.0
                   for tg, c in zip(targets, counts)]
        s = sum(targets)
        targets = [tg * T / s for tg in targets]  # normalize back to total T slots

    # (1) one-hot constraint per time slot
    for t in range(T):
        for l in range(L):
            add(idx(l, t), idx(l, t), -A)
            for m in range(l + 1, L):
                add(idx(l, t), idx(m, t), 2 * A)

    # (2) proportional green allocation by demand
    for l in range(L):
        for t in range(T):
            add(idx(l, t), idx(l, t), B * (1 - 2 * targets[l]))
            for u in range(t + 1, T):
                add(idx(l, t), idx(l, u), 2 * B)

    # (3) phase switching penalty between consecutive slots
    for t in range(T - 1):
        for l in range(L):
            for m in range(L):
                if l != m:
                    add(idx(l, t), idx(m, t + 1), D)

    return Q, targets


def qubo_energy(Q, x):
    return float(x @ Q @ x)


# --------------------------------------------------------------------------
# 2. Tabu Search for QUBO
# --------------------------------------------------------------------------
def tabu_search(Q, n_iter=3000, tenure=None, n_restarts=5, seed=None):
    n = Q.shape[0]
    rng = np.random.default_rng(seed)
    tenure = tenure or max(5, n // 6)
    S = (Q + Q.T) / 2.0            # symmetrize: E = x^T S x
    diag = np.diag(S).copy()

    best_x, best_e = None, np.inf
    for _ in range(n_restarts):
        x = rng.integers(0, 2, n).astype(float)
        g = S @ x                  # g_i = sum_j S_ij x_j
        e = float(x @ S @ x)
        tabu = np.zeros(n, dtype=int)
        run_best_e, run_best_x = e, x.copy()

        for it in range(1, n_iter + 1):
            d = 1 - 2 * x                              # +1 if 0->1, -1 if 1->0
            delta = d * (diag + 2 * (g - diag * x))    # single-bit flip dE
            # tabu move allowed only if aspiration criterion beats run best
            allowed = (tabu < it) | (e + delta < run_best_e - 1e-12)
            if not allowed.any():
                allowed[:] = True
            cand = np.where(allowed, delta, np.inf)
            m = cand.min()
            i = rng.choice(np.flatnonzero(cand <= m + 1e-12))

            g += d[i] * S[:, i]
            x[i] = 1 - x[i]
            e += delta[i]
            tabu[i] = it + tenure + rng.integers(0, 3)

            if e < run_best_e - 1e-12:
                run_best_e, run_best_x = e, x.copy()

        if run_best_e < best_e:
            best_e, best_x = run_best_e, run_best_x.copy()

    return best_x.astype(int), qubo_energy(Q, best_x)


# --------------------------------------------------------------------------
# 3. Main API: queue counts for Lanes A, B, C -> signal timing plan
# --------------------------------------------------------------------------
def control_traffic_lights(counts, T=12, slot_seconds=5, seed=None):
    """
    counts: [nA, nB, nC] queued vehicles per lane.
    Returns dict with per-lane green times, phase order, and slot schedule.
    """
    names = ["A", "B", "C"]
    Q, targets = build_qubo(counts, T=T)
    x, energy = tabu_search(Q, seed=seed)

    X = x.reshape(3, T)                                  # X[l, t]
    # Repair one-hot violation if ever encountered: pick highest-demand candidate lane
    schedule = []
    for t in range(T):
        on = np.flatnonzero(X[:, t])
        if len(on) == 1:
            schedule.append(int(on[0]))
        else:
            cand = on if len(on) else range(3)
            schedule.append(int(max(cand, key=lambda l: counts[l])))

    green_slots = [schedule.count(l) for l in range(3)]
    order = []
    for l in schedule:
        if l not in order:
            order.append(l)

    return {
        "green_seconds": {names[l]: green_slots[l] * slot_seconds for l in range(3)},
        "phase_order": [names[l] for l in order],
        "slot_schedule": [names[l] for l in schedule],
        "targets_slots": {names[l]: round(targets[l], 2) for l in range(3)},
        "energy": energy,
        "cycle_seconds": T * slot_seconds,
    }


if __name__ == "__main__":
    for cnt in ([20, 8, 4], [5, 5, 5], [0, 12, 3], [30, 2, 10]):
        r = control_traffic_lights(cnt, seed=42)
        print(f"Vehicles (A,B,C) = {cnt}")
        print("  Green time (s) :", r["green_seconds"])
        print("  Phase order    :", r["phase_order"])
        print("  Slot schedule  :", "".join(r["slot_schedule"]))
        print()
