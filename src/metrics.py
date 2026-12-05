"""Global evaluation metrics (never exposed to the controller)."""
from __future__ import annotations

import csv
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

from src.config import ensure_sumo_tools

ensure_sumo_tools()
import traci  # noqa: E402

MAIN_FIELDS = [
    "run_id", "topology", "network", "scenario", "seed", "controller",
    "use_sublane", "pcu_motorbike", "pcu_bus", "sim_end_s", "warmup_s",
    "analysis_s", "n_generated", "n_arrived_window", "n_active_end",
    "throughput_veh_h", "wait_mean_s", "wait_p95_s", "wait_max_s",
    "wait_person_mean_s", "person_wait_h", "queue_pcu_mean", "queue_pcu_max",
    "queue_veh_mean", "queue_veh_max", "green_phase_transitions",
    "all_phase_transitions", "teleports_started", "teleports_ended",
    "emergency_braking_events", "emergency_braking_vehicles",
    "supervisor_interventions", "fsm_rejections", "bus_completed",
    "bus_wait_mean_s", "bus_wait_p95_s", "bus_wait_gt_60",
    "bus_waiting_mean", "link_occupancy_mean", "detector_compare",
]


def percentile(values: list[float], p: float) -> float:
    if not values:
        return 0.0
    vals = sorted(values)
    if len(vals) == 1:
        return float(vals[0])
    rank = (len(vals) - 1) * (p / 100.0)
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return float(vals[lo])
    frac = rank - lo
    return float(vals[lo] * (1.0 - frac) + vals[hi] * frac)


class Metrics:
    def __init__(self, cfg: dict[str, Any], meta: dict[str, Any],
                 tls_meta: dict[str, Any], run_info: dict[str, Any],
                 pcu: dict[str, float], persons: dict[str, float],
                 n_generated: int):
        self.cfg = cfg
        self.meta = meta
        self.tls_meta = tls_meta
        self.run_info = run_info
        self.pcu = pcu
        self.persons = persons
        self.n_generated = int(n_generated)
        self.warmup = float(cfg["simulation"]["warmup_s"])
        self.end = float(cfg["simulation"]["end_time_s"])
        self.step_length = float(cfg["simulation"]["step_length_s"])
        self.queue_speed_thr = float(cfg["observation"]["queue_speed_threshold_mps"])
        self.analysis_s = max(1.0, self.end - self.warmup)
        self.emergency_thr = float(cfg["metrics"]["emergency_decel_threshold_mps2"])
        self.bus_thr = float(cfg["metrics"]["bus_wait_threshold_s"])
        self.incoming_edge_to_junction: dict[str, str] = {}
        for jid, info in meta["junctions"].items():
            for side in ("N", "E", "S", "W"):
                self.incoming_edge_to_junction[info["sides"][side]["incoming"]] = jid
        self.wait_post_warmup: dict[str, float] = defaultdict(float)
        self.last_type: dict[str, str] = {}
        self.last_edge: dict[str, str] = {}
        self.completed: list[dict[str, Any]] = []
        self.bus_ids_over_thr: set[str] = set()
        self.emergency_vehicles: set[str] = set()
        self.emergency_events = 0
        self.teleports_started = 0
        self.teleports_ended = 0
        self.last_signal_state: dict[str, int] = {}
        self.last_green_state: dict[str, int] = {}
        self.all_phase_transitions = 0
        self.green_phase_transitions = 0
        self.node_throughput: dict[str, int] = defaultdict(int)
        self.node_queue_samples: dict[str, list[float]] = defaultdict(list)
        self.node_queue_veh_samples: dict[str, list[float]] = defaultdict(list)
        self.node_head_wait_samples: dict[str, list[float]] = defaultdict(list)
        self.node_bus_waiting_samples: dict[str, list[float]] = defaultdict(list)
        self.node_occ_samples: dict[str, list[float]] = defaultdict(list)
        self.node_arrival_samples: dict[str, list[float]] = defaultdict(list)
        self.node_type_queue_samples: dict[tuple[str, str], list[int]] = defaultdict(list)
        self.queue_pcu_samples: list[float] = []
        self.queue_veh_samples: list[float] = []
        self.occ_samples: list[float] = []

    def _adj_wait(self, vid: str) -> float:
        return float(self.wait_post_warmup.get(vid, 0.0))

    def step(self, t: float, state_nodes: list[dict[str, Any]] | None,
             fsms: dict[str, Any]) -> None:
        active = traci.vehicle.getIDList()

        # Global queue metrics (entire network, not clipped to 55 m ROI) at decision epochs.
        if t >= self.warmup and state_nodes:
            g_qsum = 0.0
            g_qveh = 0
            node_q_pcu: dict[str, float] = defaultdict(float)
            node_q_veh: dict[str, int] = defaultdict(int)
            node_type_q: dict[tuple[str, str], int] = defaultdict(int)
            node_bus_q: dict[str, int] = defaultdict(int)
            for vid in active:
                try:
                    spd = float(traci.vehicle.getSpeed(vid))
                    if spd >= self.queue_speed_thr:
                        continue
                    edge = traci.vehicle.getRoadID(vid)
                    vtype = traci.vehicle.getTypeID(vid)
                except traci.TraCIException:
                    continue
                jid = self.incoming_edge_to_junction.get(edge)
                if not jid:
                    continue
                v_pcu = float(self.pcu.get(vtype, 1.0))
                g_qsum += v_pcu
                g_qveh += 1
                node_q_pcu[jid] += v_pcu
                node_q_veh[jid] += 1
                if vtype in ("car", "motorbike", "bus"):
                    node_type_q[(jid, vtype)] += 1
                if vtype == "bus":
                    node_bus_q[jid] += 1
            for node in state_nodes:
                jid = node["junction_id"]
                self.node_queue_samples[jid].append(node_q_pcu.get(jid, 0.0))
                self.node_queue_veh_samples[jid].append(float(node_q_veh.get(jid, 0)))
                self.node_head_wait_samples[jid].append(max(
                    (g["head_wait_s"] for g in node["groups"]), default=0.0))
                self.node_bus_waiting_samples[jid].append(float(node_bus_q.get(jid, 0)))
                self.node_occ_samples[jid].append(sum(g["occupancy"] for g in node["groups"]) /
                                                  max(1, len(node["groups"])))
                self.node_arrival_samples[jid].append(sum(g["arrivals_pcu_s"] for g in node["groups"]))
                for vt in ("car", "motorbike", "bus"):
                    self.node_type_queue_samples[(jid, vt)].append(node_type_q.get((jid, vt), 0))
                self.occ_samples.append(sum(node["link_occupancy_uv"].values()) /
                                        max(1, len(node["link_occupancy_uv"])))
            self.queue_pcu_samples.append(g_qsum)
            self.queue_veh_samples.append(float(g_qveh))

        # Phase transition counters (actual SUMO phase index).
        if t >= self.warmup:
            for jid in self.tls_meta:
                phase = int(traci.trafficlight.getPhase(jid))
                if jid in self.last_signal_state and self.last_signal_state[jid] != phase:
                    self.all_phase_transitions += 1
                self.last_signal_state[jid] = phase
                state = traci.trafficlight.getRedYellowGreenState(jid)
                if "G" in state or "g" in state:
                    green_no = phase // 3 + 1
                    if jid in self.last_green_state and self.last_green_state[jid] != green_no:
                        self.green_phase_transitions += 1
                    self.last_green_state[jid] = green_no

        # Teleports are counted over the whole run, not only the analysis window.
        self.teleports_started += int(traci.simulation.getStartingTeleportNumber())
        self.teleports_ended += int(traci.simulation.getEndingTeleportNumber())
        if t >= self.warmup:
            for vid in active:
                try:
                    acc = float(traci.vehicle.getAcceleration(vid))
                except traci.TraCIException:
                    continue
                if acc < self.emergency_thr:
                    self.emergency_events += 1
                    self.emergency_vehicles.add(vid)

        # Arrived trips, exact post-warmup waiting accumulation (no 100s window decay),
        # and per-node throughput from edge transitions.
        if t >= self.warmup:
            for vid in traci.simulation.getArrivedIDList():
                vtype = self.last_type.get(vid, "unknown")
                wait = self._adj_wait(vid)
                self.completed.append({
                    "id": vid, "type": vtype, "wait_s": wait,
                    "persons": float(self.persons.get(vtype, 1.0)),
                    "pcu": float(self.pcu.get(vtype, 1.0)),
                })
                if vtype == "bus" and wait > self.bus_thr:
                    self.bus_ids_over_thr.add(vid)
            for vid in active:
                try:
                    edge = traci.vehicle.getRoadID(vid)
                    spd = float(traci.vehicle.getSpeed(vid))
                    vtype = traci.vehicle.getTypeID(vid)
                except traci.TraCIException:
                    continue
                if spd < 0.1:
                    self.wait_post_warmup[vid] += self.step_length
                prev = self.last_edge.get(vid)
                if prev and edge and prev != edge:
                    jid = self.incoming_edge_to_junction.get(prev)
                    if jid:
                        self.node_throughput[jid] += 1
                self.last_edge[vid] = edge
                self.last_type[vid] = vtype
                if vtype == "bus" and self._adj_wait(vid) > self.bus_thr:
                    self.bus_ids_over_thr.add(vid)
        else:
            for vid in active:
                try:
                    self.last_type[vid] = traci.vehicle.getTypeID(vid)
                    self.last_edge[vid] = traci.vehicle.getRoadID(vid)
                except traci.TraCIException:
                    continue

    def _waits_by_type(self) -> dict[str, list[float]]:
        out: dict[str, list[float]] = defaultdict(list)
        for rec in self.completed:
            out[rec["type"]].append(float(rec["wait_s"]))
        return out

    def summary(self, fsms: dict[str, Any]) -> dict[str, Any]:
        waits = [float(r["wait_s"]) for r in self.completed]
        bus_waits = [float(r["wait_s"]) for r in self.completed if r["type"] == "bus"]
        persons = [float(r["persons"]) for r in self.completed]
        pweights = [float(r["wait_s"]) * float(r["persons"]) for r in self.completed]
        person_mean = (sum(pweights) / sum(persons)) if persons and sum(persons) > 0 else 0.0
        active = traci.vehicle.getIDList()
        supervisor = sum(int(getattr(f, "forced_switches", 0)) for f in fsms.values())
        rejections = sum(int(getattr(f, "rejected_requests", 0)) for f in fsms.values())
        row: dict[str, Any] = {
            **self.run_info,
            "analysis_s": self.analysis_s,
            "n_generated": self.n_generated,
            "n_arrived_window": len(self.completed),
            "n_active_end": len(active),
            "throughput_veh_h": round(len(self.completed) / self.analysis_s * 3600.0, 2),
            "wait_mean_s": round(sum(waits) / len(waits), 3) if waits else 0.0,
            "wait_p95_s": round(percentile(waits, float(self.cfg["metrics"]["percentile"])), 3),
            "wait_max_s": round(max(waits), 3) if waits else 0.0,
            "wait_person_mean_s": round(person_mean, 3),
            "person_wait_h": round(sum(pweights) / 3600.0, 3),
            "queue_pcu_mean": round(sum(self.queue_pcu_samples) / len(self.queue_pcu_samples), 3)
            if self.queue_pcu_samples else 0.0,
            "queue_pcu_max": round(max(self.queue_pcu_samples), 3) if self.queue_pcu_samples else 0.0,
            "queue_veh_mean": round(sum(self.queue_veh_samples) / len(self.queue_veh_samples), 3)
            if self.queue_veh_samples else 0.0,
            "queue_veh_max": round(max(self.queue_veh_samples), 3) if self.queue_veh_samples else 0.0,
            "green_phase_transitions": self.green_phase_transitions,
            "all_phase_transitions": self.all_phase_transitions,
            "teleports_started": self.teleports_started,
            "teleports_ended": self.teleports_ended,
            "emergency_braking_events": self.emergency_events,
            "emergency_braking_vehicles": len(self.emergency_vehicles),
            "supervisor_interventions": supervisor,
            "fsm_rejections": rejections,
            "bus_completed": len(bus_waits),
            "bus_wait_mean_s": round(sum(bus_waits) / len(bus_waits), 3) if bus_waits else 0.0,
            "bus_wait_p95_s": round(percentile(bus_waits, float(self.cfg["metrics"]["percentile"])), 3),
            "bus_wait_gt_60": len(self.bus_ids_over_thr),
            "bus_waiting_mean": round(
                sum(sum(v) for v in self.node_bus_waiting_samples.values()) /
                max(1, sum(len(v) for v in self.node_bus_waiting_samples.values())), 3),
            "link_occupancy_mean": round(sum(self.occ_samples) / len(self.occ_samples), 4)
            if self.occ_samples else 0.0,
        }
        return row

    def node_rows(self, run_id: str) -> list[dict[str, Any]]:
        rows = []
        for jid in sorted(self.tls_meta):
            q = self.node_queue_samples.get(jid, [])
            qv = self.node_queue_veh_samples.get(jid, [])
            hw = self.node_head_wait_samples.get(jid, [])
            bw = self.node_bus_waiting_samples.get(jid, [])
            oc = self.node_occ_samples.get(jid, [])
            ar = self.node_arrival_samples.get(jid, [])
            rows.append({
                "run_id": run_id, "junction_id": jid,
                "queue_pcu_mean": round(sum(q) / len(q), 3) if q else 0.0,
                "queue_pcu_max": round(max(q), 3) if q else 0.0,
                "queue_veh_mean": round(sum(qv) / len(qv), 3) if qv else 0.0,
                "queue_veh_max": round(max(qv), 3) if qv else 0.0,
                "head_wait_mean_s": round(sum(hw) / len(hw), 3) if hw else 0.0,
                "head_wait_max_s": round(max(hw), 3) if hw else 0.0,
                "bus_waiting_mean": round(sum(bw) / len(bw), 3) if bw else 0.0,
                "occupancy_mean": round(sum(oc) / len(oc), 4) if oc else 0.0,
                "arrivals_pcu_s_mean": round(sum(ar) / len(ar), 4) if ar else 0.0,
                "throughput_veh": self.node_throughput.get(jid, 0),
                "throughput_veh_h": round(self.node_throughput.get(jid, 0) / self.analysis_s * 3600.0, 2),
            })
        return rows

    def type_rows(self, run_id: str) -> list[dict[str, Any]]:
        rows = []
        by_type = self._waits_by_type()
        for vt in ("car", "motorbike", "bus"):
            vals = by_type.get(vt, [])
            recs = [r for r in self.completed if r["type"] == vt]
            ppl = sum(float(r["persons"]) for r in recs)
            pwait = sum(float(r["wait_s"]) * float(r["persons"]) for r in recs)
            rows.append({
                "run_id": run_id, "vehicle_type": vt, "completed": len(vals),
                "wait_mean_s": round(sum(vals) / len(vals), 3) if vals else 0.0,
                "wait_p95_s": round(percentile(vals, float(self.cfg["metrics"]["percentile"])), 3),
                "wait_max_s": round(max(vals), 3) if vals else 0.0,
                "person_wait_mean_s": round(pwait / ppl, 3) if ppl > 0 else 0.0,
                "person_wait_h": round(pwait / 3600.0, 3),
            })
        return rows

    def node_type_rows(self, run_id: str) -> list[dict[str, Any]]:
        rows = []
        for jid in sorted(self.tls_meta):
            for vt in ("car", "motorbike", "bus"):
                vals = self.node_type_queue_samples.get((jid, vt), [])
                rows.append({
                    "run_id": run_id, "junction_id": jid, "vehicle_type": vt,
                    "queue_veh_mean": round(sum(vals) / len(vals), 3) if vals else 0.0,
                    "queue_veh_max": max(vals) if vals else 0,
                })
        return rows


def write_csv(path: Path, rows: list[dict[str, Any]], fields: list[str] | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    fields = fields or list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
