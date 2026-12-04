"""55 m observation-zone state extraction and optional e2 detector comparison."""
from __future__ import annotations

import csv
import json
from collections import defaultdict, deque
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from src.config import ensure_sumo_tools

ensure_sumo_tools()
import traci  # noqa: E402

GROUP_ORDER = {"bus_right": 0, "through": 1, "left": 2}


@dataclass
class GroupObservation:
    approach: str
    group: str
    lanes: list[int]
    queue_pcu: float
    n_car: int
    n_motorbike: int
    n_bus: int
    arrivals_pcu_s: float
    head_wait_s: float
    red_elapsed_s: float
    occupancy: float
    occupancy_near: float
    occupancy_mid: float
    occupancy_far: float
    bus_waiting: int
    bus_head_wait_s: float


@dataclass
class NodeObservation:
    sim_time_s: float
    junction_id: str
    signal: dict[str, Any]
    groups: list[GroupObservation]
    link_occupancy_uv: dict[str, float]
    units: dict[str, str] = field(default_factory=lambda: {
        "sim_time_s": "s",
        "queue_pcu": "PCU",
        "arrivals_pcu_s": "PCU/s",
        "head_wait_s": "s",
        "red_elapsed_s": "s",
        "occupancy": "fraction_0_1",
        "occupancy_near": "fraction_0_1",
        "occupancy_mid": "fraction_0_1",
        "occupancy_far": "fraction_0_1",
        "bus_waiting": "vehicles",
        "bus_head_wait_s": "s",
        "elapsed_green_s": "s",
        "remaining_transition_s": "s",
        "link_occupancy_uv": "fraction_0_1",
    })


STATE_SCHEMA = {
    "description": "One JSON object per junction per decision cycle; controller-visible data only.",
    "units": NodeObservation.__dataclass_fields__["units"].default_factory(),
    "signal_fields": ["tl_id", "signal_mode", "current_phase", "target_phase",
                      "phase_name", "elapsed_green_s", "remaining_transition_s",
                      "sumo_phase_index", "fsm_state", "forced_switches",
                      "rejected_requests"],
}


class StateExtractor:
    def __init__(self, cfg: dict[str, Any], meta: dict[str, Any],
                 tls_meta: dict[str, Any], signal_observers: dict[str, Any],
                 pcu: dict[str, float]):
        self.cfg = cfg
        self.meta = meta
        self.tls_meta = tls_meta
        self.signal_observers = signal_observers
        self.pcu = {k: float(v) for k, v in pcu.items()}
        self.zone = float(cfg["observation"]["zone_length_m"])
        self.queue_v = float(cfg["observation"]["queue_speed_threshold_mps"])
        self.window = float(cfg["observation"]["arrival_window_s"])
        self.nseg = int(cfg["observation"]["occupancy_segments"])
        self.lane_width = float(cfg["network"]["lane_width_m"])
        self.vtype_width = {k: float(v["width_m"]) for k, v in cfg["vehicle_types"].items()}
        self.vtype_len = {k: float(v["length_m"]) for k, v in cfg["vehicle_types"].items()}
        self.lane_to_group: dict[str, tuple[str, str, str]] = {}
        self.lane_len: dict[str, float] = {}
        self.group_links: dict[tuple[str, str, str], list[int]] = {}
        self.group_lanes: dict[tuple[str, str, str], list[int]] = {}
        self.lane_edge: dict[str, str] = {}
        for jid, tm in tls_meta.items():
            for side, app in tm["approaches"].items():
                edge = app["edge"]
                for gname, grp in app["groups"].items():
                    key = (jid, side, gname)
                    self.group_links[key] = [int(x) for x in grp["link_indices"]]
                    self.group_lanes[key] = [int(x) for x in grp["lanes"]]
                    for lane in grp["lanes"]:
                        lane_id = f"{edge}_{lane}"
                        self.lane_to_group[lane_id] = key
                        self.lane_edge[lane_id] = edge
                        self.lane_len[lane_id] = float(traci.lane.getLength(lane_id))
        self.prev_zone_ids: set[str] = set()
        self.arrivals: dict[tuple[str, str, str], deque[tuple[float, float]]] = defaultdict(deque)
        self.red_since: dict[tuple[str, str, str], float | None] = {
            k: None for k in self.group_links}
        self.last: list[NodeObservation] = []
        self.zone_ids_by_lane: dict[str, set[str]] = {}
        self.prev_zone_by_lane: dict[str, set[str]] = {}
        self.occupancy_area: dict[str, float] = {}
        self._schema_written = False

    def _pcu(self, vtype: str) -> float:
        return self.pcu.get(vtype, 1.0)

    def _seg_overlaps(self, rear: float, front: float) -> list[float]:
        seg_len = self.zone / self.nseg
        out = []
        for i in range(self.nseg):
            lo, hi = i * seg_len, (i + 1) * seg_len
            out.append(max(0.0, min(front, hi) - max(rear, lo)))
        return out

    def update(self, t: float, write_path: Path | None = None,
               write: bool = False) -> list[NodeObservation]:
        previous_zone_by_lane = self.zone_ids_by_lane
        # Accumulators
        stats: dict[tuple[str, str, str], dict[str, Any]] = {}
        for key in self.group_links:
            stats[key] = {
                "queue_pcu": 0.0, "n_car": 0, "n_motorbike": 0, "n_bus": 0,
                "occ": [0.0] * self.nseg, "bus_waiting": 0,
                "head_dist": None, "head_wait": 0.0,
                "bus_head_dist": None, "bus_head_wait": 0.0,
            }
        in_zone_ids: set[str] = set()
        zone_by_lane: dict[str, set[str]] = defaultdict(set)
        occ_area_edge: dict[str, float] = defaultdict(float)

        for lane_id, key in self.lane_to_group.items():
            jid, side, gname = key
            edge = self.lane_edge[lane_id]
            lane_len = self.lane_len[lane_id]
            try:
                ids = traci.lane.getLastStepVehicleIDs(lane_id)
            except traci.TraCIException:
                ids = []
            for vid in ids:
                try:
                    pos = float(traci.vehicle.getLanePosition(vid))
                    vtype = traci.vehicle.getTypeID(vid)
                    speed = float(traci.vehicle.getSpeed(vid))
                    width = self.vtype_width.get(vtype, 1.8)
                    length = self.vtype_len.get(vtype, 4.5)
                except traci.TraCIException:
                    continue
                dist_front = lane_len - pos
                if dist_front < -1e-6 or dist_front > self.zone:
                    continue
                in_zone_ids.add(vid)
                zone_by_lane[lane_id].add(vid)
                dist_rear = dist_front + length
                overlaps = self._seg_overlaps(max(0.0, dist_front), min(self.zone, dist_rear))
                st = stats[key]
                for i, ov in enumerate(overlaps):
                    st["occ"][i] += ov * width
                occ_area_edge[edge] += sum(overlaps) * width
                if speed < self.queue_v:
                    st["queue_pcu"] += self._pcu(vtype)
                    if vtype in ("car", "motorbike", "bus"):
                        st[f"n_{vtype}"] += 1
                    wait = float(traci.vehicle.getAccumulatedWaitingTime(vid))
                    if st["head_dist"] is None or dist_front < st["head_dist"]:
                        st["head_dist"] = dist_front
                        st["head_wait"] = wait
                    if vtype == "bus":
                        st["bus_waiting"] += 1
                        if st["bus_head_dist"] is None or dist_front < st["bus_head_dist"]:
                            st["bus_head_dist"] = dist_front
                            st["bus_head_wait"] = wait
                if vid not in self.prev_zone_ids:
                    self.arrivals[key].append((t, self._pcu(vtype)))

        # Sliding-window arrivals
        cutoff = t - self.window
        for key, dq in self.arrivals.items():
            while dq and dq[0][0] <= cutoff:
                dq.popleft()

        # Signal state strings for group red elapsed
        tl_states: dict[str, str] = {}
        for jid in self.tls_meta:
            try:
                tl_states[jid] = traci.trafficlight.getRedYellowGreenState(jid)
            except traci.TraCIException:
                tl_states[jid] = ""

        nodes: list[NodeObservation] = []
        seg_len = self.zone / self.nseg
        for jid in sorted(self.tls_meta):
            tm = self.tls_meta[jid]
            groups_out: list[GroupObservation] = []
            link_occ: dict[str, float] = {}
            for side, app in tm["approaches"].items():
                edge = app["edge"]
                n_lanes = float(self.meta["edges"][edge]["num_lanes"])
                link_occ[edge] = min(1.5, occ_area_edge.get(edge, 0.0) /
                                     (self.zone * self.lane_width * n_lanes))
                for gname in sorted(app["groups"], key=lambda g: GROUP_ORDER.get(g, 9)):
                    key = (jid, side, gname)
                    st = stats[key]
                    lks = self.group_links[key]
                    state = tl_states.get(jid, "")
                    has_green = any(i < len(state) and state[i] in "Gg" for i in lks)
                    if has_green:
                        self.red_since[key] = None
                        red_elapsed = 0.0
                    else:
                        if self.red_since[key] is None:
                            self.red_since[key] = t
                        red_elapsed = max(0.0, t - float(self.red_since[key]))
                    arr = sum(x[1] for x in self.arrivals[key]) / max(self.window, 1e-9)
                    group_lanes = self.group_lanes[key]
                    occs = []
                    for i, ov in enumerate(st["occ"]):
                        denom = seg_len * self.lane_width
                        occs.append(min(1.5, ov / max(denom, 1e-9)))
                    groups_out.append(GroupObservation(
                        approach=side, group=gname, lanes=group_lanes,
                        queue_pcu=round(float(st["queue_pcu"]), 4),
                        n_car=int(st["n_car"]), n_motorbike=int(st["n_motorbike"]),
                        n_bus=int(st["n_bus"]),
                        arrivals_pcu_s=round(float(arr), 4),
                        head_wait_s=round(float(st["head_wait"]), 2),
                        red_elapsed_s=round(float(red_elapsed), 2),
                        occupancy=round(float(sum(occs) / max(1, len(occs))), 4),
                        occupancy_near=round(occs[0], 4),
                        occupancy_mid=round(occs[1], 4) if len(occs) > 1 else 0.0,
                        occupancy_far=round(occs[2], 4) if len(occs) > 2 else 0.0,
                        bus_waiting=int(st["bus_waiting"]),
                        bus_head_wait_s=round(float(st["bus_head_wait"]), 2),
                    ))
            sig_obs = self.signal_observers[jid].observe(t)
            phase_idx = int(sig_obs.get("sumo_phase_index", -1))
            names = tm.get("phase_names", [])
            if 0 <= phase_idx < len(names):
                sig_obs["phase_name"] = names[phase_idx]
            nodes.append(NodeObservation(
                sim_time_s=round(float(t), 1), junction_id=jid, signal=sig_obs,
                groups=groups_out, link_occupancy_uv={
                    k: round(float(v), 4) for k, v in link_occ.items()},
            ))
        self.prev_zone_ids = in_zone_ids
        self.prev_zone_by_lane = previous_zone_by_lane
        self.zone_ids_by_lane = zone_by_lane
        self.last = nodes
        if write and write_path is not None:
            write_path.parent.mkdir(parents=True, exist_ok=True)
            with write_path.open("a", encoding="utf-8") as fh:
                for node in nodes:
                    fh.write(json.dumps(asdict(node), ensure_ascii=False) + "\n")
        return nodes


class DetectorComparator:
    """Compare TraCI zone membership against SUMO laneAreaDetectors."""

    def __init__(self, cfg: dict[str, Any], tls_meta: dict[str, Any], path: Path,
                 junction: str | None = None, side: str = "N"):
        self.cfg = cfg
        self.tls_meta = tls_meta
        self.path = path
        self.junction = junction or sorted(tls_meta)[0]
        self.side = side
        self.samples = 0
        self.abs_count_error = 0
        self.id_mismatch_samples = 0
        self.lane_count_exact = 0
        self.lane_count_within1 = 0
        self.lane_mb_exact = 0
        self.max_abs_count_error = 0
        self.max_mb_abs_error = 0
        self.traci_veh_s = 0
        self.e2_veh_s = 0
        self.traci_mb_s = 0
        self.e2_mb_s = 0
        self.approach_samples = 0
        self.approach_abs_count_error = 0
        self.approach_id_mismatch_samples = 0
        self.approach_mb_abs_error = 0
        self.interval_samples = 0
        self.interval_abs_count_error = 0
        self.interval_id_mismatch_samples = 0
        self.interval_mb_abs_error = 0
        self._fh = path.open("w", newline="", encoding="utf-8")
        self._w = csv.writer(self._fh)
        self._w.writerow(["time_s", "junction", "side", "lane", "traci_count",
                          "previous_count", "e2_count", "traci_motorbikes",
                          "e2_motorbikes", "missing_in_e2", "extra_in_e2",
                          "traci_ids", "e2_ids"])

    def _is_mb(self, vid: str) -> bool:
        try:
            return traci.vehicle.getTypeID(vid) == "motorbike"
        except traci.TraCIException:
            return False

    def record(self, t: float, extractor: StateExtractor) -> None:
        app = self.tls_meta[self.junction]["approaches"].get(self.side)
        if not app:
            return
        edge = app["edge"]
        approach_now: set[str] = set()
        approach_prev: set[str] = set()
        approach_e2: set[str] = set()
        for gname, grp in sorted(app["groups"].items()):
            for lane in grp["lanes"]:
                lane_id = f"{edge}_{lane}"
                det_id = f"e2_{self.junction}_{self.side}_{lane}"
                # TraCI reports the state after the step; e2 reports the
                # interval that just ended. Keep both snapshots so the
                # interval-level comparison is like-for-like.
                traci_ids = set(extractor.zone_ids_by_lane.get(lane_id, set()))
                prev_ids = set(extractor.prev_zone_by_lane.get(lane_id, set()))
                approach_now |= traci_ids
                approach_prev |= prev_ids
                try:
                    e2_ids = set(traci.lanearea.getLastStepVehicleIDs(det_id))
                except traci.TraCIException:
                    continue
                approach_e2 |= e2_ids
                t_mb = sum(1 for v in traci_ids if self._is_mb(v))
                e_mb = sum(1 for v in e2_ids if self._is_mb(v))
                missing = sorted(traci_ids - e2_ids)
                extra = sorted(e2_ids - traci_ids)
                count_err = abs(len(traci_ids) - len(e2_ids))
                mb_err = abs(t_mb - e_mb)
                self.samples += 1
                self.abs_count_error += count_err
                self.max_abs_count_error = max(self.max_abs_count_error, count_err)
                self.max_mb_abs_error = max(self.max_mb_abs_error, mb_err)
                self.lane_count_exact += int(count_err == 0)
                self.lane_count_within1 += int(count_err <= 1)
                self.lane_mb_exact += int(mb_err == 0)
                self.traci_veh_s += len(traci_ids)
                self.e2_veh_s += len(e2_ids)
                self.traci_mb_s += t_mb
                self.e2_mb_s += e_mb
                if missing or extra:
                    self.id_mismatch_samples += 1
                self._w.writerow([
                    f"{t:.1f}", self.junction, self.side, lane,
                    len(traci_ids), len(prev_ids), len(e2_ids), t_mb, e_mb,
                    " ".join(missing), " ".join(extra),
                    " ".join(sorted(traci_ids)), " ".join(sorted(e2_ids)),
                ])
        # A lane-area detector can still report a vehicle that left the lane
        # during the step, so its interval is bounded by the t-1 and t
        # snapshots. Compare that union at approach level.
        approach_interval = approach_now | approach_prev
        t_mb = sum(1 for v in approach_now if self._is_mb(v))
        e_mb = sum(1 for v in approach_e2 if self._is_mb(v))
        self.approach_samples += 1
        self.approach_abs_count_error += abs(len(approach_now) - len(approach_e2))
        self.approach_mb_abs_error += abs(t_mb - e_mb)
        if approach_now != approach_e2:
            self.approach_id_mismatch_samples += 1
        i_mb = sum(1 for v in approach_interval if self._is_mb(v))
        self.interval_samples += 1
        self.interval_abs_count_error += abs(len(approach_interval) - len(approach_e2))
        self.interval_mb_abs_error += abs(i_mb - e_mb)
        if approach_interval != approach_e2:
            self.interval_id_mismatch_samples += 1

    def close(self) -> dict[str, Any]:
        self._fh.close()
        return {
            "lane_samples": self.samples,
            "lane_abs_count_error": self.abs_count_error,
            "lane_id_mismatch_samples": self.id_mismatch_samples,
            "lane_mean_abs_count_error": (self.abs_count_error / self.samples
                                          if self.samples else 0.0),
            "lane_count_exact_samples": self.lane_count_exact,
            "lane_count_within1_samples": self.lane_count_within1,
            "lane_mb_exact_samples": self.lane_mb_exact,
            "max_abs_count_error": self.max_abs_count_error,
            "max_motorbike_abs_error": self.max_mb_abs_error,
            "traci_vehicle_seconds": self.traci_veh_s,
            "e2_vehicle_seconds": self.e2_veh_s,
            "traci_motorbike_seconds": self.traci_mb_s,
            "e2_motorbike_seconds": self.e2_mb_s,
            "approach_samples": self.approach_samples,
            "approach_abs_count_error": self.approach_abs_count_error,
            "approach_id_mismatch_samples": self.approach_id_mismatch_samples,
            "approach_mean_abs_count_error": (
                self.approach_abs_count_error / self.approach_samples
                if self.approach_samples else 0.0),
            "approach_motorbike_abs_error": self.approach_mb_abs_error,
            "interval_samples": self.interval_samples,
            "interval_abs_count_error": self.interval_abs_count_error,
            "interval_id_mismatch_samples": self.interval_id_mismatch_samples,
            "interval_mean_abs_count_error": (
                self.interval_abs_count_error / self.interval_samples
                if self.interval_samples else 0.0),
            "interval_motorbike_abs_error": self.interval_mb_abs_error,
        }
