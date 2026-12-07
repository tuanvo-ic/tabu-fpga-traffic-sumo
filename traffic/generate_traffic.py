#!/usr/bin/env python
"""Generate deterministic mixed-traffic demand for a network/scenario/seed.

Routes are explicit vehicles (not flows) so the same seed produces identical
departure lists. Bus departures use a fixed headway; cars/motorbikes use a
Poisson process. PCU is *not* used by SUMO, only by demand summaries and metrics.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.config import load_config, pcu_maps, project_path, read_json, write_json  # noqa: E402

SIDES = ("N", "E", "S", "W")
OPPOSITE = {"N": "S", "S": "N", "E": "W", "W": "E"}
RIGHT = {"N": "W", "W": "S", "S": "E", "E": "N"}
LEFT = {"N": "E", "E": "S", "S": "W", "W": "N"}
TARGET = {"right": RIGHT, "straight": OPPOSITE, "left": LEFT}


def network_for_scenario(cfg: dict[str, Any], topology: str, scenario: str) -> str:
    sc = cfg["traffic"]["scenarios"][scenario]
    if sc.get("link_length_override_m") is not None:
        if topology == "grid2x2":
            return "grid2x2_L120"
        if topology == "single":
            return "single_L120"
    return topology


def _rng(*parts: Any) -> random.Random:
    raw = "|".join(str(p) for p in parts).encode("utf-8")
    digest = hashlib.sha256(raw).digest()
    return random.Random(int.from_bytes(digest[:8], "big"))


def _weighted_choice(rng: random.Random, options: list[tuple[str, float]]) -> str:
    total = sum(w for _, w in options)
    if total <= 0:
        return options[0][0]
    x = rng.random() * total
    acc = 0.0
    for name, weight in options:
        acc += weight
        if x <= acc:
            return name
    return options[-1][0]


def _choose_route(cfg: dict[str, Any], meta: dict[str, Any], entry: dict[str, Any],
                  turns: dict[str, float], rng: random.Random,
                  phase_lookup: dict[tuple[str, str], int], pcu: dict[str, float],
                  vtype: str, phase_demand: dict[str, dict[str, float]]) -> list[str]:
    route = [entry["edge"]]
    jid = entry["junction"]
    side = entry["side"]
    visited = {jid}
    max_steps = int(cfg["traffic"]["max_route_steps"])
    for step in range(max_steps):
        movements = ["left", "straight", "right"]
        if int(meta["phase_count"]) == 2 or int(meta["phase_count"]) == 1:
            movements = ["straight"]
        options: list[tuple[dict[str, Any], float]] = []
        for movement in movements:
            target_side = TARGET[movement][side]
            sd = meta["junctions"][jid]["sides"][target_side]
            options.append(({
                "movement": movement, "target_side": target_side,
                "edge": sd["outgoing"], "neighbor": sd["neighbor"],
            }, float(turns.get(movement, 0.0))))
        # Prefer leaving the network over driving around an already visited loop.
        boundary_options = [o for o in options if o[0]["neighbor"] is None and o[1] > 0]
        unvisited = [o for o in options if o[0]["neighbor"] not in visited and o[1] > 0]
        pool = unvisited or boundary_options or [o for o in options if o[1] > 0] or options
        chosen_name = _weighted_choice(rng, [(str(i), w) for i, (_, w) in enumerate(pool)])
        chosen = pool[int(chosen_name)][0]
        phase = phase_lookup.get((side, chosen["movement"]))
        if phase is not None:
            phase_demand.setdefault(jid, {}).setdefault(str(phase), 0.0)
            phase_demand[jid][str(phase)] += float(pcu[vtype])
        route.append(chosen["edge"])
        if chosen["neighbor"] is None:
            break
        jid = chosen["neighbor"]
        side = OPPOSITE[chosen["target_side"]]
        visited.add(jid)
    return route


def _phase_lookup(cfg: dict[str, Any], phase_count: int) -> dict[tuple[str, str], int]:
    out: dict[tuple[str, str], int] = {}
    for pd in cfg["signal"][f"phase_defs_{phase_count}"]:
        for side in pd["sides"]:
            for movement in pd["movements"]:
                out[(str(side), str(movement))] = int(pd["green_index"])
    return out


def _route_edges_text(edges: list[str]) -> str:
    return " ".join(edges)


def generate(cfg: dict[str, Any], topology: str, scenario: str, seed: int,
             force: bool = False) -> dict[str, Any]:
    net_name = network_for_scenario(cfg, topology, scenario)
    net_dir = project_path(cfg, "networks", "out", net_name)
    meta = read_json(net_dir / "meta.json")
    sc = cfg["traffic"]["scenarios"][scenario]
    periods = sc.get("periods") or [{
        "begin_s": 0, "end_s": int(cfg["simulation"]["end_time_s"]),
        "rate_scale": 1.0, "turns": cfg["traffic"]["turn_rates_default"],
    }]
    pcu, _persons = pcu_maps(cfg)
    phase_lookup = _phase_lookup(cfg, int(meta["phase_count"]))
    outdir = project_path(cfg, "traffic", "out")
    outdir.mkdir(parents=True, exist_ok=True)
    rou_path = outdir / f"{net_name}_{scenario}_seed{seed}.rou.xml"
    demand_path = outdir / f"{net_name}_{scenario}_seed{seed}_demand.json"
    if rou_path.is_file() and demand_path.is_file() and not force:
        return {"route_file": str(rou_path), "demand_file": str(demand_path),
                "network": net_name, "cached": True}

    vehicles: list[dict[str, Any]] = []
    phase_demand: dict[str, dict[str, float]] = {}
    shares = {k: float(v["share"]) for k, v in cfg["vehicle_types"].items()}
    if abs(sum(shares.values()) - 1.0) > 1e-6:
        raise ValueError(f"vType shares must sum to 1.0, got {sum(shares.values())}")
    bus_stops_enabled = bool(cfg["traffic"]["bus_stop_enabled"])

    for pidx, period in enumerate(periods):
        begin = int(period["begin_s"])
        end = int(period["end_s"])
        turns = period.get("turns") or cfg["traffic"]["turn_rates_default"]
        rate_scale = float(period.get("rate_scale", 1.0))
        for entry in meta["entries"]:
            axis_mult = float(sc.get("axis_scale", 1.0)) if entry["side"] in sc.get("major_axis_sides", []) else 1.0
            total_vph = float(sc["base_vph_per_entry"]) * axis_mult * rate_scale
            if total_vph <= 0 or end <= begin:
                continue
            for vtype, share in shares.items():
                rate_vph = total_vph * share
                if rate_vph <= 0:
                    continue
                rng = _rng(seed, scenario, net_name, pidx, entry["edge"], vtype)
                departures: list[float] = []
                if vtype == "bus":
                    # Fixed bus headway, with a deterministic offset per origin/period.
                    headway = 3600.0 / rate_vph
                    t = begin + rng.uniform(0.0, headway)
                    while t < end:
                        departures.append(t)
                        t += headway
                    if not departures and begin < end:
                        departures.append(min(end - 0.1, begin + (end - begin) / 2))
                else:
                    t = begin + rng.uniform(0.0, min(30.0, max(0.1, 3600.0 / rate_vph)))
                    while t < end:
                        departures.append(t)
                        t += rng.expovariate(rate_vph / 3600.0)
                for n, depart in enumerate(departures):
                    rid = _rng(seed, scenario, net_name, pidx, entry["edge"], vtype, n)
                    route = _choose_route(cfg, meta, entry, turns, rid, phase_lookup,
                                          pcu, vtype, phase_demand)
                    vid = f"{net_name}_{scenario}_s{seed}_{entry['edge']}_{vtype}_{pidx}_{n:06d}"
                    attrs: dict[str, str] = {
                        "id": vid, "type": vtype, "depart": f"{depart:.2f}",
                        "departLane": str(cfg["traffic"]["depart_lane"]),
                        "departSpeed": str(cfg["traffic"]["depart_speed"]),
                    }
                    if bus_stops_enabled and vtype == "bus":
                        attrs["departLane"] = "0"
                    vehicles.append({
                        "id": vid, "type": vtype, "depart": depart,
                        "attrs": attrs, "route": route,
                        "stop": f"bs_{entry['edge']}" if bus_stops_enabled and vtype == "bus" else None,
                    })

    vehicles.sort(key=lambda v: (v["depart"], v["id"]))
    root = ET.Element("routes")
    for v in vehicles:
        veh = ET.SubElement(root, "vehicle", v["attrs"])
        ET.SubElement(veh, "route", {"edges": _route_edges_text(v["route"])})
        if v["stop"]:
            ET.SubElement(veh, "stop", {
                "busStop": v["stop"],
                "duration": str(cfg["traffic"]["bus_stop_dwell_s"]),
            })
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(rou_path, encoding="utf-8", xml_declaration=True)

    demand = {
        "network": net_name, "scenario": scenario, "seed": seed,
        "periods": periods,
        "n_vehicles": len(vehicles),
        "by_type": {k: sum(1 for v in vehicles if v["type"] == k) for k in shares},
        "phase_demand_pcu": phase_demand,
        "turns": cfg["traffic"]["turn_rates_default"],
        "pcu": pcu,
    }
    write_json(demand_path, demand)
    print(f"[{net_name} {scenario} seed={seed}] vehicles={len(vehicles)} "
          f"by_type={demand['by_type']}")
    return {"route_file": str(rou_path), "demand_file": str(demand_path),
            "network": net_name, "cached": False, "n_vehicles": len(vehicles)}


def write_bus_stops(cfg: dict[str, Any], net_name: str) -> Path | None:
    if not cfg["traffic"]["bus_stop_enabled"]:
        return None
    meta = read_json(project_path(cfg, "networks", "out", net_name, "meta.json"))
    zone = float(cfg["traffic"].get("bus_stop_dwell_s", 0))
    root = ET.Element("additional")
    for entry in meta["entries"]:
        lane_id = f"{entry['edge']}_0"
        # Stop 40-60 m upstream of the stop line on the bus/right lane.
        start = max(0.0, float(meta["boundary_length_m"]) - 60.0)
        end = min(float(meta["boundary_length_m"]) - 35.0, start + 20.0)
        ET.SubElement(root, "busStop", {
            "id": f"bs_{entry['edge']}", "lane": lane_id,
            "startPos": f"{start:.1f}", "endPos": f"{end:.1f}",
            "friendlyPos": "true", "name": f"bus stop {entry['edge']}",
            "lines": "bus",
        })
    out = project_path(cfg, "traffic", "bus_stops.add.xml")
    _ = zone
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(out, encoding="utf-8", xml_declaration=True)
    return out


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topology", default="grid2x2")
    ap.add_argument("--scenario", default="SC1")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--force", action="store_true")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    cfg = load_config()
    generate(cfg, args.topology, args.scenario, args.seed, args.force)
    net = network_for_scenario(cfg, args.topology, args.scenario)
    write_bus_stops(cfg, net)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
