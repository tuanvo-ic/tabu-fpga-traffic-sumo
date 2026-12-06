#!/usr/bin/env python
"""Generate reproducible SUMO networks and automatic 4-phase signal plans.

The script writes:
  networks/out/<name>/{nodes.nod.xml,edges.edg.xml,connections.con.xml,<name>.net.xml}
  networks/out/<name>/{signals.add.xml,detectors.add.xml,meta.json,tls_meta.json}
  networks/out/<name>/lane_movements.csv, conflict_report.txt

Signal states are derived from SUMO linkIndex values, never typed by hand.
"""
from __future__ import annotations

import argparse
import csv
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.config import (ensure_sumo_tools, load_config, netconvert_binary,  # noqa: E402
                        project_path, write_json)

ensure_sumo_tools()
import sumolib  # noqa: E402

SIDES = ("N", "E", "S", "W")
OPPOSITE = {"N": "S", "S": "N", "E": "W", "W": "E"}
RIGHT = {"N": "W", "W": "S", "S": "E", "E": "N"}
LEFT = {"N": "E", "E": "S", "S": "W", "W": "N"}
DELTA = {"N": (-1, 0), "E": (0, 1), "S": (1, 0), "W": (0, -1)}


def _indent_write(root: ET.Element, path: Path) -> None:
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def _jid(row: int, col: int) -> str:
    return f"J{row}{col}"


def _layout(kind: str, rows: int, cols: int, length: float) -> dict[str, Any]:
    junctions: dict[str, dict[str, Any]] = {}
    for r in range(rows):
        for c in range(cols):
            jid = _jid(r, c)
            junctions[jid] = {
                "id": jid, "row": r, "col": c,
                "x": c * length, "y": -r * length, "sides": {},
            }
    for jid, info in junctions.items():
        for side in SIDES:
            dr, dc = DELTA[side]
            nr, nc = info["row"] + dr, info["col"] + dc
            neighbor = _jid(nr, nc) if 0 <= nr < rows and 0 <= nc < cols else None
            info["sides"][side] = {
                "neighbor": neighbor,
                "incoming": None,
                "outgoing": None,
                "boundary_node": None if neighbor else f"B_{jid}_{side}",
            }
    return junctions


def _movement_targets() -> dict[str, str]:
    return {"right": RIGHT, "straight": OPPOSITE, "left": LEFT}


def build_model(cfg: dict[str, Any], name: str, kind: str, rows: int, cols: int,
                length: float, phase_count: int) -> Path:
    outdir = project_path(cfg, "networks", "out", name)
    outdir.mkdir(parents=True, exist_ok=True)
    net_cfg = cfg["network"]
    in_lanes = int(net_cfg[f"approach_lanes_{phase_count}ph"])
    out_lanes = int(net_cfg[f"outgoing_lanes_{phase_count}ph"])
    speed = float(net_cfg["speed_limit_mps"])
    width = float(net_cfg["lane_width_m"])
    boundary_length = float(net_cfg["boundary_length_m"])
    junctions = _layout(kind, rows, cols, length)

    # Directed edge registry. Internal edges are named from source to target;
    # every junction owns its incoming/outgoing mapping in meta.json.
    edges: dict[str, dict[str, Any]] = {}
    for jid, info in junctions.items():
        for side in SIDES:
            sd = info["sides"][side]
            neighbor = sd["neighbor"]
            if neighbor is None:
                in_id = f"{jid}_{side}_in"
                out_id = f"{jid}_{side}_out"
                edges[in_id] = {
                    "id": in_id, "from": sd["boundary_node"], "to": jid,
                    "num_lanes": in_lanes, "speed": speed, "width": width,
                    "length": boundary_length, "type": "entry",
                }
                edges[out_id] = {
                    "id": out_id, "from": jid, "to": sd["boundary_node"],
                    "num_lanes": out_lanes, "speed": speed, "width": width,
                    "length": boundary_length, "type": "exit",
                }
                sd["incoming"] = in_id
                sd["outgoing"] = out_id
            else:
                out_id = f"E_{jid}_{neighbor}"
                edges[out_id] = {
                    "id": out_id, "from": jid, "to": neighbor,
                    "num_lanes": out_lanes, "speed": speed, "width": width,
                    "length": length, "type": "internal",
                }
                sd["outgoing"] = out_id
    # Incoming mapping for internal edges is the reverse directed edge.
    for jid, info in junctions.items():
        for side in SIDES:
            sd = info["sides"][side]
            if sd["neighbor"] is not None:
                sd["incoming"] = f"E_{sd['neighbor']}_{jid}"

    # ---- nodes ----
    nodes = ET.Element("nodes")
    for jid, info in junctions.items():
        ET.SubElement(nodes, "node", {
            "id": jid, "x": f"{info['x']:.2f}", "y": f"{info['y']:.2f}",
            "type": str(net_cfg["junction_node_type"]),
            "tlLayout": "opposites",
        })
    for jid, info in junctions.items():
        for side in SIDES:
            sd = info["sides"][side]
            if sd["neighbor"] is None:
                dr, dc = DELTA[side]
                ET.SubElement(nodes, "node", {
                    "id": sd["boundary_node"],
                    "x": f"{info['x'] + dc * boundary_length:.2f}",
                    "y": f"{info['y'] - dr * boundary_length:.2f}",
                    "type": str(net_cfg["boundary_node_type"]),
                })
    _indent_write(nodes, outdir / "nodes.nod.xml")

    # ---- edges ----
    edge_root = ET.Element("edges")
    for e in edges.values():
        ET.SubElement(edge_root, "edge", {
            "id": e["id"], "from": e["from"], "to": e["to"],
            "numLanes": str(e["num_lanes"]), "speed": f"{e['speed']:.2f}",
            "width": f"{e['width']:.2f}", "priority": "1",
            "length": f"{e['length']:.2f}",
        })
    _indent_write(edge_root, outdir / "edges.edg.xml")

    # ---- connections ----
    targets = _movement_targets()
    all_allow = " ".join(net_cfg["connection_all_allow"])
    bus_allow = " ".join(net_cfg["straight_bus_connection_allow"])
    conn_root = ET.Element("connections")
    conn_specs: list[dict[str, Any]] = []
    for jid, info in junctions.items():
        for side in SIDES:
            in_edge = info["sides"][side]["incoming"]
            def add_conn(lane: int, movement: str, allow: str) -> None:
                target_side = targets[movement][side]
                to_edge = info["sides"][target_side]["outgoing"]
                if movement == "right":
                    to_lane = 0
                elif movement == "left":
                    to_lane = max(0, out_lanes - 1)
                else:
                    to_lane = min(lane, out_lanes - 1)
                attrs = {
                    "from": in_edge, "to": to_edge,
                    "fromLane": str(lane), "toLane": str(to_lane),
                }
                if allow:
                    attrs["allow"] = allow
                ET.SubElement(conn_root, "connection", attrs)
                conn_specs.append({
                    "junction": jid, "approach": side, "from_edge": in_edge,
                    "lane": lane, "movement": movement, "to_edge": to_edge,
                    "allow": allow,
                })
            if phase_count == 4:
                add_conn(0, "right", all_allow)
                add_conn(0, "straight", bus_allow)
                add_conn(1, "straight", all_allow)
                add_conn(2, "left", all_allow)
            else:
                add_conn(0, "straight", all_allow)
    _indent_write(conn_root, outdir / "connections.con.xml")

    net_file = outdir / f"{name}.net.xml"
    cmd = [
        netconvert_binary(),
        "--node-files", str(outdir / "nodes.nod.xml"),
        "--edge-files", str(outdir / "edges.edg.xml"),
        "--connection-files", str(outdir / "connections.con.xml"),
        "--output-file", str(net_file),
        "--tls.default-type", "static",
    ]
    for arg in net_cfg.get("netconvert_extra_args", []):
        cmd.append(str(arg))
    proc = subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True)
    (outdir / "netconvert.log").write_text(
        (proc.stdout or "") + "\n" + (proc.stderr or ""), encoding="utf-8")
    if proc.returncode != 0:
        raise RuntimeError(f"netconvert failed for {name}; see {outdir/'netconvert.log'}")
    if not net_file.is_file():
        raise RuntimeError(f"netconvert produced no net file: {net_file}")

    meta = _analyse_network(cfg, name, kind, phase_count, length, boundary_length,
                            junctions, edges, conn_specs, net_file, outdir)
    _write_vehicle_types(cfg)
    return outdir


def _normalise_dir(direction: str) -> str:
    if direction in ("l", "L"):
        return "left"
    if direction in ("r", "R"):
        return "right"
    if direction in ("s", "t"):
        return "straight"
    return "unknown"


def _embed_vietnamese_tls(net_root: ET.Element,
                          embedded: dict[str, list[dict[str, Any]]],
                          sig_cfg: dict[str, Any], slots: int) -> None:
    """Replace netconvert's default TLS with a full green/yellow/red cycle.

    The additional signals.add.xml keeps the FSM and actuated programs.  This
    embedded program is what a user sees when opening the .net.xml directly.
    """
    total_green = float(sig_cfg["fixed_time"]["cycle_green_total_s"])
    green_min = float(sig_cfg["min_green_s"])
    green_max = float(sig_cfg["max_green_s"])
    yellow = float(sig_cfg["yellow_s"])
    all_red = float(sig_cfg["all_red_s"])
    for tl in net_root.findall("tlLogic"):
        jid = tl.get("id")
        if jid not in embedded:
            continue
        phases = embedded[jid]
        n_green = max(1, len(phases) // slots)
        green_dur = min(green_max, max(green_min, total_green / n_green))
        for child in list(tl):
            tl.remove(child)
        tl.set("type", "static")
        tl.set("programID", "vietnam_default")
        tl.set("offset", "0")
        for p in phases:
            if p["kind"] == "green":
                duration = green_dur
            elif p["kind"] == "yellow":
                duration = yellow
            else:
                duration = all_red
            ET.SubElement(tl, "phase", {
                "duration": f"{duration:.0f}", "state": p["state"],
                "name": p["name"],
            })


def _analyse_network(cfg: dict[str, Any], name: str, kind: str, phase_count: int,
                     length: float, boundary_length: float,
                     junctions: dict[str, Any], edges: dict[str, Any],
                     conn_specs: list[dict[str, Any]], net_file: Path,
                     outdir: Path) -> dict[str, Any]:
    net = sumolib.net.readNet(str(net_file), withInternal=True)
    net_cfg = cfg["network"]
    sig_cfg = cfg["signal"]
    phase_defs = sig_cfg[f"phase_defs_{phase_count}"]
    phase_lookup: dict[tuple[str, str], int] = {}
    phase_names: dict[int, str] = {}
    for pd in phase_defs:
        gi = int(pd["green_index"])
        phase_names[gi] = str(pd["name"])
        for side in pd["sides"]:
            for movement in pd["movements"]:
                phase_lookup[(str(side), str(movement))] = gi
    slots = int(sig_cfg["phase_slots_per_green"])
    hold = float(sig_cfg["fsm_hold_duration_s"])

    # Map every incoming edge to (junction, approach side).
    edge_side: dict[str, tuple[str, str]] = {}
    for jid, info in junctions.items():
        for side in SIDES:
            edge_side[info["sides"][side]["incoming"]] = (jid, side)

    allow_lookup = {
        (s["from_edge"], int(s["lane"]), s["to_edge"]): str(s["allow"])
        for s in conn_specs
    }
    net_root = ET.parse(net_file).getroot()
    tl_conns: dict[str, list[ET.Element]] = {}
    for xc in net_root.findall("connection"):
        tlid = xc.get("tl")
        if tlid:
            tl_conns.setdefault(tlid, []).append(xc)
    lane_rows: list[dict[str, Any]] = []
    tls_meta: dict[str, Any] = {}
    embedded_phases: dict[str, list[dict[str, Any]]] = {}
    signal_root = ET.Element("additional")
    for jid in sorted(junctions):
        connections = tl_conns.get(jid, [])
        max_idx = -1
        movement_links: dict[tuple[str, str], list[int]] = {}
        lane_links: dict[tuple[str, int], list[int]] = {}
        for xc in connections:
            from_edge = xc.get("from")
            to_edge = xc.get("to")
            jid2, side = edge_side[from_edge]
            if jid2 != jid:
                continue
            lane = int(xc.get("fromLane"))
            movement = _normalise_dir(xc.get("dir", ""))
            if movement == "unknown":
                raise RuntimeError(f"Unknown connection direction {xc.get('dir')} at {jid}")
            idx = int(xc.get("linkIndex"))
            idx2 = xc.get("linkIndex2")
            indices = [idx]
            if idx2 is not None and int(idx2) >= 0:
                indices.append(int(idx2))
            max_idx = max(max_idx, *indices)
            movement_links.setdefault((side, movement), []).extend(indices)
            lane_links.setdefault((side, lane), []).extend(indices)
            gi = phase_lookup.get((side, movement))
            if gi is None:
                raise RuntimeError(f"No phase for {jid} {side} {movement}")
            lane_rows.append({
                "junction": jid, "approach": side, "lane": lane,
                "edge": from_edge, "to_edge": to_edge,
                "movement": movement,
                "allow": xc.get("allow") or allow_lookup.get((from_edge, lane, to_edge), ""),
                "link_index": idx, "link_index2": "" if idx2 is None else idx2,
                "green_phase": gi + 1,
                "phase_name": phase_names[gi],
            })

        if max_idx < 0:
            raise RuntimeError(f"Traffic light {jid} has no controlled links")
        n_states = max_idx + 1

        def make_state(active: set[int], char: str) -> str:
            return "".join(char if i in active else "r" for i in range(n_states))

        phase_states: list[dict[str, Any]] = []
        for pd in phase_defs:
            gi = int(pd["green_index"])
            active: set[int] = set()
            for side in pd["sides"]:
                for movement in pd["movements"]:
                    active.update(movement_links.get((str(side), str(movement)), []))
            if not active:
                raise RuntimeError(f"Empty green phase {pd['name']} at {jid}")
            green_state = make_state(active, "G")
            yellow_state = make_state(active, "y")
            red_state = "r" * n_states
            phase_states.extend([
                {"kind": "green", "name": str(pd["name"]), "state": green_state,
                 "green_index": gi, "active_links": sorted(active)},
                {"kind": "yellow", "name": f"{pd['name']}_YELLOW", "state": yellow_state,
                 "green_index": gi, "active_links": sorted(active)},
                {"kind": "all_red", "name": f"{pd['name']}_ALL_RED", "state": red_state,
                 "green_index": gi, "active_links": []},
            ])
        if len(phase_states) != len(phase_defs) * slots:
            raise RuntimeError("phase slot mismatch")
        embedded_phases[jid] = phase_states

        # Derive lane groups per approach from the actual connections.
        group_defs = [("bus_right", [0], ["right", "straight"]),
                      ("through", [1], ["straight"]),
                      ("left", [2], ["left"])]
        if phase_count == 2:
            group_defs = [("through", [0], ["straight"])]
        approaches: dict[str, Any] = {}
        for side in SIDES:
            side_groups: dict[str, Any] = {}
            for gname, glanes, gmov in group_defs:
                if any(lane >= int(net_cfg[f"approach_lanes_{phase_count}ph"]) for lane in glanes):
                    continue
                lks: list[int] = []
                for lane in glanes:
                    lks.extend(lane_links.get((side, lane), []))
                if not lks:
                    continue
                lkset = set(lks)
                movements = sorted({
                    m for m in gmov
                    if (side, m) in movement_links and
                    lkset.intersection(movement_links[(side, m)])
                })
                side_groups[gname] = {
                    "lanes": glanes,
                    "movements": movements,
                    "link_indices": sorted(lkset),
                    "green_indices": sorted({
                        phase_lookup[(side, m)] for m in movements
                        if (side, m) in phase_lookup
                    }),
                }
            approaches[side] = {
                "edge": junctions[jid]["sides"][side]["incoming"],
                "groups": side_groups,
            }

        tls_meta[jid] = {
            "id": jid,
            "program_fsm": sig_cfg["program_fsm_id"],
            "program_actuated": sig_cfg["program_actuated_id"],
            "n_links": n_states,
            "phase_names": [p["name"] for p in phase_states],
            "phase_kinds": [p["kind"] for p in phase_states],
            "phase_states": [p["state"] for p in phase_states],
            "green_indices": [int(pd["green_index"]) for pd in phase_defs],
            "approaches": approaches,
        }

        # Static FSM program: Python owns every switch, hence huge holds.
        fsm = ET.SubElement(signal_root, "tlLogic", {
            "id": jid, "type": "static", "programID": str(sig_cfg["program_fsm_id"]),
            "offset": "0",
        })
        for p in phase_states:
            ET.SubElement(fsm, "phase", {
                "duration": f"{hold:.0f}", "state": p["state"], "name": p["name"],
            })

        # Built-in SUMO actuated program, same green states + fixed transitions.
        act = ET.SubElement(signal_root, "tlLogic", {
            "id": jid, "type": "actuated",
            "programID": str(sig_cfg["program_actuated_id"]), "offset": "0",
        })
        for key in ("max_gap_s", "detector_gap_s", "passing_time_s"):
            param_key = key.replace("_s", "").replace("_", "-")
            ET.SubElement(act, "param", {"key": param_key, "value": str(sig_cfg["actuated"][key])})
        ET.SubElement(act, "param", {
            "key": "show-detectors", "value": str(sig_cfg["actuated"]["show_detectors"])})
        for p in phase_states:
            if p["kind"] == "green":
                ET.SubElement(act, "phase", {
                    "duration": f"{float(sig_cfg['max_green_s']):.0f}",
                    "minDur": f"{float(sig_cfg['min_green_s']):.0f}",
                    "maxDur": f"{float(sig_cfg['max_green_s']):.0f}",
                    "state": p["state"], "name": p["name"],
                })
            else:
                dur = float(sig_cfg["yellow_s"] if p["kind"] == "yellow" else sig_cfg["all_red_s"])
                ET.SubElement(act, "phase", {
                    "duration": f"{dur:.0f}", "state": p["state"], "name": p["name"],
                })
    _indent_write(signal_root, outdir / "signals.add.xml")

    # Embed a complete Vietnamese green -> yellow -> red cycle in the .net.xml
    # itself. Opening the net directly in SUMO-GUI then shows all three colours
    # instead of netconvert's green/yellow-only default.
    _embed_vietnamese_tls(net_root, embedded_phases, sig_cfg, slots)
    _indent_write(net_root, net_file)

    # ---- lane-area detectors (last 55 m of every approach lane) ----
    zone = float(cfg["observation"]["zone_length_m"])
    det_root = ET.Element("additional")
    for jid, info in sorted(junctions.items()):
        for side in SIDES:
            edge_id = info["sides"][side]["incoming"]
            edge = net.getEdge(edge_id)
            for lane in edge.getLanes():
                lane_len = float(lane.getLength())
                det_len = min(zone, max(0.1, lane_len - 0.1))
                ET.SubElement(det_root, "laneAreaDetector", {
                    "id": f"e2_{jid}_{side}_{lane.getIndex()}",
                    "lane": lane.getID(),
                    "pos": f"{max(0.0, lane_len - det_len):.2f}",
                    "length": f"{det_len:.2f}",
                    "freq": "1",
                    "file": str(project_path(cfg, "results", f"e2_{name}.xml")),
                    "friendlyPos": "true",
                })
    _indent_write(det_root, outdir / "detectors.add.xml")

    # ---- lane -> movement table ----
    lane_rows.sort(key=lambda r: (r["junction"], SIDES.index(r["approach"]),
                                  r["lane"], r["movement"]))
    with (outdir / "lane_movements.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(lane_rows[0].keys()))
        writer.writeheader()
        writer.writerows(lane_rows)

    # ---- metadata ----
    entries = []
    edge_types: dict[str, str] = {}
    for eid, e in edges.items():
        edge_types[eid] = e["type"]
    for jid, info in sorted(junctions.items()):
        for side in SIDES:
            sd = info["sides"][side]
            if sd["neighbor"] is None:
                entries.append({
                    "edge": sd["incoming"], "junction": jid, "side": side,
                    "boundary_node": sd["boundary_node"],
                })
    meta = {
        "name": name, "topology": kind, "rows": max(j["row"] for j in junctions.values()) + 1,
        "cols": max(j["col"] for j in junctions.values()) + 1,
        "phase_count": phase_count, "length_m": length,
        "boundary_length_m": boundary_length,
        "junction_ids": sorted(junctions),
        "junctions": junctions, "edges": edges, "edge_types": edge_types,
        "entries": entries, "lane_movements_csv": "lane_movements.csv",
        "signals_add_xml": "signals.add.xml", "detectors_add_xml": "detectors.add.xml",
    }
    write_json(outdir / "meta.json", meta)
    write_json(outdir / "tls_meta.json", tls_meta)

    # ---- checks ----
    report = check_orphans(meta, net)
    conflict = check_conflicts(net_file, outdir / "signals.add.xml", tls_meta)
    (outdir / "conflict_report.txt").write_text(conflict + "\n" + report, encoding="utf-8")
    print(f"[{name}] net: {net_file}")
    print(report)
    print(conflict)
    if re.search(r"^ORPHAN ", report, flags=re.MULTILINE):
        raise RuntimeError(f"Orphan lanes detected in {name}; see conflict_report.txt")
    if re.search(r"^CONFLICT ", conflict, flags=re.MULTILINE):
        raise RuntimeError(f"Signal conflicts detected in {name}; see conflict_report.txt")
    return meta


def check_orphans(meta: dict[str, Any], net: Any) -> str:
    lines = ["LANE ORPHAN CHECK"]
    problems = 0
    boundary_entry = {e["edge"] for e in meta["entries"]}
    boundary_exit = {eid for eid, typ in meta["edge_types"].items() if typ == "exit"}
    for ed in sorted(net.getEdges(), key=lambda e: e.getID()):
        eid = ed.getID()
        if eid.startswith(":"):
            continue
        for lane in ed.getLanes():
            incoming = lane.getIncoming()
            outgoing = lane.getOutgoing()
            is_entry = eid in boundary_entry
            is_exit = eid in boundary_exit
            if not outgoing and not is_exit:
                lines.append(f"ORPHAN no-successor {lane.getID()}")
                problems += 1
            if not incoming and not is_entry:
                lines.append(f"ORPHAN no-predecessor {lane.getID()}")
                problems += 1
    lines.append(f"orphan_problems={problems}")
    return "\n".join(lines)


def check_conflicts(net_file: Path, signals_file: Path, tls_meta: dict[str, Any]) -> str:
    net_root = ET.parse(net_file).getroot()
    foes: dict[str, dict[int, set[int]]] = {}
    for junction in net_root.findall("junction"):
        jid = junction.get("id")
        if jid not in tls_meta:
            continue
        fmap: dict[int, set[int]] = {}
        for req in junction.findall("request"):
            idx = int(req.get("index"))
            s = req.get("foes", "")
            n = len(s)
            fmap[idx] = {n - 1 - i for i, ch in enumerate(s) if ch == "1"}
        foes[jid] = fmap

    sig_root = ET.parse(signals_file).getroot()
    lines = ["SIGNAL CONFLICT CHECK"]
    violations = 0
    for tl in sig_root.findall("tlLogic"):
        jid = tl.get("id")
        if tl.get("programID") != "compare_fsm":
            continue
        for phase in tl.findall("phase"):
            name = phase.get("name", "")
            if "YELLOW" in name or "ALL_RED" in name:
                continue
            state = phase.get("state", "")
            active = {i for i, ch in enumerate(state) if ch in "Gg"}
            bad: list[tuple[int, int]] = []
            for i in sorted(active):
                for j in sorted(active):
                    if i < j and (j in foes.get(jid, {}).get(i, set()) or
                                  i in foes.get(jid, {}).get(j, set())):
                        bad.append((i, j))
            status = "OK" if not bad else f"CONFLICT {bad}"
            if bad:
                violations += 1
            lines.append(f"{jid:>4} {name:<28} active={sorted(active)} {status}")
    lines.append(f"conflict_violations={violations}")
    return "\n".join(lines)


def _write_vehicle_types(cfg: dict[str, Any]) -> None:
    root = ET.Element("additional")
    for tid, vt in cfg["vehicle_types"].items():
        attrs = {
            "id": tid, "vClass": str(vt["vClass"]),
            "length": str(vt["length_m"]), "width": str(vt["width_m"]),
            "minGap": str(vt["min_gap_m"]), "accel": str(vt["accel_mps2"]),
            "decel": str(vt["decel_mps2"]),
            "emergencyDecel": str(vt["emergency_decel_mps2"]),
            "sigma": str(vt["sigma"]), "maxSpeed": str(vt["max_speed_mps"]),
            "personCapacity": str(int(vt["persons"])),
            "color": str(vt["color"]), "guiShape": str(vt["gui_shape"]),
        }
        if "lc_sublane" in vt:
            attrs["lcSublane"] = str(vt["lc_sublane"])
        if "lat_alignment" in vt:
            attrs["latAlignment"] = str(vt["lat_alignment"])
        ET.SubElement(root, "vType", attrs)
    _indent_write(root, project_path(cfg, "traffic", "vehicle_types.xml"))


def build_all(cfg: dict[str, Any]) -> None:
    builds: list[tuple[str, str, int, int, float, int]] = []
    for name in cfg["network"]["default_topologies"]:
        td = cfg["network"]["topology_defs"][name]
        builds.append((name, str(td["kind"]), int(td["rows"]), int(td["cols"]),
                       float(cfg["network"]["link_length_m"]),
                       int(cfg["network"]["phase_count"])))
    # SC5 short-link variant and the two-phase formula-test network.
    builds.append(("grid2x2_L120", "grid", 2, 2,
                   float(cfg["network"]["short_link_length_m"]), 4))
    builds.append(("single_L120", "single", 1, 1,
                   float(cfg["network"]["short_link_length_m"]), 4))
    builds.append(("single_2ph", "single", 1, 1,
                   float(cfg["network"]["link_length_m"]), 2))
    for b in builds:
        build_model(cfg, *b)


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topology", help="single | grid2x2 | corridor3 | grid2x2_L120")
    ap.add_argument("--length", type=float, help="internal link length (m)")
    ap.add_argument("--phase-count", type=int, choices=[2, 4], default=4)
    ap.add_argument("--all", action="store_true", help="build configured defaults + variants")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    cfg = load_config()
    if args.all or not args.topology:
        build_all(cfg)
        return 0
    name = args.topology
    base = name
    if name.endswith("_L120"):
        base = name[:-5]
    td = cfg["network"]["topology_defs"].get(base)
    if td is None:
        raise SystemExit(f"Unknown topology: {name}")
    length = args.length or (float(cfg["network"]["short_link_length_m"])
                             if name.endswith("_L120")
                             else float(cfg["network"]["link_length_m"]))
    build_model(cfg, name, str(td["kind"]), int(td["rows"]), int(td["cols"]),
                length, args.phase_count)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

