#!/usr/bin/env python
"""Prove the lane-0 bus/right policy from the generated SUMO networks.

The check is intentionally static: netconvert must have written a
bus-only straight connection on lane 0 and a mixed-class right-turn
connection on the same lane.  Runtime route choice cannot then send a
car or motorbike straight from lane 0, because SUMO's connection
permission rejects that movement.
"""
from __future__ import annotations

import csv
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NETWORKS = ["single", "grid2x2", "grid2x2_L120"]


def normalise_dir(value: str) -> str:
    if value in ("s", "t"):
        return "straight"
    if value == "r":
        return "right"
    if value == "l":
        return "left"
    return value


def check_network(name: str) -> list[str]:
    net_file = ROOT / "networks" / "out" / name / f"{name}.net.xml"
    map_file = ROOT / "networks" / "out" / name / "lane_movements.csv"
    if not net_file.is_file():
        return [f"{name}: missing {net_file}"]
    root = ET.parse(net_file).getroot()
    problems: list[str] = []
    bus_straight: dict[tuple[str, str], int] = defaultdict(int)
    right_mixed: dict[tuple[str, str], int] = defaultdict(int)

    for conn in root.findall("connection"):
        if conn.get("fromLane") != "0":
            continue
        # Internal junction lanes are not approach lanes.
        if (conn.get("from") or "").startswith(":"):
            continue
        movement = normalise_dir(conn.get("dir", ""))
        allow = set((conn.get("allow") or "").split())
        approach = (conn.get("tl") or "?", conn.get("from") or "?")
        if movement == "straight":
            if not allow:
                problems.append(
                    f"{name}: {conn.get('from')} lane0 straight has no allow list")
            elif "bus" not in allow:
                problems.append(
                    f"{name}: {conn.get('from')} lane0 straight does not allow bus")
            elif allow & {"passenger", "motorcycle", "moped"}:
                problems.append(
                    f"{name}: {conn.get('from')} lane0 straight allows non-bus: "
                    f"{sorted(allow)}")
            else:
                bus_straight[approach] += 1
        if movement == "right":
            if allow and not ({"passenger", "motorcycle"} <= allow):
                problems.append(
                    f"{name}: {conn.get('from')} lane0 right is not open to "
                    f"car/motorbike: {sorted(allow)}")
            else:
                right_mixed[approach] += 1

    if not bus_straight:
        problems.append(f"{name}: no bus-only straight connection found")
    if not right_mixed:
        problems.append(f"{name}: no mixed-class right-turn connection found")

    print(f"\n[{name}] bus-only straight approaches={len(bus_straight)} "
          f"mixed right-turn approaches={len(right_mixed)}")
    if map_file.is_file():
        with map_file.open("r", newline="", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        by_approach: dict[tuple[str, str], list[dict[str, str]]] = defaultdict(list)
        for row in rows:
            by_approach[(row["junction"], row["approach"])].append(row)
        for (jid, side), items in sorted(by_approach.items()):
            cells = []
            for lane in ("0", "1", "2"):
                lane_rows = [r for r in items if r["lane"] == lane]
                if not lane_rows:
                    continue
                moves = []
                for r in lane_rows:
                    allow = r["allow"] or "all"
                    moves.append(f"{r['movement']}({r['phase_name']},{allow})")
                cells.append(f"lane{lane}: " + " + ".join(moves))
            print(f"  {jid}_{side}_in  " + " | ".join(cells))
    return problems


def main() -> int:
    all_problems: list[str] = []
    for name in NETWORKS:
        all_problems.extend(check_network(name))
    print("\nLANE POLICY RESULT")
    if all_problems:
        for problem in all_problems:
            print("FAIL:", problem)
        return 1
    print("PASS: non-bus vehicles cannot go straight from lane 0; "
          "lane 0 still permits right turns for car/motorbike/bus.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
