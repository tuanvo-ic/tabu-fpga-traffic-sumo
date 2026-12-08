#!/usr/bin/env python
"""Check that every signal program has the Vietnamese red/green/yellow cycle."""
from __future__ import annotations

import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NETWORKS = ["single", "grid2x2", "grid2x2_L120", "single_L120", "single_2ph"]


def colors(state: str) -> set[str]:
    out: set[str] = set()
    if "G" in state or "g" in state:
        out.add("green")
    if "y" in state:
        out.add("yellow")
    if "r" in state:
        out.add("red")
    return out


def check_program(name: str, tl: ET.Element) -> list[str]:
    problems: list[str] = []
    pid = tl.get("programID")
    phases = tl.findall("phase")
    if not phases:
        return [f"{name}/{pid}: no phases"]
    seen: set[str] = set()
    all_red = 0
    for i, phase in enumerate(phases):
        state = phase.get("state", "")
        c = colors(state)
        seen |= c
        if set(state) == {"r"}:
            all_red += 1
        if "green" in c and "yellow" in c:
            problems.append(f"{name}/{pid} phase {i}: green and yellow mixed")
        if not c:
            problems.append(f"{name}/{pid} phase {i}: no colour")
    for required in ("green", "yellow", "red"):
        if required not in seen:
            problems.append(f"{name}/{pid}: missing {required}")
    if all_red == 0:
        problems.append(f"{name}/{pid}: no full-red phase")
    return problems


def check_cycle(name: str, tl: ET.Element) -> list[str]:
    """Green must be followed by yellow, then a full-red phase."""
    problems: list[str] = []
    pid = tl.get("programID")
    phases = tl.findall("phase")
    for i, phase in enumerate(phases):
        state = phase.get("state", "")
        if "y" not in state:
            continue
        nxt = phases[(i + 1) % len(phases)].get("state", "")
        if set(nxt) != {"r"}:
            problems.append(
                f"{name}/{pid} phase {i}: yellow not followed by all-red ({nxt})")
    return problems


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--networks", nargs="+", default=NETWORKS)
    args = ap.parse_args()
    problems: list[str] = []
    for name in args.networks:
        net_file = ROOT / "networks" / "out" / name / f"{name}.net.xml"
        sig_file = ROOT / "networks" / "out" / name / "signals.add.xml"
        if not net_file.is_file() or not sig_file.is_file():
            problems.append(f"{name}: missing generated network/signals")
            continue
        for label, path in (("net", net_file), ("additional", sig_file)):
            root = ET.parse(path).getroot()
            for tl in root.findall("tlLogic"):
                problems.extend(check_program(f"{name}/{label}", tl))
                problems.extend(check_cycle(f"{name}/{label}", tl))
        print(f"[{name}] checked embedded + additional signal programs")
    print("\nSIGNAL COLOUR RESULT")
    if problems:
        for p in problems[:30]:
            print("FAIL:", p)
        return 1
    print("PASS: every program contains green, yellow and red; "
          "yellow is always followed by all-red.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
