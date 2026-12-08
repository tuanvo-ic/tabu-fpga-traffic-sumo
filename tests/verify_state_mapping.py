#!/usr/bin/env python
"""Validate the JSONL observation schema against the generated TLS mapping."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.config import read_json  # noqa: E402

MODE = {"green": "GREEN", "yellow": "YELLOW", "all_red": "ALL_RED"}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--network", default=None)
    ap.add_argument("--state", type=Path, default=None)
    ap.add_argument("--auto-generate", action="store_true")
    args = ap.parse_args()

    state_dir = ROOT / "results" / "state"
    if args.state is not None:
        state_path = args.state
        net_name = args.network or "single"
    else:
        default_single = state_dir / "single_SC1_s42_fixed_sub1_mb0.3_bus2.5.jsonl"
        if default_single.is_file():
            state_path = default_single
            net_name = args.network or "single"
        else:
            existing = sorted(state_dir.glob("*.jsonl"))
            if existing:
                state_path = existing[0]
                inferred = "grid2x2_L120" if state_path.name.startswith("grid2x2_L120") else (
                    "grid2x2" if state_path.name.startswith("grid2x2") else "single"
                )
                net_name = args.network or inferred
            elif args.auto_generate:
                import subprocess
                subprocess.run(
                    [sys.executable, str(ROOT / "run_sim.py"), "--topology", "single",
                     "--scenario", "SC1", "--seed", "42", "--controller", "fixed", "--no-aggregate"],
                    cwd=ROOT, check=True,
                )
                state_path = default_single
                net_name = args.network or "single"
            else:
                print(f"FAIL: missing state file {default_single} (pass --auto-generate or run_sim.py first)")
                return 1

    tls_meta = read_json(ROOT / "networks" / "out" / net_name / "tls_meta.json")
    if not state_path.is_file():
        print(f"FAIL: missing state file {state_path}")
        return 1
    n = 0
    errors: list[str] = []
    with state_path.open("r", encoding="utf-8") as fh:
        for line in fh:
            record = json.loads(line)
            n += 1
            jid = record["junction_id"]
            tm = tls_meta[jid]
            sig = record["signal"]
            phase = int(sig["sumo_phase_index"])
            if not 0 <= phase < len(tm["phase_states"]):
                errors.append(f"{n}: phase {phase} out of range")
                continue
            kind = tm["phase_kinds"][phase]
            if sig["signal_mode"] != MODE[kind]:
                errors.append(
                    f"{n}: mode {sig['signal_mode']} != phase kind {kind}")
            if sig["phase_name"] != tm["phase_names"][phase]:
                errors.append(
                    f"{n}: phase_name {sig['phase_name']} != "
                    f"{tm['phase_names'][phase]}")
            expected_green = phase // 3 + 1
            if int(sig["current_phase"]) != expected_green:
                errors.append(
                    f"{n}: current_phase {sig['current_phase']} != "
                    f"{expected_green}")
            state = tm["phase_states"][phase]
            for group in record["groups"]:
                side = group["approach"]
                gname = group["group"]
                expected = tm["approaches"][side]["groups"][gname]
                if group["lanes"] != expected["lanes"]:
                    errors.append(
                        f"{n}: {jid} {side} {gname} lanes {group['lanes']} != "
                        f"{expected['lanes']}")
                active = any(
                    i < len(state) and state[i] in "Gg"
                    for i in expected["link_indices"])
                if active and float(group["red_elapsed_s"]) != 0.0:
                    errors.append(
                        f"{n}: {jid} {side} {gname} active but red_elapsed="
                        f"{group['red_elapsed_s']}")
                if not active and float(group["red_elapsed_s"]) < 0.0:
                    errors.append(f"{n}: negative red_elapsed")
    print(f"records={n} junction={','.join(sorted(tls_meta))}")
    if errors:
        for err in errors[:20]:
            print("FAIL:", err)
        print(f"FAIL: {len(errors)} mapping errors")
        return 1
    print("PASS: phase index, phase name, mode, lane group and green/red "
          "state are mutually consistent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
