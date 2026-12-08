#!/usr/bin/env python
"""Run the same seed twice and compare the per-run CSV hash."""
from __future__ import annotations

import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.config import load_config, pcu_maps, project_path  # noqa: E402
from traffic.generate_traffic import network_for_scenario  # noqa: E402


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    cfg = load_config()
    pcu, _ = pcu_maps(cfg)
    net = network_for_scenario(cfg, "single", "SC1")
    sub = int(cfg["sublane"]["enabled_default"])
    rid = (f"{net}_SC1_s42_fixed_sub{sub}_mb{pcu['motorbike']:g}_"
           f"bus{pcu['bus']:g}")
    out = project_path(cfg, "results", "runs", f"{rid}.csv")
    cmd = [sys.executable, str(ROOT / "run_sim.py"), "--topology", "single",
           "--scenario", "SC1", "--seed", "42", "--controller", "fixed"]
    hashes: list[str] = []
    for attempt in (1, 2):
        proc = subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True)
        if proc.returncode != 0:
            print(proc.stdout)
            print(proc.stderr)
            return 1
        hashes.append(digest(out))
        print(f"run {attempt}: sha256={hashes[-1]}")
    if hashes[0] != hashes[1]:
        print("FAIL: same seed produced different per-run CSV")
        return 1
    print("PASS: same seed + same config produced identical per-run CSV")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
