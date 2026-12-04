"""Shared configuration and SUMO environment helpers."""
from __future__ import annotations

import json
import os
import shutil
import sys
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    cfg_path = Path(path) if path else ROOT / "config" / "params.yaml"
    with cfg_path.open("r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    cfg["_root"] = str(ROOT)
    cfg["_config_path"] = str(cfg_path)
    return cfg


def ensure_sumo_tools() -> Path:
    """Put %SUMO_HOME%/tools on sys.path so traci/sumolib are importable."""
    home = os.environ.get("SUMO_HOME")
    if not home:
        raise RuntimeError("SUMO_HOME is not set")
    tools = Path(home) / "tools"
    if not tools.is_dir():
        raise RuntimeError(f"SUMO tools directory not found: {tools}")
    if str(tools) not in sys.path:
        sys.path.insert(0, str(tools))
    return tools


def sumo_binary(gui: bool = False) -> str:
    home = os.environ.get("SUMO_HOME")
    exe = "sumo-gui.exe" if gui else "sumo.exe"
    candidate = Path(home) / "bin" / exe if home else None
    if candidate and candidate.is_file():
        return str(candidate)
    found = shutil.which(exe)
    if found:
        return found
    raise RuntimeError(f"Cannot find {exe}; check SUMO_HOME")


def netconvert_binary() -> str:
    home = os.environ.get("SUMO_HOME")
    candidate = Path(home) / "bin" / "netconvert.exe" if home else None
    if candidate and candidate.is_file():
        return str(candidate)
    found = shutil.which("netconvert")
    if found:
        return found
    raise RuntimeError("Cannot find netconvert; check SUMO_HOME")


def write_json(path: str | Path, data: Any) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open("w", encoding="utf-8") as fh:
        json.dump(data, fh, ensure_ascii=False, indent=2, sort_keys=True)
        fh.write("\n")


def read_json(path: str | Path) -> Any:
    with Path(path).open("r", encoding="utf-8") as fh:
        return json.load(fh)


def project_path(cfg: dict[str, Any], *parts: str) -> Path:
    return Path(cfg["_root"]).joinpath(*parts)


def simulation_seconds(cfg: dict[str, Any]) -> int:
    return int(cfg["simulation"]["end_time_s"])


def pcu_maps(cfg: dict[str, Any], pcu_motorbike: float | None = None,
             pcu_bus: float | None = None) -> tuple[dict[str, float], dict[str, float]]:
    pcu = dict(cfg["metrics"]["pcu_map"])
    persons = dict(cfg["metrics"]["persons_map"])
    if pcu_motorbike is not None:
        pcu["motorbike"] = float(pcu_motorbike)
    if pcu_bus is not None:
        pcu["bus"] = float(pcu_bus)
    return {k: float(v) for k, v in pcu.items()}, {k: float(v) for k, v in persons.items()}
