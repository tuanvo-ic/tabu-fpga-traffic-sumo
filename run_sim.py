#!/usr/bin/env python
"""Run one SUMO experiment with fixed or built-in actuated control."""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from dataclasses import asdict
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from src.config import (ensure_sumo_tools, load_config, pcu_maps, project_path,  # noqa: E402
                        read_json, sumo_binary, write_json)
from src.controllers import (ActuatedController, BaseController, FixedTimeController,  # noqa: E402
                             MaxPressureController, QueueMPCController, TabuQUBOController)
from src.metrics import MAIN_FIELDS, Metrics, write_csv  # noqa: E402
from src.signal_fsm import SignalFSM, SignalReader  # noqa: E402
from src.state_extractor import DetectorComparator, STATE_SCHEMA, StateExtractor  # noqa: E402

ensure_sumo_tools()
import traci  # noqa: E402

from traffic.generate_traffic import generate, network_for_scenario, write_bus_stops  # noqa: E402


def ensure_inputs(cfg: dict[str, Any], topology: str, scenario: str, seed: int,
                  force: bool = False) -> tuple[str, Path, Path, Path]:
    net_name = network_for_scenario(cfg, topology, scenario)
    net_dir = project_path(cfg, "networks", "out", net_name)
    net_file = net_dir / f"{net_name}.net.xml"
    if not net_file.is_file():
        subprocess.run([sys.executable, str(ROOT / "networks" / "generate_network.py"),
                        "--all"], cwd=ROOT, check=True)
    if not net_file.is_file():
        raise RuntimeError(f"Network not found after build: {net_file}")
    gen = generate(cfg, topology, scenario, seed, force=force)
    bus_stops = write_bus_stops(cfg, net_name)
    return net_name, net_file, Path(gen["route_file"]), Path(gen["demand_file"])


def _read_rows(path: Path) -> list[dict[str, str]]:
    if not path.is_file():
        return []
    with path.open("r", newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def aggregate_results(cfg: dict[str, Any]) -> None:
    res = project_path(cfg, "results")
    run_dir = res / "runs"
    detail = res / "detail"
    main_rows: list[dict[str, str]] = []
    for p in sorted(run_dir.glob("*.csv")):
        main_rows.extend(_read_rows(p))
    main_rows.sort(key=lambda r: r.get("run_id", ""))
    if main_rows:
        write_csv(res / "runs.csv", main_rows, MAIN_FIELDS)
    for stem, out_name in [
        ("by_node", "metrics_by_node.csv"),
        ("by_type", "metrics_by_type.csv"),
        ("by_node_type", "metrics_by_node_type.csv"),
    ]:
        rows: list[dict[str, str]] = []
        for p in sorted(detail.glob(f"*_{stem}.csv")):
            rows.extend(_read_rows(p))
        if rows:
            rows.sort(key=lambda r: (r.get("run_id", ""), r.get("junction_id", ""),
                                     r.get("vehicle_type", "")))
            write_csv(res / out_name, rows)


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topology", default="grid2x2")
    ap.add_argument("--scenario", default="SC1", choices=["SC1", "SC2", "SC3", "SC4", "SC5"])
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument(
        "--controller",
        choices=["fixed", "actuated", "max_pressure", "queue_mpc",
                 "tabu_qubo", "sa_qubo", "sqa_qubo", "dsb_qubo"],
        default="fixed",
    )
    ap.add_argument("--bit-width", type=int, default=None,
                    help="Signed fixed-point bit-width for QUBO solvers (0 = float64)")
    ap.add_argument("--dump-qubo", action="store_true",
                    help="Save QUBO snapshots (.npz) for offline solver benchmarks")
    ap.add_argument("--traci-port", type=int, default=None,
                    help="Explicit TraCI TCP port (prevents race conditions in parallel runs)")
    ap.add_argument("--no-aggregate", action="store_true",
                    help="Skip updating combined runs.csv (used during parallel batch execution)")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--compare-detectors", action="store_true")
    ap.add_argument("--force-generate", action="store_true")
    ap.add_argument("--pcu-motorbike", type=float)
    ap.add_argument("--pcu-bus", type=float)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--use-sublane", dest="sublane", action="store_true", default=None)
    group.add_argument("--no-sublane", dest="sublane", action="store_false")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    cfg = load_config()
    net_name, net_file, route_file, demand_file = ensure_inputs(
        cfg, args.topology, args.scenario, args.seed, args.force_generate)
    net_dir = project_path(cfg, "networks", "out", net_name)
    meta = read_json(net_dir / "meta.json")
    tls_meta = read_json(net_dir / "tls_meta.json")
    demand = read_json(demand_file)
    pcu, persons = pcu_maps(cfg, args.pcu_motorbike, args.pcu_bus)
    use_sublane = bool(cfg["sublane"]["enabled_default"] if args.sublane is None else args.sublane)
    pcu_mb = pcu["motorbike"]
    pcu_bus = pcu["bus"]
    bw_tag = f"_bw{args.bit_width}" if args.bit_width is not None else ""
    run_id = (f"{net_name}_{args.scenario}_s{args.seed}_{args.controller}{bw_tag}_"
              f"sub{int(use_sublane)}_mb{pcu_mb:g}_bus{pcu_bus:g}")
    res = project_path(cfg, "results")
    out_root = (res / "gui_preview") if args.gui else res
    state_path = out_root / "state" / f"{run_id}.jsonl"
    tripinfo = out_root / "tripinfo" / f"{run_id}.xml"
    stats_out = out_root / "tripinfo" / f"{run_id}_stats.xml"
    sumo_log = out_root / "logs" / f"sumo_{run_id}.log"
    detector_compare = out_root / "detector_compare" / f"{run_id}.csv"
    for p in (state_path, tripinfo, sumo_log, detector_compare):
        p.parent.mkdir(parents=True, exist_ok=True)
        if p.exists() and p.is_file():
            p.unlink()

    sig_file = net_dir / "signals.add.xml"
    det_file = net_dir / "detectors.add.xml"
    vtype_file = project_path(cfg, "traffic", "vehicle_types.xml")
    bus_stop_file = project_path(cfg, "traffic", "bus_stops.add.xml")
    additional = [str(sig_file), str(vtype_file)]
    if args.compare_detectors:
        additional.append(str(det_file))
    if cfg["traffic"]["bus_stop_enabled"] and bus_stop_file.is_file():
        additional.append(str(bus_stop_file))

    cmd = [
        sumo_binary(args.gui),
        "--net-file", str(net_file),
        "--route-files", str(route_file),
        "--additional-files", ",".join(additional),
        "--begin", "0", "--end", str(int(cfg["simulation"]["end_time_s"])),
        "--step-length", str(float(cfg["simulation"]["step_length_s"])),
        "--seed", str(args.seed),
        "--time-to-teleport", str(float(cfg["simulation"]["time_to_teleport_s"])),
        "--waiting-time-memory", str(int(cfg["simulation"]["end_time_s"])),
        "--no-step-log", "true",
        "--duration-log.statistics", "false",
        "--xml-validation", "never",
        "--tripinfo-output", str(tripinfo),
        "--tripinfo-output.write-unfinished", "true",
        "--statistic-output", str(stats_out),
        "--log", str(sumo_log),
        "--collision.action", "warn",
        "--language", "en",
    ]
    if use_sublane:
        cmd += ["--lateral-resolution", str(float(cfg["sublane"]["lateral_resolution_m"]))]
    if args.gui:
        cmd += ["--delay", str(int(cfg["simulation"]["gui_delay_ms"]))]
    (out_root / "logs" / f"cmd_{run_id}.txt").write_text(" ".join(cmd), encoding="utf-8")

    run_info = {
        "run_id": run_id, "topology": args.topology, "network": net_name,
        "scenario": args.scenario, "seed": args.seed, "controller": args.controller,
        "use_sublane": int(use_sublane), "pcu_motorbike": pcu_mb, "pcu_bus": pcu_bus,
        "sim_end_s": int(cfg["simulation"]["end_time_s"]),
        "warmup_s": int(cfg["simulation"]["warmup_s"]),
    }
    fsms: dict[str, SignalFSM] = {}
    readers: dict[str, Any] = {}
    comparator: DetectorComparator | None = None
    controller: BaseController
    cfg_bw = int(cfg.get("qubo_tabu", {}).get("bit_width", 12))
    eff_bw = cfg_bw if args.bit_width is None else int(args.bit_width)
    dump_dir = (out_root / "qubo_snapshots" / run_id) if args.dump_qubo else None

    if args.controller == "fixed":
        controller = FixedTimeController(cfg, tls_meta, demand)
    elif args.controller == "actuated":
        controller = ActuatedController(cfg, tls_meta)
    elif args.controller == "max_pressure":
        controller = MaxPressureController(cfg, tls_meta)
    elif args.controller == "queue_mpc":
        controller = QueueMPCController(cfg, tls_meta)
    elif args.controller.endswith("_qubo"):
        backend = args.controller.replace("_qubo", "")
        controller = TabuQUBOController(
            cfg, tls_meta, meta=meta, solver_backend=backend,
            bit_width=eff_bw, dump_qubo_dir=dump_dir, seed=args.seed,
        )
    else:
        raise ValueError(f"Unsupported controller: {args.controller}")
    detector_summary: dict[str, Any] = {}

    if args.traci_port is not None:
        traci.start(cmd, port=int(args.traci_port), label=run_id)
    else:
        traci.start(cmd, label=run_id)
    try:
        for jid in sorted(tls_meta):
            if args.controller != "actuated":
                n_green = len(tls_meta[jid]["green_indices"])
                fsm = SignalFSM(cfg, jid, n_green,
                                log_path=out_root / "logs" / f"fsm_{run_id}_{jid}.csv")
                fsm.start(0.0)
                fsms[jid] = fsm
                readers[jid] = fsm
            else:
                reader = SignalReader(
                    tls_meta, jid, cfg["signal"]["program_actuated_id"],
                    all_red_s=float(cfg["signal"]["all_red_s"]),
                )
                reader.start()
                readers[jid] = reader
                controller.activate(jid)
        extractor = StateExtractor(cfg, meta, tls_meta, readers, pcu)
        metrics = Metrics(cfg, meta, tls_meta, run_info, pcu, persons,
                          int(demand.get("n_vehicles", 0)))
        if args.compare_detectors:
            comparator = DetectorComparator(cfg, tls_meta, detector_compare)
        step = float(cfg["simulation"]["step_length_s"])
        decision_every = int(cfg["simulation"]["decision_interval_s"])
        end = float(cfg["simulation"]["end_time_s"])
        t = 0.0
        while t + 1e-9 < end:
            traci.simulationStep()
            t = float(traci.simulation.getTime())
            for fsm in fsms.values():
                fsm.tick(t)
            decision = int(round(t)) % decision_every == 0
            nodes_obj = extractor.update(
                t, state_path if cfg["observation"].get("state_jsonl", True) else None,
                write=decision and cfg["observation"].get("state_jsonl", True))
            node_dicts = [asdict(n) for n in nodes_obj]
            metrics.step(t, node_dicts if decision else None, fsms)
            if comparator:
                comparator.record(t, extractor)
            if decision:
                if hasattr(controller, "decide_network"):
                    targets = controller.decide_network(node_dicts)
                    for jid, target in targets.items():
                        if target is not None and jid in fsms:
                            fsms[jid].request_phase(target, t)
                else:
                    for node in node_dicts:
                        target = controller.decide(node)
                        if target is not None and node["junction_id"] in fsms:
                            fsms[node["junction_id"]].request_phase(target, t)
            if traci.simulation.getMinExpectedNumber() <= 0 and t >= end:
                break
        summary = metrics.summary(fsms)
        if comparator:
            detector_summary = comparator.close()
            comparator = None
            summary["detector_compare"] = json.dumps(detector_summary)
    finally:
        for fsm in fsms.values():
            fsm.close()
        if comparator:
            comparator.close()
        traci.close()

    # Persist per-run outputs and reproducible combined tables (skip global overwrite in --gui / --no-aggregate).
    if not args.no_aggregate:
        write_json(out_root / "state_schema.json", STATE_SCHEMA)
    run_dir = out_root / "runs"
    detail = out_root / "detail"
    write_csv(run_dir / f"{run_id}.csv", [summary], MAIN_FIELDS)
    write_csv(detail / f"{run_id}_by_node.csv", metrics.node_rows(run_id))
    write_csv(detail / f"{run_id}_by_type.csv", metrics.type_rows(run_id))
    write_csv(detail / f"{run_id}_by_node_type.csv", metrics.node_type_rows(run_id))
    solver_telemetry = getattr(controller, "telemetry_log", [])
    solver_stats = {}
    if solver_telemetry:
        solver_stats = {
            "steps": len(solver_telemetry),
            "solve_ms_mean": round(sum(x["solve_ms"] for x in solver_telemetry) / len(solver_telemetry), 3),
            "solve_ms_max": round(max(x["solve_ms"] for x in solver_telemetry), 3),
            "valid_onehot_rate": round(sum(x["valid_onehot"] for x in solver_telemetry) / len(solver_telemetry), 4),
            "n_free_mean": round(sum(x["n_free"] for x in solver_telemetry) / len(solver_telemetry), 2),
            "nnz_coupling_mean": round(sum(x["nnz_coupling_free"] for x in solver_telemetry) / len(solver_telemetry), 2),
        }
    write_json(run_dir / f"{run_id}.json", {
        "run": summary,
        "solver_stats": solver_stats,
        "detector_compare": detector_summary,
        "demand": {
            "n_vehicles": demand.get("n_vehicles"),
            "by_type": demand.get("by_type"),
            "phase_demand_pcu": demand.get("phase_demand_pcu"),
        },
        "command": cmd,
        "network_length_m": meta["length_m"],
        "phase_count": meta["phase_count"],
    })
    if not args.gui and not args.no_aggregate:
        aggregate_results(cfg)
    with (run_dir / f"{run_id}.csv").open("r", encoding="utf-8") as fh:
        main_line = fh.read().strip()
    print(main_line)
    print(f"state: {state_path}")
    print(f"tripinfo: {tripinfo}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
