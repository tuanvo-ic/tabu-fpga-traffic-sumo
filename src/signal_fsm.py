"""Signal finite-state machine and read-only observer for SUMO traffic lights.

Traffic-light phase layout (per green movement):
  3*g     = green
  3*g + 1 = yellow
  3*g + 2 = all-red

The FSM owns every switch.  Its static SUMO program uses a very long phase
duration so SUMO cannot switch behind our back; all changes go through
setPhase() with a phase index.
"""
from __future__ import annotations

import csv
from pathlib import Path
from typing import Any

from src.config import ensure_sumo_tools

ensure_sumo_tools()
import traci  # noqa: E402

GREEN_STATES = ("GREEN_LOCKED", "GREEN_ELIGIBLE")
_REGISTRY: dict[str, "SignalFSM"] = {}


def register_fsm(fsm: "SignalFSM") -> None:
    _REGISTRY[fsm.tl_id] = fsm


def request_phase(tl_id: str, target_phase: int) -> bool:
    """Convenience facade: request a 0-based green movement phase for a TL."""
    fsm = _REGISTRY[tl_id]
    return fsm.request_phase(target_phase, float(traci.simulation.getTime()))


class SignalFSM:
    def __init__(self, cfg: dict[str, Any], tl_id: str, n_green: int,
                 log_path: str | Path | None = None, initial_green: int = 0):
        sig = cfg["signal"]
        self.cfg = cfg
        self.tl_id = tl_id
        self.n_green = int(n_green)
        self.slots = int(sig["phase_slots_per_green"])
        self.min_green = float(sig["min_green_s"])
        self.max_green = float(sig["max_green_s"])
        raw_max_red = sig.get("max_red_s", 90.0)
        self.max_red = float(raw_max_red) if raw_max_red is not None else 0.0
        self.yellow = float(sig["yellow_s"])
        self.all_red = float(sig["all_red_s"])
        self.program = str(sig["program_fsm_id"])
        if self.min_green > self.max_green:
            raise ValueError("min_green_s must be <= max_green_s")
        self.current_green = int(initial_green)
        self.target_green = int(initial_green)
        self.state = "GREEN_LOCKED"
        self.green_start = 0.0
        self._last_tick_t = 0.0
        self.red_elapsed = [0.0] * self.n_green
        self.stage: str | None = None
        self.stage_end = 0.0
        self.forced_switches = 0
        self.rejected_requests = 0
        self.accepted_requests = 0
        self.transitions = 0
        self._log_fh = None
        self._log_writer = None
        if log_path:
            p = Path(log_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            self._log_fh = p.open("w", newline="", encoding="utf-8")
            self._log_writer = csv.writer(self._log_fh)
            self._log_writer.writerow(["time_s", "tl_id", "event", "state",
                                       "current_phase", "target_phase", "reason"])

    @property
    def green_phase_index(self) -> int:
        return self.current_green * self.slots

    @property
    def yellow_phase_index(self) -> int:
        return self.current_green * self.slots + 1

    @property
    def all_red_phase_index(self) -> int:
        return self.current_green * self.slots + 2

    def start(self, t: float = 0.0) -> None:
        traci.trafficlight.setProgram(self.tl_id, self.program)
        traci.trafficlight.setPhase(self.tl_id, self.green_phase_index)
        self.green_start = float(t)
        self._last_tick_t = float(t)
        self.red_elapsed = [0.0] * self.n_green
        self.target_green = self.current_green
        self.state = "GREEN_LOCKED"
        register_fsm(self)

    def _apply_phase(self, index: int) -> None:
        traci.trafficlight.setPhase(self.tl_id, int(index))

    def _log(self, t: float, event: str, reason: str) -> None:
        if self._log_writer:
            self._log_writer.writerow([f"{t:.1f}", self.tl_id, event, self.state,
                                       self.current_green + 1,
                                       self.target_green + 1, reason])
            self._log_fh.flush()

    def _begin_transition(self, target: int, t: float, reason: str,
                          forced: bool = False) -> None:
        self.target_green = int(target) % self.n_green
        self.state = "IN_TRANSITION"
        self.stage = "YELLOW"
        self.stage_end = t + self.yellow
        self.transitions += 1
        if forced:
            self.forced_switches += 1
        self._apply_phase(self.yellow_phase_index)
        self._log(t, "FORCED_MAX_GREEN" if forced else "REQUEST_ACCEPTED", reason)

    def request_phase(self, target_phase: int, t: float) -> bool:
        """Request a 0-based green movement phase.

        Returns True only when a transition is started.  Refusals are logged.
        """
        target = int(target_phase) % self.n_green
        if self.state == "IN_TRANSITION":
            self.rejected_requests += 1
            self._log(t, "REJECTED", "transition_in_progress")
            return False
        if target == self.current_green:
            self.rejected_requests += 1
            self._log(t, "REJECTED", "same_phase")
            return False
        elapsed = t - self.green_start
        if elapsed < self.min_green:
            self.rejected_requests += 1
            self._log(t, "REJECTED", "green_locked_min_green")
            return False
        self.accepted_requests += 1
        self._begin_transition(target, t, "controller_request")
        return True

    def tick(self, t: float) -> None:
        """Advance the 1 s state machine after a SUMO step."""
        dt_step = max(0.0, float(t) - self._last_tick_t)
        self._last_tick_t = float(t)
        for p in range(self.n_green):
            if self.state != "IN_TRANSITION" and p == self.current_green:
                self.red_elapsed[p] = 0.0
            else:
                self.red_elapsed[p] += dt_step

        if self.state == "IN_TRANSITION":
            if t + 1e-9 < self.stage_end:
                return
            if self.stage == "YELLOW":
                self._apply_phase(self.all_red_phase_index)
                self.stage = "ALL_RED"
                self.stage_end = t + self.all_red
            else:
                self._apply_phase(self.target_green * self.slots)
                self.current_green = self.target_green
                self.green_start = t
                self.red_elapsed[self.current_green] = 0.0
                self.stage = None
                self.state = "GREEN_LOCKED"
            return
        elapsed = t - self.green_start
        self.state = "GREEN_ELIGIBLE" if elapsed >= self.min_green else "GREEN_LOCKED"

        starved_tgt: int | None = None
        if self.max_red > 0.0 and elapsed + 1e-9 >= self.min_green:
            others = [p for p in range(self.n_green) if p != self.current_green]
            if others:
                cand = max(others, key=lambda p: (self.red_elapsed[p], -p))
                if self.red_elapsed[cand] + 1e-9 >= self.max_red:
                    starved_tgt = cand

        if elapsed >= self.max_green:
            forced_target = (
                starved_tgt if starved_tgt is not None else (self.current_green + 1) % self.n_green
            )
            reason = "max_green_and_red_reached" if starved_tgt is not None else "max_green_reached"
            self._begin_transition(forced_target, t, reason, forced=True)
        elif starved_tgt is not None:
            self._begin_transition(starved_tgt, t, "max_red_starvation_guard", forced=True)

    @property
    def mode(self) -> str:
        if self.state != "IN_TRANSITION":
            return "GREEN"
        return "YELLOW" if self.stage == "YELLOW" else "ALL_RED"

    def observe(self, t: float) -> dict[str, Any]:
        elapsed = max(0.0, t - self.green_start) if self.state != "IN_TRANSITION" else 0.0
        remaining_stage = 0.0
        remaining = 0.0
        if self.state == "IN_TRANSITION":
            remaining_stage = max(0.0, self.stage_end - t)
            if self.stage == "YELLOW":
                remaining = remaining_stage + self.all_red
            else:
                remaining = remaining_stage
        return {
            "tl_id": self.tl_id,
            "signal_mode": self.mode,
            "current_phase": self.current_green + 1,
            "target_phase": self.target_green + 1,
            "phase_name": f"P{self.current_green + 1}",
            "elapsed_green_s": elapsed,
            "remaining_transition_s": remaining,
            "remaining_stage_s": remaining_stage,
            "sumo_phase_index": traci.trafficlight.getPhase(self.tl_id),
            "fsm_state": self.state,
            "forced_switches": self.forced_switches,
            "rejected_requests": self.rejected_requests,
        }

    def close(self) -> None:
        if self._log_fh:
            self._log_fh.close()
            self._log_fh = None


class SignalReader:
    """Read-only observer for SUMO's built-in actuated program."""

    def __init__(self, tls_meta: dict[str, Any], tl_id: str, program: str,
                 all_red_s: float = 0.0):
        self.tl_id = tl_id
        self.program = program
        self.slots = 3
        self.all_red_s = float(all_red_s)
        self.n_green = len(tls_meta[tl_id]["green_indices"])
        self.phase_kinds = tls_meta[tl_id]["phase_kinds"]

    def start(self) -> None:
        traci.trafficlight.setProgram(self.tl_id, self.program)

    def observe(self, t: float) -> dict[str, Any]:
        state = traci.trafficlight.getRedYellowGreenState(self.tl_id)
        phase = int(traci.trafficlight.getPhase(self.tl_id))
        if "y" in state:
            mode = "YELLOW"
        elif "G" in state or "g" in state:
            mode = "GREEN"
        else:
            mode = "ALL_RED"
        duration = float(traci.trafficlight.getPhaseDuration(self.tl_id))
        nxt = float(traci.trafficlight.getNextSwitch(self.tl_id))
        remaining_stage = max(0.0, nxt - t)
        green_no = (phase // self.slots) + 1
        if mode == "GREEN":
            elapsed = max(0.0, duration - remaining_stage)
            target = green_no
            remaining_trans = 0.0
        elif mode == "YELLOW":
            elapsed = 0.0
            target = (green_no % self.n_green) + 1
            remaining_trans = remaining_stage + self.all_red_s
        else:
            elapsed = 0.0
            target = (green_no % self.n_green) + 1
            remaining_trans = remaining_stage
        kind = self.phase_kinds[phase] if 0 <= phase < len(self.phase_kinds) else "green"
        return {
            "tl_id": self.tl_id,
            "signal_mode": mode,
            "current_phase": green_no,
            "target_phase": target,
            "phase_name": f"P{green_no}",
            "elapsed_green_s": elapsed,
            "remaining_transition_s": remaining_trans,
            "remaining_stage_s": remaining_stage if mode != "GREEN" else 0.0,
            "sumo_phase_index": phase,
            "fsm_state": kind.upper(),
            "forced_switches": 0,
            "rejected_requests": 0,
        }
