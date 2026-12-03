"""Bit-Accurate Hardware Safety Supervisor FSM & Conflict Interlock Model (Zero TraCI).

Designed for direct translation to RTL Verilog / Vitis HLS as an independent
1 Hz hardware watchdog in a traffic cabinet controller.
"""
from __future__ import annotations

from dataclasses import dataclass, field


# 4-phase green movement bitmasks over 8 standard NEMA conflict groups:
# Bit 0: N_TR, Bit 1: S_TR, Bit 2: N_L, Bit 3: S_L,
# Bit 4: E_TR, Bit 5: W_TR, Bit 6: E_L, Bit 7: W_L
PHASE_SIGNAL_MASK_4 = {
    0: 0b0000_0011,  # P1: N_TR + S_TR
    1: 0b0000_1100,  # P2: N_L  + S_L
    2: 0b0011_0000,  # P3: E_TR + W_TR
    3: 0b1100_0000,  # P4: E_L  + W_L
}

# 2-phase green movement bitmasks (Bit 0: N/S straight, Bit 1: E/W straight)
PHASE_SIGNAL_MASK_2 = {
    0: 0b01,
    1: 0b10,
}


def combinational_conflict_lut(signal_mask: int, n_phases: int = 4) -> bool:
    """Hardware combinational conflict monitor: returns True if ANY conflicting groups are simultaneously green."""
    if n_phases == 2:
        # Both N-S and E-W active, or any invalid high bit outside bits 0..1
        return ((signal_mask & 0b01) != 0 and (signal_mask & 0b10) != 0) or ((signal_mask & ~0b11) != 0)
    if n_phases != 4:
        return bin(signal_mask).count("1") > 1
    if (signal_mask & ~0xFF) != 0:
        return True
    ns_any = (signal_mask & 0b0000_1111) != 0
    ew_any = (signal_mask & 0b1111_0000) != 0
    if ns_any and ew_any:
        return True
    # Within N-S axis: through/right conflicts with opposing protected left
    if (signal_mask & 0b0000_0011) and (signal_mask & 0b0000_1100):
        return True
    # Within E-W axis: through/right conflicts with opposing protected left
    if (signal_mask & 0b0011_0000) and (signal_mask & 0b1100_0000):
        return True
    return False


@dataclass
class HardwareSafetyFSM:
    """Cycle-accurate 1 Hz Traffic Signal Safety Supervisor."""
    tl_id: str
    n_phases: int = 4
    min_green_s: int = 10
    max_green_s: int = 60
    max_red_s: int | None = 90
    yellow_s: int = 3
    all_red_s: int = 2
    watchdog_timeout_s: int = 15

    current_phase: int = 0
    target_phase: int = 0
    fsm_state: str = "GREEN_LOCKED"   # GREEN_LOCKED | GREEN_ELIGIBLE | IN_TRANSITION | FAULT_FLASH
    stage: str = "GREEN"              # GREEN | YELLOW | ALL_RED | FLASH_YELLOW
    timer_s: int = 0
    stage_rem_s: int = 0
    since_last_heartbeat_s: int = 0
    forced_switches: int = 0
    starvation_switches: int = 0
    rejected_requests: int = 0
    conflict_faults: int = 0
    red_elapsed_by_phase: list[int] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.red_elapsed_by_phase:
            self.red_elapsed_by_phase = [0] * self.n_phases

    def request_phase(self, requested_phase: int, valid_heartbeat: bool = True) -> bool:
        if valid_heartbeat:
            self.since_last_heartbeat_s = 0
        if self.fsm_state == "FAULT_FLASH":
            return False
        if not (0 <= requested_phase < self.n_phases):
            self.rejected_requests += 1
            return False
        if self.fsm_state == "IN_TRANSITION":
            self.rejected_requests += 1
            return False
        if requested_phase == self.current_phase:
            return False
        if self.timer_s < self.min_green_s:
            self.rejected_requests += 1
            return False

        # Validate target mask against hardwired Conflict LUT before latching (both 2-ph & 4-ph)
        if self.n_phases == 4:
            mask = PHASE_SIGNAL_MASK_4.get(requested_phase, 0xFF)
        elif self.n_phases == 2:
            mask = PHASE_SIGNAL_MASK_2.get(requested_phase, 0b11)
        else:
            mask = 1 << requested_phase
        if combinational_conflict_lut(mask, n_phases=self.n_phases):
            self.fsm_state = "FAULT_FLASH"
            self.stage = "FLASH_YELLOW"
            self.conflict_faults += 1
            return False

        self._start_transition(requested_phase, forced=False)
        return True

    def _start_transition(self, tgt: int, forced: bool, starvation: bool = False) -> None:
        self.target_phase = int(tgt) % self.n_phases
        self.fsm_state = "IN_TRANSITION"
        self.stage = "YELLOW"
        self.stage_rem_s = self.yellow_s
        if forced:
            self.forced_switches += 1
        if starvation:
            self.starvation_switches += 1

    def tick_1hz(self) -> dict[str, int | str]:
        """Advance hardware timer by 1 second."""
        if self.fsm_state == "FAULT_FLASH":
            return self.snapshot()

        self.since_last_heartbeat_s += 1
        for p in range(self.n_phases):
            if self.fsm_state != "IN_TRANSITION" and p == self.current_phase:
                self.red_elapsed_by_phase[p] = 0
            else:
                self.red_elapsed_by_phase[p] += 1

        if self.fsm_state == "IN_TRANSITION":
            self.stage_rem_s -= 1
            if self.stage_rem_s <= 0:
                if self.stage == "YELLOW":
                    self.stage = "ALL_RED"
                    self.stage_rem_s = self.all_red_s
                else:
                    self.current_phase = self.target_phase
                    self.stage = "GREEN"
                    self.timer_s = 0
                    self.red_elapsed_by_phase[self.current_phase] = 0
                    self.fsm_state = "GREEN_LOCKED"
        else:
            self.timer_s += 1
            if self.timer_s >= self.min_green_s:
                self.fsm_state = "GREEN_ELIGIBLE"

            # Find most-starved orthogonal phase if max_red_s anti-starvation is enabled
            starved_tgt: int | None = None
            if self.max_red_s is not None and self.max_red_s > 0 and self.timer_s >= self.min_green_s:
                others = [p for p in range(self.n_phases) if p != self.current_phase]
                if others:
                    cand = max(others, key=lambda p: (self.red_elapsed_by_phase[p], -p))
                    if self.red_elapsed_by_phase[cand] >= self.max_red_s:
                        starved_tgt = cand

            # Hardware max-green, watchdog fallback, or max-red anti-starvation ring/priority switch
            if self.timer_s >= self.max_green_s or (
                self.since_last_heartbeat_s > self.watchdog_timeout_s and self.timer_s >= self.min_green_s * 2
            ):
                nxt = starved_tgt if starved_tgt is not None else ((self.current_phase + 1) % self.n_phases)
                self._start_transition(nxt, forced=True, starvation=(starved_tgt is not None))
            elif starved_tgt is not None:
                self._start_transition(starved_tgt, forced=True, starvation=True)

        return self.snapshot()

    def snapshot(self) -> dict[str, int | str]:
        rem_trans = 0
        if self.fsm_state == "IN_TRANSITION":
            rem_trans = self.stage_rem_s + (self.all_red_s if self.stage == "YELLOW" else 0)
        return {
            "tl_id": self.tl_id,
            "signal_mode": self.stage,
            "current_phase": self.current_phase + 1,
            "target_phase": self.target_phase + 1,
            "elapsed_green_s": self.timer_s if self.fsm_state != "IN_TRANSITION" else 0,
            "remaining_transition_s": rem_trans,
            "fsm_state": self.fsm_state,
            "forced_switches": self.forced_switches,
            "rejected_requests": self.rejected_requests,
            "conflict_faults": self.conflict_faults,
        }
