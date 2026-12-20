"""Devinci Boeing 2707-300 SST adapter using verified b2707.xpl non-toggle commands."""

from __future__ import annotations

from .base import AircraftAdapter


class B2707Adapter(AircraftAdapter):
    """Controls verified non-toggle commands on Devinci's X-Plane 12 B2707-300.

    All commands below are verified present in b2707.xpl (v0.16.4):
    - gear/down|up: handle_down==1.0, downlock_indication==1.0
    - visor/extend|retract: extended==1.0 (drooped), up_locked==1 (raised)
    - fuel/all_boost_pumps_on: boost_pump_1..19 == 1.0 (ON)
    - electrical/gen_1..4_on: gen_bus_off_1..4 == 0.0 (online; 3-key switch enum undocumented)
    - afcs/fd/pilot/on|off: pilot_selected 1=ON / 0=OFF
    - avionics/ap/2/on|off: ch C only (ap/0,1/on|off do not exist in b2707.xpl)
    - tcas/pilot/standby|ta_only|ta_ra: numeric tcas/mode enum undocumented in readable files
    """

    def gear(self, down: bool) -> bool | None:
        cmd = getattr(self.director.sim, "_command", None)
        if callable(cmd):
            return True if cmd(
                "b2707/commands/gear/down" if down else "b2707/commands/gear/up"
            ) else None
        return None

    def on_phase(self, phase_name: str, state=None) -> None:
        cmd = getattr(self.director.sim, "_command", None)
        if not callable(cmd):
            return
        if phase_name in ("preflight", "takeoff", "approach", "landing", "rollout"):
            cmd("b2707/commands/visor/extend")
        elif phase_name in ("cruise", "climb"):
            cmd("b2707/commands/visor/retract")

    def ensure_systems(self, state=None, *, powered: bool = False) -> bool | None:
        cmd = getattr(self.director.sim, "_command", None)
        if not callable(cmd):
            return None
        cmd("b2707/commands/fuel/all_boost_pumps_on")
        for idx in range(1, 5):
            cmd(f"b2707/commands/electrical/gen_{idx}_on")
        return None

    def flight_director(self, on: bool) -> bool | None:
        cmd = getattr(self.director.sim, "_command", None)
        if callable(cmd):
            return True if cmd(
                "b2707/commands/afcs/fd/pilot/on" if on
                else "b2707/commands/afcs/fd/pilot/off"
            ) else None
        return None

    def autopilot(self, on: bool) -> bool | None:
        cmd = getattr(self.director.sim, "_command", None)
        if callable(cmd):
            return True if cmd(
                "b2707/commands/avionics/ap/2/on" if on
                else "b2707/commands/avionics/ap/2/off"
            ) else None
        return None

    def transponder_mode(self, mode: int) -> bool | None:
        cmd = getattr(self.director.sim, "_command", None)
        if not callable(cmd):
            return None
        # SimConnect enum: 1=standby, 3=on (TA), 4=alt (TA/RA)
        if int(mode) <= 1:
            return True if cmd("b2707/commands/tcas/pilot/standby") else None
        if int(mode) == 3:
            return True if cmd("b2707/commands/tcas/pilot/ta_only") else None
        if int(mode) >= 4:
            return True if cmd("b2707/commands/tcas/pilot/ta_ra") else None
        return None


__all__ = ["B2707Adapter"]
