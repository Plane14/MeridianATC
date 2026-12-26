"""Devinci Boeing 2707-300 SST adapter using verified b2707.xpl non-toggle commands."""

from __future__ import annotations

import time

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

    def __init__(self, director) -> None:
        super().__init__(director)
        self._last_selector_cmd: dict[str, float] = {}

    def reset(self) -> None:
        super().reset()
        self._last_selector_cmd.clear()

    def _position(self, attr: str) -> int | None:
        raw = self._alias(attr)
        if raw is None:
            return None
        try:
            return int(round(float(raw)))
        except (TypeError, ValueError):
            return None

    def _selector_command(self, attr: str, wanted: int, command: str) -> bool:
        """Send one of the AFCS's non-toggle detent commands, at most once a second."""
        if self._position(attr) == wanted:
            return True
        now = time.monotonic()
        key = f"{attr}:{wanted}"
        if now - self._last_selector_cmd.get(key, float("-inf")) < 1.0:
            return True
        self._last_selector_cmd[key] = now
        return bool(self._command(command))

    def altitude(self, feet: float) -> bool | None:
        if callable(getattr(self._sim, "_dref", None)):
            return True if self._dref("b2707/afcs/selected_altitude_ft", feet) else None
        return None

    def vertical_speed(self, fpm: float) -> bool | None:
        if callable(getattr(self._sim, "_dref", None)):
            return True if self._dref("b2707/afcs/selected_vertical_speed_fpm", fpm) else None
        return None

    def altitude_capture_done(self, state, target: float) -> bool | None:
        position = self._position("b2707_altitude_switch_position")
        if position is None:
            return None
        return position == 2

    def altitude_arm(self) -> bool | None:
        # ALT SEL is the capture arm; unlike X-Plane's stock arm it is a
        # positive detent command, so it cannot toggle back off.
        return self._selector_command(
            "b2707_altitude_switch_position", 0,
            "b2707/commands/avionics/altitude_switch/sel")

    def alt_hold(self, on: bool) -> bool | None:
        return self._selector_command(
            "b2707_altitude_switch_position", 2 if on else 1,
            "b2707/commands/avionics/altitude_switch/hold" if on
            else "b2707/commands/avionics/altitude_switch/off")

    def vs_hold(self, on: bool) -> bool | None:
        # Pitch selector detents: 0 TURB, 1 OFF, 2 V/S, 3 AS, 4 PROF.
        return self._selector_command(
            "b2707_vertical_selector_position", 2 if on else 1,
            "b2707/commands/avionics/vertical_selector/2" if on
            else "b2707/commands/avionics/vertical_selector/1")

    def level_change(self, on: bool) -> bool | None:
        # AS is the B2707's airspeed-on-pitch climb/descent mode, the
        # aeroplane's equivalent of FLCH/LVL CHG.
        return self._selector_command(
            "b2707_vertical_selector_position", 3 if on else 1,
            "b2707/commands/avionics/vertical_selector/3" if on
            else "b2707/commands/avionics/vertical_selector/1")

    def gear(self, down: bool) -> bool | None:
        if callable(getattr(self._sim, "_command", None)):
            return True if self._command(
                "b2707/commands/gear/down" if down else "b2707/commands/gear/up"
            ) else None
        return None

    def on_phase(self, phase_name: str, state=None) -> None:
        if not callable(getattr(self._sim, "_command", None)):
            return
        if phase_name in ("preflight", "takeoff", "approach", "landing", "rollout"):
            self._command("b2707/commands/visor/extend")
        elif phase_name in ("cruise", "climb"):
            self._command("b2707/commands/visor/retract")

    def ensure_systems(self, state=None, *, powered: bool = False) -> bool | None:
        if not callable(getattr(self._sim, "_command", None)):
            return None
        self._command("b2707/commands/fuel/all_boost_pumps_on")
        for idx in range(1, 5):
            self._command(f"b2707/commands/electrical/gen_{idx}_on")
        return None

    def flight_director(self, on: bool) -> bool | None:
        if callable(getattr(self._sim, "_command", None)):
            return True if self._command(
                "b2707/commands/afcs/fd/pilot/on" if on
                else "b2707/commands/afcs/fd/pilot/off"
            ) else None
        return None

    def autopilot(self, on: bool) -> bool | None:
        if callable(getattr(self._sim, "_command", None)):
            return True if self._command(
                "b2707/commands/avionics/ap/2/on" if on
                else "b2707/commands/avionics/ap/2/off"
            ) else None
        return None

    def transponder_mode(self, mode: int) -> bool | None:
        if not callable(getattr(self._sim, "_command", None)):
            return None
        # SimConnect enum: 1=standby, 3=on (TA), 4=alt (TA/RA)
        if int(mode) <= 1:
            return True if self._command("b2707/commands/tcas/pilot/standby") else None
        if int(mode) == 3:
            return True if self._command("b2707/commands/tcas/pilot/ta_only") else None
        if int(mode) >= 4:
            return True if self._command("b2707/commands/tcas/pilot/ta_ra") else None
        return None


__all__ = ["B2707Adapter"]
