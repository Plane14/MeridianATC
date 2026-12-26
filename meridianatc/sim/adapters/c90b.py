"""Laminar Research Beechcraft King Air C90B adapter (X-Plane 12)."""

from __future__ import annotations

import math
import time

from .base import AircraftAdapter

_FD_SWITCH_UP = "laminar/c90/avionics/switch/fd_up"
_FD_SWITCH_DN = "laminar/c90/avionics/switch/fd_dn"
_FDIR_ON = "sim/autopilot/fdir_on"
_SERVOS_FDIR_OFF = "sim/autopilot/servos_fdir_off"
_INVERTER_UP = "laminar/c90/electrical/switch/inverter_selector_up"
_DEBOUNCE_S = 1.0
_INVERTER_PHASES = frozenset((
    "TAXI_OUT", "LINE_UP", "TAKEOFF", "CLIMB", "CRUISE", "DESCENT", "APPROACH",
))


def _int_pos(value) -> int | None:
    if value is None:
        return None
    try:
        num = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    if not math.isfinite(num):
        return None
    return int(round(num))


class KingAirC90BAdapter(AircraftAdapter):
    """Coordinates Laminar's C90B EFIS FD switch with stock XP12 AP commands.

    ``C90_sys.lua`` tracks a read-only ``laminar/c90/avionics/EFIS/switch_pos/fd``
    dataref and runs ``C90_autopilot_fd_monitor()`` every frame: if that switch
    reads 0 while ``autopilot_on == 1`` and ``flight_director_mode == 1``, it
    fires ``sim/autopilot/servos_fdir_off``. ``fd_up`` raises the switch and
    sends ``sim/autopilot/fdir_on`` when ``fd_mode == 0``; ``fd_dn`` only lowers
    the switch, so turning the FD off must also send ``servos_fdir_off``.
    """

    def __init__(self, director) -> None:
        super().__init__(director)
        self._last_fd_cmd: float = float("-inf")
        self._last_ap_cmd: float = float("-inf")
        self._last_inv_cmd: float = float("-inf")

    def reset(self) -> None:
        super().reset()
        self._last_fd_cmd = float("-inf")
        self._last_ap_cmd = float("-inf")
        self._last_inv_cmd = float("-inf")

    def _read_value(self, key: str):
        sim = self._sim
        if sim is None:
            return None
        getter = getattr(sim, "value", None)
        if callable(getter):
            try:
                value = getter(key)
                if value is not None:
                    return value
            except Exception:
                pass
        values = getattr(sim, "_values", None)
        if isinstance(values, dict):
            return values.get(key)
        return None

    def _read_alias_or_value(self, alias: str):
        val = self._alias(alias)
        if val is None:
            val = self._read_value("alias:" + alias)
        return val

    def _inverter_state(self) -> tuple[int | None, int | None, int | None]:
        inv_pos = _int_pos(self._read_alias_or_value("c90_inverter_pos"))
        inv0 = _int_pos(self._read_alias_or_value("c90_inverter_0"))
        inv1 = _int_pos(self._read_alias_or_value("c90_inverter_1"))
        return inv_pos, inv0, inv1

    def _inverter_confirmed_off(self) -> bool:
        inv_pos, inv0, inv1 = self._inverter_state()
        if inv0 == 1 or inv1 == 1 or inv_pos in (1, -1):
            return False
        if inv0 == 0 and inv1 == 0:
            return True
        return inv_pos == 0

    def _ensure_inverter(self) -> bool:
        """Select Inverter 1 on cold-start C90B airframes (verified live in XP12:
        flight_director_mode and servos_on both refuse to engage with inverters off)."""
        if not self._inverter_confirmed_off():
            return False
        now = time.monotonic()
        if now - self._last_inv_cmd >= _DEBOUNCE_S:
            self._last_inv_cmd = now
            self._command(_INVERTER_UP)
        return True

    def avionics(self, on: bool) -> bool | None:
        if on:
            self._ensure_inverter()
        return None

    def on_phase(self, phase_name: str, state=None) -> None:
        if str(phase_name or "").upper() not in _INVERTER_PHASES:
            return
        if state is not None and not (
            bool(getattr(state, "battery_master", False))
            or bool(getattr(state, "avionics_master", False))
        ):
            return
        self._ensure_inverter()

    def _fd_state(self) -> tuple[int | None, int | None]:
        fd_sw = self._read_alias_or_value("c90_fd_switch")
        fd_mode = self._read_value("fd_mode")
        return _int_pos(fd_sw), _int_pos(fd_mode)

    def flight_director(self, on: bool) -> bool | None:
        if not on:
            self._last_fd_cmd = float("-inf")
            self._last_ap_cmd = float("-inf")
            self._command(_FD_SWITCH_DN)
            if self._command(_SERVOS_FDIR_OFF):
                controls = getattr(self._sim, "_controls", None)
                clear = getattr(controls, "_clear_ap_pending", None)
                if callable(clear):
                    clear()
            return True
        if self._ensure_inverter():
            return True
        fd_sw, fd_mode = self._fd_state()
        if fd_sw == 1 and fd_mode in (1, 2):
            return True
        now = time.monotonic()
        if now - self._last_fd_cmd >= _DEBOUNCE_S:
            self._last_fd_cmd = now
            # If the cockpit FD switch already reads 1 yet X-Plane's fd_mode
            # stayed 0, send fdir_on directly instead of repeating fd_up.
            cmd = _FDIR_ON if fd_sw == 1 else _FD_SWITCH_UP
            self._command(cmd)
        return True

    def autopilot(self, on: bool) -> bool | None:
        if not on:
            self._last_fd_cmd = float("-inf")
            self._last_ap_cmd = float("-inf")
            self._send(b"AUTOPILOT_OFF", 0)
            return True
        self.flight_director(True)
        fd_sw, fd_mode = self._fd_state()
        if fd_sw != 1 or fd_mode not in (1, 2):
            return True
        now = time.monotonic()
        if now - self._last_ap_cmd >= _DEBOUNCE_S:
            self._last_ap_cmd = now
            self._send(b"AUTOPILOT_ON", 0)
        return True


__all__ = ["KingAirC90BAdapter"]
