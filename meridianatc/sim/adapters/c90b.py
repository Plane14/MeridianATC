"""Laminar Research Beechcraft King Air C90B adapter (X-Plane 12)."""

from __future__ import annotations

import math
import time

from .base import AircraftAdapter

_FD_SWITCH_UP = "laminar/c90/avionics/switch/fd_up"
_FD_SWITCH_DN = "laminar/c90/avionics/switch/fd_dn"
_SERVOS_FDIR_OFF = "sim/autopilot/servos_fdir_off"
_DEBOUNCE_S = 1.0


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

    def reset(self) -> None:
        super().reset()
        self._last_fd_cmd = float("-inf")
        self._last_ap_cmd = float("-inf")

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

    def _fd_state(self) -> tuple[int | None, int | None]:
        fd_sw = self._alias("c90_fd_switch")
        if fd_sw is None:
            fd_sw = self._read_value("alias:c90_fd_switch")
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
        fd_sw, fd_mode = self._fd_state()
        if fd_sw == 1 and fd_mode in (1, 2):
            return True
        now = time.monotonic()
        if now - self._last_fd_cmd >= _DEBOUNCE_S:
            self._last_fd_cmd = now
            self._command(_FD_SWITCH_UP)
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
