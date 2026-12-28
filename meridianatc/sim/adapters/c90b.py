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
_TRIM_UP = "laminar/c90/fltctrl/switch/elev_trim_control_up"
_TRIM_DN = "laminar/c90/fltctrl/switch/elev_trim_control_dn"
_IGNITION_CMDS = {
    1: ("laminar/c90/powerplant/switch/ign_start_up_L",
        "laminar/c90/powerplant/switch/ign_start_dn_L"),
    2: ("laminar/c90/powerplant/switch/ign_start_up_R",
        "laminar/c90/powerplant/switch/ign_start_dn_R"),
}
_GEAR_HANDLE = "laminar/c90/gear/handle"
_GENERATOR_CMDS = {
    1: ("laminar/c90/electrical/switch/generator1_up",
        "laminar/c90/electrical/switch/generator1_dn"),
    2: ("laminar/c90/electrical/switch/generator2_up",
        "laminar/c90/electrical/switch/generator2_dn"),
}
_DEBOUNCE_S = 1.0
_IGNITION_DEBOUNCE_S = 0.35
_GENERATOR_DEBOUNCE_S = 0.35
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
        self._last_trim_cmd: float = float("-inf")
        self._last_ign_cmd: dict[int, float] = {}
        self._last_gen_cmd: dict[int, float] = {}

    def reset(self) -> None:
        super().reset()
        self._last_fd_cmd = float("-inf")
        self._last_ap_cmd = float("-inf")
        self._last_inv_cmd = float("-inf")
        self._last_trim_cmd = float("-inf")
        self._last_ign_cmd.clear()
        self._last_gen_cmd.clear()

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

    def _trim_control_pos(self) -> int | None:
        # The stock electric-trim dataref is not this interlock: XLua never
        # writes it, so it can read ON while the C90B trim failure is active.
        return _int_pos(self._read_alias_or_value("elev_trim_control"))

    def _ensure_trim_control(self, on: bool = True) -> bool:
        """Move the pedestal electric-trim interlock when it is confirmed wrong.

        XLua wires that switch to ``sim/operation/failures/rel_trim_elv``:
        off means the autopilot's pitch mode can be engaged yet cannot trim
        the aeroplane onto the commanded rate. The up/down commands are
        one-way detents rather than toggles, so repeating them is safe.
        """
        pos = self._trim_control_pos()
        wanted = 1 if on else 0
        if pos is None or pos == wanted:
            return False
        now = time.monotonic()
        if now - self._last_trim_cmd >= _DEBOUNCE_S:
            self._last_trim_cmd = now
            self._command(_TRIM_UP if on else _TRIM_DN)
        return True

    def _ignition_pos(self, index: int) -> int | None:
        attr = "ignition_on" if index == 1 else f"eng{index}_ignition_on"
        return _int_pos(self._read_alias_or_value(attr))

    def _move_ignition_switch(self, index: int, on: bool) -> bool | None:
        """Move XLua's three-detent ignition/start switch for one engine.

        UP from OFF selects ignition plus starter (1); DOWN from there
        returns OFF (0) and stops both. DOWN from OFF selects the momentary
        starter-only detent (-1), whose release is UP back to OFF. Driving
        the physical detents is necessary because the stock ignition dataref
        can stay in its start position after the C90B cockpit switch is OFF.
        """
        commands = _IGNITION_CMDS.get(index)
        if commands is None:
            return False
        pos = self._ignition_pos(index)
        if pos is None:
            return None
        desired = 1 if on else 0
        if pos == desired:
            return True
        now = time.monotonic()
        if now - self._last_ign_cmd.get(index, float("-inf")) < _IGNITION_DEBOUNCE_S:
            return True
        self._last_ign_cmd[index] = now
        up, dn = commands
        if on:
            if pos == -1:
                return self._command(up) and self._command(up)
            return self._command(up)
        if pos == 1:
            return self._command(dn)
        if pos == -1:
            return self._command(up)
        return True

    def _generator_pos(self, index: int) -> int | None:
        attr = "generator_on" if index == 1 else f"eng{index}_generator_on"
        return _int_pos(self._read_alias_or_value(attr))

    def _move_generator_switch(self, index: int, on: bool) -> bool | None:
        """Move one three-detent generator selector (-1 OFF, 0 ON, 1 RESET)."""
        commands = _GENERATOR_CMDS.get(index)
        if commands is None:
            return False
        pos = self._generator_pos(index)
        if pos is None:
            return None
        if on and pos in (0, 1):
            return True
        if not on and pos == -1:
            return True
        now = time.monotonic()
        if now - self._last_gen_cmd.get(index, float("-inf")) < _GENERATOR_DEBOUNCE_S:
            return True
        self._last_gen_cmd[index] = now
        up, dn = commands
        if on:
            # UP from OFF lands in the steady ON detent and XLua issues the
            # stock generator-on command. UP from ON is only the momentary
            # reset, so it is not needed for a normal ON write.
            return self._command(up)
        # DOWN always commands the stock generator off. From momentary RESET
        # the first DOWN only returns to ON, so a second one reaches OFF.
        if pos == 1:
            return self._command(dn) and self._command(dn)
        return self._command(dn)

    def starter(self, on: bool, engine: int) -> bool | None:
        """Cut the combined ignition/start switch when the starter is cut.

        Starter engagement itself remains on the generic stock path: the
        C90B's normal ignition write has already selected the XLua detent
        that both ignites and cranks, and a starter-only call must not
        invent ignition during a clearing crank. The combined cockpit
        switch still has to return to OFF when the procedure cuts the
        starter; otherwise XLua keeps its own sustained starter engaged.
        """
        if on:
            return None
        if engine not in _IGNITION_CMDS:
            return False
        pos = self._ignition_pos(engine)
        if pos is None:
            return None
        if pos == 0:
            return True
        return self._move_ignition_switch(engine, False)

    def write_system(self, variable: str, value: float) -> bool | None:
        if variable == "AUTOPILOT ELECTRIC TRIM":
            if value not in (0, 1):
                return False
            self._ensure_trim_control(bool(value))
            return True
        if variable.startswith("TURB ENG IGNITION SWITCH:"):
            try:
                index = int(variable.rsplit(":", 1)[1])
            except ValueError:
                return False
            if value not in (0, 1):
                return False
            return self._move_ignition_switch(index, bool(value))
        if variable.startswith("GENERAL ENG GENERATOR SWITCH:"):
            try:
                index = int(variable.rsplit(":", 1)[1])
            except ValueError:
                return False
            if value not in (0, 1):
                return False
            return self._move_generator_switch(index, bool(value))
        return None

    def gear(self, down: bool) -> bool | None:
        """Move XLua's owning gear-handle variable, not only the stock handle.

        ``C90_sys.lua`` replaces X-Plane's gear commands and copies this
        custom handle into ``sim/cockpit2/controls/gear_handle_down`` every
        frame. Writing only the stock handle is therefore reverted before
        the gear ever moves; writing the owning variable is the same path
        the cockpit lever and the replaced command use.
        """
        return True if self._dref(_GEAR_HANDLE, 1.0 if down else 0.0) else None

    def avionics(self, on: bool) -> bool | None:
        if on:
            self._ensure_inverter()
            self._ensure_trim_control(True)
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
        self._ensure_trim_control(True)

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
        self._ensure_trim_control(True)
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
