"""Laminar Research Cirrus Vision SF50 adapter (X-Plane 12)."""

from __future__ import annotations

import time

from .base import AircraftAdapter

_IGNITION_UP = "laminar/SF50/ignition_up"
_IGNITION_DOWN = "laminar/SF50/ignition_down"
_START_STOP = "laminar/SF50/eng_start_stop_toggle"


class VisionSF50Adapter(AircraftAdapter):
    """Use the SF50's ignition knob and start/stop button.

    The stock SF50 XLua script runs ``shut_down`` every frame while its
    internal button state is shutdown. A generic ignition-key write therefore
    cannot start the engine no matter how often the starter command fires:
    the script immediately cancels it. The physical sequence is ignition
    knob RUN, then the start/stop button; the script owns the 54% N2 starter
    cut and turns the continuous igniter off itself.
    """

    def __init__(self, director) -> None:
        super().__init__(director)
        self._last_start_cmd = float("-inf")
        self._last_abort_cmd = float("-inf")

    def reset(self) -> None:
        super().reset()
        self._last_start_cmd = float("-inf")
        self._last_abort_cmd = float("-inf")

    def write_system(self, variable: str, value: float) -> bool | None:
        if variable != "TURB ENG IGNITION SWITCH:1":
            return None
        try:
            on = float(value) > 0.0
        except (TypeError, ValueError, OverflowError):
            return False
        if on:
            return True if self._command(_IGNITION_UP) else None
        # RUN is the normal in-flight knob position. At the end of a start
        # the script itself switches the continuous igniter off; moving the
        # cockpit knob back to OFF here would shut the engine down.
        return True

    def starter(self, on: bool, engine: int) -> bool | None:
        if engine != 1:
            return None
        now = time.monotonic()
        if on:
            if now - self._last_start_cmd < 2.0:
                return True
            if not self._command(_IGNITION_UP):
                return None
            if self._command(_START_STOP):
                self._last_start_cmd = now
                return True
            return None

        state = self._state()
        n2 = float(getattr(state, "eng_n2_pct", 0.0) or 0.0) \
            if state is not None else 0.0
        starter_active = bool(getattr(state, "starter_active", False)) \
            if state is not None else False
        if n2 >= 54.0 or not starter_active:
            return True
        if now - self._last_abort_cmd < 2.0:
            return True
        # The button script exposes no separate abort command. Below the
        # automatic cut, taking the ignition selector down is the only
        # published cockpit control that stops its held starter command.
        if self._command(_IGNITION_DOWN):
            self._last_abort_cmd = now
            return True
        return None
