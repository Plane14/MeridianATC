"""Laminar Research Boeing 737-800 adapter (X-Plane 12)."""

from __future__ import annotations

import time

from .base import AircraftAdapter

_START_ENGAGE = {
    1: "sim/starters/engage_starter_1",
    2: "sim/starters/engage_starter_2",
}
_START_UP = {
    1: "laminar/B738/knob/starter1_up",
    2: "laminar/B738/knob/starter2_up",
}


class LaminarB738Adapter(AircraftAdapter):
    """Own the stock 737's spring-loaded GRD/OFF/CONT/FLT start knobs.

    Laminar's B738 XLua replaces the stock engage-starter commands with a
    toggle into GRD. The generic procedure calls ``starter(True)`` every tick;
    the second call therefore toggled the knob straight back out of GRD and
    the start never motored. Once cranking, only the custom knob-up command
    is a real starter cut: writing the stock ignition key off is overwritten
    by the script while the knob remains in GRD.
    """

    def __init__(self, director) -> None:
        super().__init__(director)
        self._cranking: set[int] = set()
        self._last_cmd: dict[tuple[int, bool], float] = {}

    def reset(self) -> None:
        super().reset()
        self._cranking.clear()
        self._last_cmd.clear()

    def _position(self, engine: int) -> int | None:
        value = self._alias(f"b738_starter{engine}")
        if value is None:
            return None
        try:
            return int(round(float(value)))
        except (TypeError, ValueError, OverflowError):
            return None

    def _debounced(self, engine: int, on: bool, interval: float) -> bool:
        now = time.monotonic()
        key = (engine, on)
        if now - self._last_cmd.get(key, float("-inf")) < interval:
            return False
        self._last_cmd[key] = now
        return True

    def starter(self, on: bool, engine: int) -> bool | None:
        if engine not in _START_ENGAGE:
            return None
        pos = self._position(engine)
        if on:
            if pos == -1:
                self._cranking.add(engine)
                return True
            if not self._debounced(engine, True, 1.0):
                return True
            if self._command(_START_ENGAGE[engine]):
                self._cranking.add(engine)
                return True
            return None

        if pos is not None:
            if pos != -1:
                self._cranking.discard(engine)
                return True
        elif engine not in self._cranking:
            return None

        if not self._debounced(engine, False, 1.0):
            return True
        if self._command(_START_UP[engine]):
            self._cranking.discard(engine)
            return True
        return None
