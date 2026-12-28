"""Laminar Boeing 747-400 adapter (X-Plane 12)."""

from __future__ import annotations

import time

from .base import AircraftAdapter

_START_SWITCH = {
    1: "laminar/B747/toggle_switch/engine_start1",
    2: "laminar/B747/toggle_switch/engine_start2",
    3: "laminar/B747/toggle_switch/engine_start3",
    4: "laminar/B747/toggle_switch/engine_start4",
}
_START_OFF = {
    1: "laminar/B747/toggle_switch/engine_start1_off",
    2: "laminar/B747/toggle_switch/engine_start2_off",
    3: "laminar/B747/toggle_switch/engine_start3_off",
    4: "laminar/B747/toggle_switch/engine_start4_off",
}


class LaminarB747Adapter(AircraftAdapter):
    """Use the B747's physical start switches and pneumatic start valves.

    The aircraft script motors an engine only while its start valve is open;
    with the valve closed it actively sends the stock shutdown command. The
    generic starter write therefore cannot start the aircraft and can pull
    fuel/mags off instead. The start switch itself is a toggle, so repeated
    procedure ticks must read the cockpit position rather than blindly pulse
    it again.
    """

    def __init__(self, director) -> None:
        super().__init__(director)
        self._requested: set[int] = set()
        self._last_cmd: dict[tuple[int, bool], float] = {}

    def reset(self) -> None:
        super().reset()
        self._requested.clear()
        self._last_cmd.clear()

    def _position(self, engine: int) -> int | None:
        value = self._alias(f"b747_start{engine}")
        if value is None:
            return None
        try:
            return int(round(float(value)))
        except (TypeError, ValueError, OverflowError):
            return None

    def _debounced(self, engine: int, on: bool, interval: float = 1.0) -> bool:
        now = time.monotonic()
        key = (engine, on)
        if now - self._last_cmd.get(key, float("-inf")) < interval:
            return False
        self._last_cmd[key] = now
        return True

    def starter(self, on: bool, engine: int) -> bool | None:
        if engine not in _START_SWITCH:
            return None
        pos = self._position(engine)
        if on:
            if pos == 1:
                self._requested.add(engine)
                return True
            if pos is None and engine in self._requested:
                return True
            if not self._debounced(engine, True):
                return True
            if self._command(_START_SWITCH[engine]):
                self._requested.add(engine)
                return True
            return None

        self._requested.discard(engine)
        if pos == 0:
            return True
        # Unlike the toggle, the explicit OFF command is idempotent. It is
        # safe even when the valve/switch already returned itself at cutout.
        if not self._debounced(engine, False):
            return True
        return True if self._command(_START_OFF[engine]) else None
