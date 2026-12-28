"""Laminar Research McDonnell Douglas MD-82 adapter (X-Plane 12)."""

from __future__ import annotations

import time

from .base import AircraftAdapter

_STARTER_COMMANDS = {
    1: "sim/starters/engage_starter_1",
    2: "sim/starters/engage_starter_2",
}


class LaminarMD82Adapter(AircraftAdapter):
    """Hold the stock MD-82 starter command without tripping its helper latch.

    The MD-82 XLua ignition script rewrites both ignition keys to OFF every
    frame unless its own six-second ``keep_ignition`` helper is active, so the
    generic key write is erased and a one-shot starter command only motors for
    a frame. The helper is deliberately not used here: it triggers only after
    a hold longer than 2.5 seconds and then keeps the starter for six seconds
    beyond the commanded cut. Shorter overlapping Web API holds keep the real
    starter command continuously pressed while remaining bounded at the cut.
    """

    _HOLD_S = 2.4
    _REFRESH_S = 1.8

    def __init__(self, director) -> None:
        super().__init__(director)
        self._last_start_cmd: dict[int, float] = {}

    def reset(self) -> None:
        super().reset()
        self._last_start_cmd.clear()

    def starter(self, on: bool, engine: int) -> bool | None:
        command = _STARTER_COMMANDS.get(engine)
        if command is None:
            return None
        if not on:
            # The overlapping timed holds expire by themselves within at most
            # 2.4 seconds. There is no published MD-82 control that cancels an
            # already-active X-Plane command sooner; sending shut_down would
            # pull fuel and mags and kill a healthy engine.
            self._last_start_cmd.pop(engine, None)
            return True
        now = time.monotonic()
        if now - self._last_start_cmd.get(engine, float("-inf")) < self._REFRESH_S:
            return True
        if self._command_duration(command, self._HOLD_S):
            self._last_start_cmd[engine] = now
            return True
        return None

    def _command_duration(self, command: str, duration: float) -> bool:
        sender = getattr(self._sim, "_command", None)
        if not callable(sender):
            return False
        try:
            return bool(sender(command, duration))
        except TypeError:
            return False
        except Exception:
            return False
