"""CH-53E adapter for the XP12 community helicopter (X-Plane 12)."""

from __future__ import annotations

import time

from .base import AircraftAdapter

_STARTER_COMMANDS = {
    1: "CH53/CMND/Engine1_up",
    2: "CH53/CMND/Engine2_up",
    3: "CH53/CMND/Engine3_up",
}


class CH53EAdapter(AircraftAdapter):
    """Hold the CH-53's physical spring-loaded engine start selectors.

    The aircraft does not use X-Plane's ordinary ``engage_starter`` commands.
    Its custom selector first turns the magnetos on, then while the selector
    remains held engages ``engage_start_run``; releasing the selector returns
    it to the run detent and stops the starter. A one-shot command therefore
    cannot motor the engine. Short overlapping timed holds keep the selector
    physically held while staying bounded at the starter cut.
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
            # The spring-loaded selector returns to run when the final timed
            # hold expires; pushing it down would shut the engine/fuel off.
            self._last_start_cmd.pop(engine, None)
            return True
        now = time.monotonic()
        if now - self._last_start_cmd.get(engine, float("-inf")) < self._REFRESH_S:
            return True
        sender = getattr(self._sim, "_command", None)
        if not callable(sender):
            return None
        try:
            ok = bool(sender(command, self._HOLD_S))
        except TypeError:
            return None
        except Exception:
            return None
        if ok:
            self._last_start_cmd[engine] = now
            return True
        return None
