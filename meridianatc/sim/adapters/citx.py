"""Laminar Research Cessna Citation X adapter (X-Plane 12)."""

from __future__ import annotations

import time

from .base import AircraftAdapter

_STARTER_COMMANDS = {
    1: "laminar/CitX/engine/cmd_starter_left",
    2: "laminar/CitX/engine/cmd_starter_right",
}
_STARTER_STOP = "laminar/CitX/engine/cmd_starter_stop"


class CitationXAdapter(AircraftAdapter):
    """Use the Citation X's held custom starter buttons.

    The stock Citation X XLua script replaces X-Plane's starter commands and
    copies ``ignition_key = 4 * timer`` every frame. A one-shot command never
    satisfies its ``phase == 1 and duration > 0.1`` button logic, and direct
    ignition-key writes are erased on the next frame, so the generic crank is
    discarded before the engine motors. X-Plane's Web API command activation
    can hold a command long enough to be a real button press; the script then
    owns the 40% N2 automatic cut.
    """

    def __init__(self, director) -> None:
        super().__init__(director)
        self._last_start_cmd: dict[int, float] = {}
        self._last_stop_cmd = float("-inf")

    def reset(self) -> None:
        super().reset()
        self._last_start_cmd.clear()
        self._last_stop_cmd = float("-inf")

    def _held_command(self, command: str, duration: float) -> bool:
        sender = getattr(self._sim, "_command", None)
        if not callable(sender):
            return False
        try:
            return bool(sender(command, duration))
        except TypeError:
            return False
        except Exception:
            return False

    def starter(self, on: bool, engine: int) -> bool | None:
        now = time.monotonic()
        if on:
            command = _STARTER_COMMANDS.get(engine)
            if command is None:
                return None
            if now - self._last_start_cmd.get(engine, float("-inf")) < 1.5:
                return True
            if self._held_command(command, 0.3):
                self._last_start_cmd[engine] = now
                return True
            return None
        if now - self._last_stop_cmd < 1.0:
            return True
        if self._held_command(_STARTER_STOP, 0.2):
            self._last_stop_cmd = now
            return True
        return None
