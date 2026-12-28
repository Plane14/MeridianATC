"""S-97 Raider adapter (X-Plane)."""

from __future__ import annotations

import time

from .base import AircraftAdapter

_CONTROL_UP = "MARC/S97/Engine_Control_up"
_CONTROL_DOWN = "MARC/S97/Engine_Control_dwn"


class S97RaiderAdapter(AircraftAdapter):
    """Use the S-97's detented physical engine control.

    The aircraft script rewrites throttle, mixture, and the fuel selector
    from ``MARC/S97/Engine_Control`` every physics frame. Generic lever writes
    therefore last only one frame. Its detents are -1 fuel/both off, 0 fuel
    selected but mixture cut, 1 idle/start, and 2 fly. The cockpit control is
    moved by its own spring-loaded up/down commands; writing the position
    dataref directly bypasses the manipulator path.
    """

    def __init__(self, director) -> None:
        super().__init__(director)
        self._assumed = -1.0
        self._next_step_at = 0.0

    def reset(self) -> None:
        super().reset()
        self._assumed = -1.0
        self._next_step_at = 0.0

    def _position(self):
        raw = self._alias("s97_engine_control")
        try:
            return float(raw)
        except (TypeError, ValueError, OverflowError):
            return None

    def _control(self, target: float) -> bool:
        target = max(-1.0, min(2.0, float(target)))
        position = self._position()
        current = position if position is not None else self._assumed
        if abs(current - target) < 0.25:
            self._assumed = target
            return True

        now = time.monotonic()
        if now < self._next_step_at:
            return True
        step = 1.0 if target > current else -1.0
        command = _CONTROL_UP if step > 0.0 else _CONTROL_DOWN
        if not self._command(command):
            return False
        self._assumed = current + step
        # One detent a third of a second: repeated procedure ticks must not
        # machine-gun the spring-loaded control through fuel, idle, and fly
        # before the first cockpit readback has had a frame to arrive.
        self._next_step_at = now + 0.35
        return True

    def write_system(self, variable: str, value: float) -> bool | None:
        try:
            position = float(value)
        except (TypeError, ValueError, OverflowError):
            return False

        if variable.startswith("GENERAL ENG MIXTURE LEVER POSITION:"):
            # Rich is the start/idle detent; cutoff is the fully shut detent.
            return True if self._control(1.0 if position > 0.0 else -1.0) else None

        if variable.startswith("FUEL TANK SELECTOR:"):
            # Opening fuel without introducing it is the middle prestart
            # detent. Closing fuel is the fully shut detent.
            return True if self._control(0.0 if position != 0.0 else -1.0) else None

        return None

    def throttle(self, position: float) -> bool | None:
        try:
            position = float(position)
        except (TypeError, ValueError, OverflowError):
            return False
        if position >= 0.95:
            return True if self._control(2.0) else None
        # Idle and intermediate requests all leave the detent where it is.
        # Suppressing them is still required: the stock write would otherwise
        # fight the aircraft script for one frame on every tick.
        return True
