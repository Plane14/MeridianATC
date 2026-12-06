"""Boeing family adapters (Zibo 737-800X, PMDG 737/747/777, iFly 737)."""

from __future__ import annotations

from .base import AircraftAdapter


class BoeingAdapter(AircraftAdapter):
    """Adapter hooks for Boeing add-ons across X-Plane and MSFS."""

    def __init__(self, director, model: str = "") -> None:
        super().__init__(director)
        self.model = model
        self._last_ap: tuple[bool, float] | None = None

    def autopilot(self, on: bool) -> bool | None:
        if self.model == "zibo_738":
            import time
            cmd = getattr(self.director.sim, "_command", None)
            if callable(cmd):
                now = time.monotonic()
                state = getattr(self.director.sim, "_state", None)
                current = getattr(state, "autopilot", None) if state is not None else None
                if current is not None and bool(current) == bool(on):
                    return True
                if self._last_ap is not None and self._last_ap[0] == bool(on) and (now - self._last_ap[1]) < 1.5:
                    return True
                self._last_ap = (bool(on), now)
                if on:
                    cmd("laminar/B738/autopilot/cmd_a_press")
                    return True
                cmd("laminar/B738/autopilot/disconnect_toggle")
                return True
        return None


__all__ = ["BoeingAdapter"]
