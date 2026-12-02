"""Boeing family adapters (Zibo 737-800X, PMDG 737/747/777, iFly 737)."""

from __future__ import annotations

from .base import AircraftAdapter


class BoeingAdapter(AircraftAdapter):
    """Adapter hooks for Boeing add-ons across X-Plane and MSFS."""

    def __init__(self, director, model: str = "") -> None:
        super().__init__(director)
        self.model = model

    def autopilot(self, on: bool) -> bool | None:
        if self.model == "zibo_738":
            cmd = getattr(self.director.sim, "_command", None)
            if callable(cmd):
                if on:
                    cmd("laminar/B738/autopilot/cmd_a_press")
                    return True
                cmd("laminar/B738/autopilot/disconnect_toggle")
                return True
        return None


__all__ = ["BoeingAdapter"]
