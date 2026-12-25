"""Boeing family adapters (Zibo 737-800X, PMDG 737/747/777, iFly 737)."""

from __future__ import annotations

import time

from .base import AircraftAdapter


class BoeingAdapter(AircraftAdapter):
    """Adapter hooks for Boeing add-ons across X-Plane and MSFS."""

    def __init__(self, director, model: str = "") -> None:
        super().__init__(director)
        self.model = model
        self._last_ap: tuple[bool, float] | None = None

    def reset(self) -> None:
        super().reset()
        self._last_ap = None

    def autopilot(self, on: bool) -> bool | None:
        if self.model == "zibo_738":
            command = getattr(self._sim, "_command", None)
            if callable(command):
                now = time.monotonic()
                state = self._state()
                current = getattr(state, "autopilot", None) \
                    if state is not None else None
                if current is not None and bool(current) == bool(on):
                    return True
                if self._last_ap is not None and self._last_ap[0] == bool(on) and (now - self._last_ap[1]) < 1.5:
                    return True
                self._last_ap = (bool(on), now)
                if on:
                    self._command("laminar/B738/autopilot/cmd_a_press")
                    return True
                self._command("laminar/B738/autopilot/disconnect_toggle")
                return True
        return None

    def flight_director(self, on: bool) -> bool | None:
        if self.model == "zibo_738":
            state = self._state()
            current = getattr(state, "flight_director", None) if state is not None else None
            if current is not None and bool(current) == bool(on):
                return True
            command = getattr(self._sim, "_command", None)
            if current is not None and callable(command):
                return True if self._command(
                    "laminar/B738/autopilot/flight_director_toggle") else None
            dref = getattr(self._sim, "_dref", None)
            if callable(dref):
                # Verified xlua edge-triggered switch in B738.zz.sim_cockpit.lua:418
                # (autopilot/fd_ca does not exist in Zibo 4.05.33).
                return True if self._dref(
                    "laminar/B738/switches/autopilot/fd_ca",
                    1.0 if on else 0.0,
                ) else None
        return None

    def engine_start_switch(self, index: int, mode: str) -> bool | None:
        """Set Zibo starter rotary detent (grd|off|cont|flt), verified zibomod.xpl."""
        if self.model != "zibo_738" or index not in (1, 2):
            return None
        detent = str(mode or "").strip().lower()
        if detent not in ("grd", "off", "cont", "flt"):
            return None
        if callable(getattr(self._sim, "_command", None)):
            return True if self._command(
                f"laminar/B738/rotary/eng{index}_start_{detent}") else None
        return None

    def fuel_cutoff(self, index: int, cutoff: bool) -> bool | None:
        """Move Zibo fuel start lever (cutoff|idle), verified zibomod.xpl."""
        if self.model != "zibo_738" or index not in (1, 2):
            return None
        if callable(getattr(self._sim, "_command", None)):
            act = "cutoff" if cutoff else "idle"
            return True if self._command(
                f"laminar/B738/engine/mixture{index}_{act}") else None
        return None

    def autothrottle(self, on: bool) -> bool | None:
        if self.model != "zibo_738":
            return None
        state = self._state()
        current = getattr(state, "autothrottle", None) if state is not None else None
        if current is not None and bool(current) == bool(on):
            return True
        if callable(getattr(self._sim, "_command", None)):
            return True if self._command(
                "laminar/B738/autopilot/autothrottle_arm_toggle") else None
        return None

    def gear(self, down: bool) -> bool | None:
        if self.model == "zibo_738" and callable(
                getattr(self._sim, "_command", None)):
            return True if self._command(
                "laminar/B738/push_button/gear_down" if down
                else "laminar/B738/push_button/gear_up"
            ) else None
        return None

    def heading_bug(self, degrees: float) -> bool | None:
        if self.model == "zibo_738" and callable(
                getattr(self._sim, "_dref", None)):
            return True if self._dref(
                "laminar/B738/autopilot/mcp_hdg_dial",
                float(degrees) % 360.0) else None
        return None

    def altitude(self, feet: float) -> bool | None:
        if self.model == "zibo_738" and callable(
                getattr(self._sim, "_dref", None)):
            return True if self._dref(
                "laminar/B738/autopilot/mcp_alt_dial", float(feet)) else None
        return None


__all__ = ["BoeingAdapter"]
