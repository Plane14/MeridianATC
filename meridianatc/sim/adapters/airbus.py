"""Airbus family adapters (FBW A32NX/A380X, Fenix, ToLiss, iniBuilds, MAD A320)."""

from __future__ import annotations

from .base import AircraftAdapter


class AirbusAdapter(AircraftAdapter):
    """Best-effort adapter hooks for Airbus study-level add-ons across MSFS & X-Plane."""

    def __init__(self, director, model: str = "") -> None:
        super().__init__(director)
        self.model = model

    def seatbelts(self, on: bool) -> bool | None:
        # Avoid blind toggle on FBW/MAD where explicit switch write works via MSFS/XP aliases.
        if self.model in ("fbw_a32nx", "fbw_a380x", "mad_a320") and self.director.write(
            "CABIN SEATBELTS ALERT SWITCH", 1.0 if on else 0.0
        ):
            return True
        return None

    def ensure_systems(self, state=None, *, powered: bool = False) -> bool | None:
        if self.model in ("fbw_a32nx", "fbw_a380x"):
            self.director.write("ELECTRICAL MASTER BATTERY", 1.0)
            self.director.write("APU SWITCH", 1.0)
        return None

    def wing_anti_ice(self, on: bool) -> bool | None:
        return None


__all__ = ["AirbusAdapter"]
