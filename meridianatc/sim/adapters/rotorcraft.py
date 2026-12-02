"""Rotorcraft & powered-lift adapter for rotor/nacelle/clutch/brake commands."""

from __future__ import annotations

from .base import AircraftAdapter


class RotorcraftAdapter(AircraftAdapter):
    """Unified rotorcraft & powered-lift adapter."""

    def __init__(self, director, model: str = "") -> None:
        super().__init__(director)
        self.model = model

    def collective(self, position: float) -> bool | None:
        pct = max(0.0, min(100.0, float(position)))
        raw = int(round((pct / 100.0) * 16384))
        if self.director.send(b"HELICOPTER_COLLECTIVE_SET", raw):
            return True
        if self.director.send(b"COLLECTIVE_SET", raw):
            return True
        signed = int(round((pct / 50.0 - 1.0) * 16383))
        return self.director.send(b"AXIS_COLLECTIVE_SET", signed)

    def thrust_vector(self, ratio: float) -> bool | None:
        ratio = max(0.0, min(1.0, float(ratio)))
        if self.director.write("THRUST VECTOR RATIO", ratio):
            return True
        if self.director.send(b"THRUST_VECTOR_SET", int(round(ratio * 100.0))):
            return True
        return self.director.send(b"NACELLE_TILT_SET", int(round(ratio * 100.0)))


__all__ = ["RotorcraftAdapter"]
