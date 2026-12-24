"""Rotorcraft & powered-lift adapter for rotor/nacelle/clutch/brake commands."""

from __future__ import annotations

from .base import AircraftAdapter

# The collective's wire contract is source-specific:
# - MSFS 2024's AXIS_COLLECTIVE_SET is documented as unipolar 0..16384.
#   Older builds/helpers sent the signed joystick mapping (-16383..16383)
#   on that event, which puts flat pitch at mid-stick.
# - X-Plane's AXIS_COLLECTIVE_SET translator (xpcontrols) accepts the
#   signed -16384..16384 joystick axis and maps it onto prop_ratio_all.
# Both tolerate the named unipolar HELICOPTER_COLLECTIVE_SET / COLLECTIVE_SET
# events as a fallback for models/add-ons that only map those.
COLLECTIVE_AXIS = b"AXIS_COLLECTIVE_SET"
COLLECTIVE_NAMED = (b"HELICOPTER_COLLECTIVE_SET", b"COLLECTIVE_SET")
COLLECTIVE_MAX = 16384


def collective_unipolar_value(position_pct: float) -> int:
    """Validated MSFS unipolar collective payload, 0..16384."""
    pct = max(0.0, min(100.0, float(position_pct)))
    return max(0, min(COLLECTIVE_MAX,
                      int(round(pct / 100.0 * COLLECTIVE_MAX))))


def collective_signed_value(position_pct: float) -> int:
    """Validated X-Plane signed collective axis payload, -16383..16383."""
    pct = max(0.0, min(100.0, float(position_pct)))
    return max(-16383, min(16383,
                           int(round((pct / 100.0) * 32766.0 - 16383.0))))


def source_is_xplane(holder, state=None) -> bool:
    """Whether ``holder`` (a director, source or owner) is on X-Plane."""
    sim = getattr(holder, "sim", holder)
    if sim is not None:
        kind = str(getattr(sim, "kind", type(sim))).lower()
        if "xplane" in kind or "x-plane" in kind:
            return True
        if "simconnect" in kind or "msfs" in kind:
            return False
        source = str(getattr(state if state is not None else holder,
                             "source", "") or "").lower()
        if source == "xplane":
            return True
        if source in ("simconnect", "msfs"):
            return False
    source = str(getattr(state if state is not None else holder,
                         "source", "") or "").lower()
    return source == "xplane"


def send_collective(send, position_pct: float, *, xplane: bool = False) -> bool:
    """Send one validated collective command with documented fallbacks.

    ``send(event: bytes, value: int) -> bool`` is checked on every attempt:
    an event the source does not map must fall through to the named unipolar
    events rather than being treated as delivered.
    """
    raw = collective_unipolar_value(position_pct)
    if xplane:
        if send(COLLECTIVE_AXIS, collective_signed_value(position_pct)):
            return True
    else:
        if send(COLLECTIVE_AXIS, raw):
            return True
    for name in COLLECTIVE_NAMED:
        if send(name, raw):
            return True
    return False


class RotorcraftAdapter(AircraftAdapter):
    """Unified rotorcraft & powered-lift adapter."""

    def __init__(self, director, model: str = "") -> None:
        super().__init__(director)
        self.model = model

    def collective(self, position: float) -> bool | None:
        return send_collective(
            self.director.send, position,
            xplane=source_is_xplane(self.director))

    def thrust_vector(self, ratio: float) -> bool | None:
        ratio = max(0.0, min(1.0, float(ratio)))
        if self.director.write("THRUST VECTOR RATIO", ratio):
            return True
        if self.director.send(b"THRUST_VECTOR_SET", int(round(ratio * 100.0))):
            return True
        return self.director.send(b"NACELLE_TILT_SET", int(round(ratio * 100.0)))


__all__ = [
    "RotorcraftAdapter",
    "COLLECTIVE_AXIS",
    "COLLECTIVE_NAMED",
    "collective_unipolar_value",
    "collective_signed_value",
    "source_is_xplane",
    "send_collective",
]
