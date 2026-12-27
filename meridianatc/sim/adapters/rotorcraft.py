"""Rotorcraft & powered-lift adapter for rotor/nacelle/clutch/brake commands."""

from __future__ import annotations

import math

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
    val = float(position_pct)
    if not math.isfinite(val):
        raise ValueError(f"collective position must be finite, got {position_pct!r}")
    pct = max(0.0, min(100.0, val))
    return max(0, min(COLLECTIVE_MAX,
                      int(round(pct / 100.0 * COLLECTIVE_MAX))))


def collective_signed_value(position_pct: float) -> int:
    """Validated X-Plane signed collective axis payload, -16383..16383."""
    val = float(position_pct)
    if not math.isfinite(val):
        raise ValueError(f"collective position must be finite, got {position_pct!r}")
    pct = max(0.0, min(100.0, val))
    return max(-16383, min(16383,
                           int(round((pct / 100.0) * 32766.0 - 16383.0))))


def source_is_xplane(holder, state=None) -> bool:
    """Whether ``holder`` (a director, source or owner) is on X-Plane."""
    sim = getattr(holder, "sim", holder)
    if sim is not None:
        sim_source = str(getattr(sim, "source", "") or "").lower()
        if sim_source == "xplane":
            return True
        if sim_source in ("simconnect", "msfs"):
            return False
        kind = str(getattr(sim, "kind", type(sim))).lower()
        if "xplane" in kind or "x-plane" in kind:
            return True
        if "simconnect" in kind or "msfs" in kind:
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
    try:
        val = float(position_pct)
    except (TypeError, ValueError):
        return False
    if not math.isfinite(val):
        return False
    raw = collective_unipolar_value(val)
    if xplane:
        if send(COLLECTIVE_AXIS, collective_signed_value(val)):
            return True
    else:
        if send(COLLECTIVE_AXIS, raw):
            return True
    return any(send(name, raw) for name in COLLECTIVE_NAMED)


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
        try:
            val = float(ratio)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(val):
            return False
        ratio = max(0.0, min(1.0, val))
        if self._write("THRUST VECTOR RATIO", ratio):
            return True
        send_ex = getattr(self._sim, "_send_ex", None)
        if callable(send_ex):
            try:
                if send_ex(b"AXIS_THRUST_VECTOR_HORIZONTAL_SET",
                           (0, int(round(ratio * 16383.0)))):
                    return True
            except Exception:
                pass
        return self._send(b"NACELLE_TILT_SET", int(round(ratio * 100.0)))


__all__ = [
    "RotorcraftAdapter",
    "COLLECTIVE_AXIS",
    "COLLECTIVE_NAMED",
    "collective_unipolar_value",
    "collective_signed_value",
    "source_is_xplane",
    "send_collective",
]
