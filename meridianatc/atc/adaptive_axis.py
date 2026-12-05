"""Shared adaptive axis, rate, slew, and authority estimation helpers."""

from __future__ import annotations


def heading_error_deg(want: float, have: float) -> float:
    """Shortest signed angular error in degrees (-180..180)."""
    return ((float(want) - float(have) + 540.0) % 360.0) - 180.0


def committed_error(err: float, commit: int) -> tuple[float, int]:
    """Keep near-180-degree turns committed to one direction until resolved."""
    if commit and abs(err) < 60.0:
        commit = 0
    if not commit and abs(err) > 150.0:
        commit = 1 if err > 0.0 else -1
    if commit:
        err = commit * max(60.0, abs(err))
    return err, commit


def slew_toward(prev: float, want: float, dt: float,
                up_per_s: float, down_per_s: float,
                lo: float = 0.0, hi: float = 1.0) -> float:
    """Rate-limit movement toward ``want`` within [lo, hi]."""
    clamped = max(lo, min(hi, float(want)))
    if clamped > prev:
        return min(clamped, prev + up_per_s * max(0.0, dt))
    return max(clamped, prev - down_per_s * max(0.0, dt))


def slew_pedal(prev: float, want: float, base_slew: float) -> float:
    """Slew a bipolar pedal/steering axis, arresting swings at 3x speed."""
    step = want - prev
    slew = base_slew
    if want * prev < 0.0 or (want and abs(want) < abs(prev)):
        slew *= 3.0
    step = max(-slew, min(slew, step))
    return prev + step


def authority_for_band(bands: dict[int, float] | None, fallback: float,
                       gs: float, default: float,
                       floor: float = 5.0) -> float:
    """Resolve learned axis authority for the current groundspeed band."""
    from .autonomous._shared import _gs_band

    band_map = bands or {}
    band = _gs_band(gs)
    got = band_map.get(band)
    if got is None:
        for off in range(1, 6):
            got = band_map.get(band - off) or band_map.get(band + off)
            if got is not None:
                break
    if not got:
        got = fallback
    if got < floor:
        got = default
    return float(got)
