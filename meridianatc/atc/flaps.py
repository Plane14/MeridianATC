"""Shared flap-detent snapping helpers.

Prevents the First Officer and control layer from commanding fractional
lever positions between physical detents (e.g. ``0.5`` on a four-position
flap lever, which sits halfway between detent 1 at ``0.333`` and detent 2
at ``0.667``).
"""

from __future__ import annotations

import math


def snap_flap(fraction: float, detents: int = 0) -> tuple[int | None, float]:
    """Snap a ``0..1`` flap fraction to the nearest discrete detent.

    Returns ``(detent_index, snapped_ratio)``. When ``detents <= 1`` (count
    unpublished), returns ``(None, clamped_fraction)``. Non-finite inputs
    clamp safely to ``0.0`` (retracted).
    """
    try:
        raw = float(fraction)
    except (TypeError, ValueError):
        raw = 0.0
    if not math.isfinite(raw):
        return None, 0.0
    clamped = max(0.0, min(1.0, raw))
    try:
        count = int(detents or 0)
    except (TypeError, ValueError, OverflowError):
        count = 0
    if count <= 1:
        return None, clamped
    top = count - 1
    index = max(0, min(top, int(math.floor(clamped * top + 0.5))))
    return index, index / float(top)


def flap_detent_count(state) -> int:
    """Published flap handle detent count from an ``AircraftState`` (or 0)."""
    if state is None:
        return 0
    try:
        count = int(getattr(state, "flaps_detents", 0) or 0)
    except (TypeError, ValueError, OverflowError):
        return 0
    return count if count > 1 else 0
