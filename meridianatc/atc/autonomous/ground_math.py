"""Pure ground/surface classification and taxi geometry helpers.

Stage-1 verbatim extraction of simulator/surface helpers from
``shared_helpers.py`` and crossing/pursuit geometry helpers from ``taxi.py``.
"""

from __future__ import annotations

from .. import auto_nav

# Crossing-hold geometry shared by the taxi follower (where to stop) and
# the radios (when the crew is "at the crossing" and asks to cross).
CROSSING_NOSE_MARGIN_M = 22.3
CROSSING_BARS_MARGIN_M = 10.0
CROSSING_REQUEST_HYSTERESIS_M = 15.0


# -- shared ground/source classification -----------------------------------
#
# The source of truth for "what simulator is this" is both the director's
# source object (``owner.sim``) and the live state's own ``source`` field:
# a replay or a manual state may set only one of them. These helpers are
# module-level so every mixin -- including small test fixtures that do not
# compose :class:`SharedHelpersMixin` -- can call the same rule.

def sim_is_xplane(owner, state) -> bool:
    """Whether the active source/state is X-Plane."""
    sim = getattr(owner, "sim", None)
    sim_kind = str(getattr(sim, "kind", type(sim))).lower()
    source = str(getattr(state, "source", "") or "").lower()
    return ("xplane" in sim_kind or "x-plane" in sim_kind
            or "xplane" in source or "x-plane" in source
            or source == "xp")


def sim_is_msfs(owner, state) -> bool:
    """Whether the active source/state is MSFS/SimConnect."""
    if sim_is_xplane(owner, state):
        return False
    sim = getattr(owner, "sim", None)
    sim_kind = str(getattr(sim, "kind", type(sim))).lower()
    source = str(getattr(state, "source", "") or "").lower()
    return ("simconnect" in sim_kind or "msfs" in sim_kind
            or "simconnect" in source or "msfs" in source)


def castor_direct_steer(owner, state, gs: float | None = None) -> bool:
    """Whether a castoring nosewheel flies on the direct steering write.

    X-Plane's wheel-steer override reaches a castered strut; MSFS's same
    event is unproven on free-castering gear, so the conservative answer
    there is differential braking. An unidentified source keeps the old
    direct-write behaviour unless plainly MSFS. Both ``owner.sim`` and
    ``state.source`` are consulted so taxi, line-up and the air-phase
    directional law agree for the same aeroplane.
    """
    if getattr(state, "on_ground", True) is False:
        return False
    if gs is not None:
        try:
            if float(gs) >= 25.0:
                return False
        except (TypeError, ValueError):
            pass
    if sim_is_xplane(owner, state):
        return True
    return not sim_is_msfs(owner, state)


def castor_brake_steered(owner, state, gs: float | None = None) -> bool:
    """Whether a free-castoring nosewheel is being turned on the brakes."""
    from .. import tailwheel
    if getattr(state, "on_ground", True) is False:
        return False
    if not tailwheel.is_castoring(state):
        return False
    if gs is not None:
        try:
            if float(gs) >= 25.0:
                return False
        except (TypeError, ValueError):
            pass
    return not castor_direct_steer(owner, state, gs)


def castor_rate_cap(owner, state, gs: float) -> float:
    """Shared castor turn-rate ceiling for geometry and control.

    Brake-steered castering (MSFS, and any source without a direct tiller)
    is capped at 3 deg/s at walking pace: dragging an inside brake cannot
    answer a brisk ramp figure and becomes a pivot/donut. A direct-steer
    castor keeps the full low-speed yaw-rate cap on X-Plane, while an
    unidentified/manual source uses the conservative 5 deg/s the taxi
    geometry assumes. ``taxi.py``'s corner geometry and
    ``ground_control``'s steering/line-up law both call this so the
    planning radius and the controller agree.
    """
    from .. import tailwheel
    from ._shared import _yaw_rate_cap
    try:
        gs_f = float(gs or 0.0)
    except (TypeError, ValueError):
        gs_f = 0.0
    cap = _yaw_rate_cap(gs_f)
    if gs_f < 10.0 and tailwheel.is_castoring(state):
        if castor_brake_steered(owner, state, gs_f):
            return min(cap, 3.0)
        if sim_is_xplane(owner, state):
            return cap
        return min(cap, 5.0)
    return cap


def surface_kind(owner, state) -> str:
    """Classify the surface under the wheels from both surface_type and
    the owner's on-water fallback."""
    try:
        surface = int(getattr(state, "surface_type", -1))
    except (TypeError, ValueError):
        surface = -1
    on_water = False
    fn = getattr(owner, "_on_water", None)
    if callable(fn):
        try:
            on_water = bool(fn(state))
        except Exception:
            on_water = False
    if surface == 2 or on_water:
        return "water"
    if surface == 1:
        return "grass"
    if surface in (3, 9, 13):
        return "dirt"
    if surface in (5, 15):
        return "snow"
    if surface == 6:
        return "ice"
    return "paved"


def surface_friction_for(owner, state) -> float:
    """Tyre-to-surface grip factor for braking and stopping figures."""
    from .. import tailwheel
    try:
        rate = float(getattr(state, "ambient_precip_rate_mmh", 0.0) or 0.0)
    except (TypeError, ValueError):
        rate = 0.0
    try:
        precip_state = int(getattr(state, "ambient_precip_state", 0) or 0)
    except (TypeError, ValueError):
        precip_state = 0
    temp_raw = getattr(state, "ambient_temperature_c", 15.0)
    try:
        temp = 15.0 if temp_raw is None else float(temp_raw)
    except (TypeError, ValueError):
        temp = 15.0
    try:
        ice_pct = float(getattr(state, "structural_ice_pct", 0.0) or 0.0)
    except (TypeError, ValueError):
        ice_pct = 0.0
    # Snow is precip-state bit 2 (2 or 6); bit 4 alone is ordinary rain.
    snow = bool(getattr(state, "snow", False)) or bool(precip_state & 2) \
        or ice_pct >= 20.0
    factor = tailwheel.surface_friction(
        precip_rate_mmh=rate, precip_state=precip_state,
        temperature_c=temp, snow=snow)
    kind = surface_kind(owner, state)
    if kind == "grass":
        factor = min(factor, 0.85)
    elif kind == "dirt":
        factor = min(factor, 0.80)
    elif kind == "water":
        factor = min(factor, 0.70)
    elif kind == "snow":
        factor = min(factor, 0.55)
    elif kind == "ice":
        factor = min(factor, 0.35)
    if ice_pct >= 20.0:
        factor = min(factor, 0.45)
    return max(0.2, min(1.0, factor))


def brake_grip_scale_for(owner, state) -> float:
    """Brake-command scale: 1.0 dry, lower on wet/icy pavement."""
    return 0.5 + 0.5 * surface_friction_for(owner, state)


# -- crossing & pursuit geometry -------------------------------------------

def crossing_hold_geometry(half_width_m: float, bars_stop_m: float,
                           gs_kt: float = 0.0,
                           grip: float = 1.0) -> tuple[float, float, float]:
    """Return ``(hold_m, stop_point_m, request_m)`` for a runway crossing.

    ``hold_m`` is the datum distance from the runway centreline at which
    the nose stands short of the bars. ``stop_point_m`` adds the
    speed-dependent stopping distance so the taxi follower brakes before
    the hold; wet/ice/low-grip surfaces stretch it. ``request_m`` is the
    outer band within which the stopped aircraft asks for its crossing,
    always wider than the stop point so the crew cannot stop short and
    fall silent (with hysteresis between stop and request).
    """
    half = max(0.0, float(half_width_m or 0.0))
    bars = max(0.0, float(bars_stop_m or 0.0))
    hold_m = max(half + CROSSING_NOSE_MARGIN_M,
                 half + bars + CROSSING_BARS_MARGIN_M)
    speed_ms = max(0.0, float(gs_kt or 0.0)) * 0.514444
    grip = max(0.2, min(1.0, float(grip or 1.0)))
    stop_m = (speed_ms * speed_ms
              + (2.0 if speed_ms < 0.6 else 10.0)) / grip
    stop_point_m = hold_m + stop_m
    return hold_m, stop_point_m, stop_point_m + CROSSING_REQUEST_HYSTERESIS_M


def _pursuit_leg(heading: float, path: list, seg: int) -> float:
    """The leg direction the pursuit's ask is bounded against.

    The ask is joining whichever leg it least departs from, not
    blindly the nearest segment: at a hairpin's apex both legs share
    the vertex, the strict distance tie in ``path_steering`` keeps the
    incoming one, and a bound measured off it clamps the return turn
    away from the route.
    """
    seg = min(seg, len(path) - 2)
    leg = auto_nav.bearing_deg(path[seg][0], path[seg][1],
                               path[seg + 1][0], path[seg + 1][1])
    if seg + 2 < len(path):
        nxt = auto_nav.bearing_deg(path[seg + 1][0], path[seg + 1][1],
                                   path[seg + 2][0], path[seg + 2][1])
        if abs((heading - nxt + 540.0) % 360.0 - 180.0) \
                < abs((heading - leg + 540.0) % 360.0 - 180.0):
            leg = nxt
    return leg


def _bounded_intercept(heading: float, leg_hdg: float,
                       rejoining: bool) -> float:
    """The pursuit's ask, bounded against the leg's own direction.

    A point beside the line is rejoined at a steady intercept, not
    steered at whatever bearing the lookahead happens to publish: the
    unbounded ask is what swung the demand ninety degrees a tick either
    side of the line -- the hunt for the taxi target. Off the line the
    intercept is a rejoin angle; on it, the ask stays inside a sweep
    the nose can make without crossing back through it.
    """
    intercept = ((heading - leg_hdg + 540.0) % 360.0) - 180.0
    cap = 65.0 if rejoining else 45.0
    return (leg_hdg + max(-cap, min(cap, intercept))) % 360.0
