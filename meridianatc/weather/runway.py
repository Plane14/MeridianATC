"""Translate simulator surface observations into estimated runway codes."""

from __future__ import annotations

from ..sim.state import AircraftState

_XPLANE_CODES = (6, 5, 5, 5, 2, 2, 2, 5, 3, 3, 1, 1, 1, 1, 1, 1)
_MSFS_CODES = {0: 6, 1: 5, 2: 1, 3: 3}


def condition_code(state: AircraftState) -> int:
    """Estimate a uniform RCAM code; neither sim measures runway thirds.

    Wet, puddly, snowy and icy are simulator categories, not measurements
    of contaminant depth. Mixed snow/ice is treated as ice, not proof of
    one specific RCAM layering condition. Precipitation rate is not depth.
    """
    if state.stalled or state.relocated:
        return 6
    precip = state.ambient_precip_state
    if state.source == "xplane":
        friction = state.runway_friction
        if friction is not None and 0 < friction < len(_XPLANE_CODES):
            return _XPLANE_CODES[friction]
        snow, rain = bool(precip & 2), bool(precip & 4)
    elif state.source == "simconnect":
        if state.on_ground and state.on_any_runway and state.surface_info_valid:
            code = _MSFS_CODES.get(state.surface_condition, 6)
            if code < 6:
                return code
        snow, rain = bool(precip & 8), bool(precip & 4)
    else:
        return 6
    if snow and state.ambient_temperature_c <= 0:
        return 3
    return 5 if rain or snow else 6
