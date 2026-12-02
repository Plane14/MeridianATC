"""Capabilities are properties of the state provider, not the UI using it."""

from dataclasses import dataclass

from .state import AircraftState


@dataclass(frozen=True)
class SimulatorCapabilities:
    name: str
    live: bool = False
    facilities: bool = False
    lvars: bool = False
    autofly: bool = False
    xplane_traffic: bool = False
    flight_axes: bool = False
    # The tug pushes until it is told to stop (X-Plane's ground-ops
    # commands, SimConnect's TOGGLE_PUSHBACK -- a toggle the push runs
    # under until it is sent again), rather than a push of fixed length
    # that lets go itself.
    pushback_open_ended: bool = False
    supports_rpn: bool = False
    supports_input_events: bool = False
    supports_array_drefs: bool = False
    supports_pushback_direction: bool = False
    supports_vtol_vector: bool = False
    supports_rotor_clutch: bool = False
    supports_cabin_oxygen: bool = False
    supports_antiskid: bool = False
    reverse_needs_throttle: bool = False
    flc_pitch_only: bool = False
    ap_status_engaged: float = 1.0
    box_nav: bool = True
    max_engines: int = 16


_MANUAL = SimulatorCapabilities("Manual / replay")
_PROVIDERS = {
    "simconnect": SimulatorCapabilities(
        "Microsoft Flight Simulator",
        True,
        True,
        True,
        True,
        flight_axes=True,
        pushback_open_ended=True,
        supports_rpn=True,
        supports_input_events=True,
        supports_array_drefs=False,
        supports_pushback_direction=False,
        supports_vtol_vector=True,
        supports_rotor_clutch=True,
        supports_cabin_oxygen=False,
        supports_antiskid=True,
        reverse_needs_throttle=True,
        flc_pitch_only=False,
        ap_status_engaged=1.0,
        box_nav=True,
        max_engines=16,
    ),
    "xplane": SimulatorCapabilities(
        "X-Plane 12",
        live=True,
        autofly=True,
        xplane_traffic=True,
        flight_axes=True,
        pushback_open_ended=True,
        supports_rpn=False,
        supports_input_events=False,
        supports_array_drefs=True,
        supports_pushback_direction=True,
        supports_vtol_vector=True,
        supports_rotor_clutch=True,
        supports_cabin_oxygen=True,
        supports_antiskid=False,
        reverse_needs_throttle=False,
        flc_pitch_only=True,
        ap_status_engaged=2.0,
        box_nav=False,
        max_engines=16,
    ),
}


def capabilities(source: str) -> SimulatorCapabilities:
    return _PROVIDERS.get(source, _MANUAL)


def autofly_limit(state: AircraftState) -> str:
    cap = capabilities(state.source)
    if not cap.autofly:
        return "Autonomous aircraft control is not available for this source."
    if not cap.flight_axes and (state.on_ground or state.category == "Helicopter"):
        return ("Full aircraft control is not available on this simulator. "
                "Use airborne fixed-wing autopilot assistance; taxi, takeoff, "
                "landing, go-around and rotorcraft controls remain manual.")
    return ""
