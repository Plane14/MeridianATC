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
    # Semantic dual-sim descriptors (preferred over sim-named flags above).
    airport_data_source: str = "navdb"
    traffic_backend: str = "none"
    supports_gsx: bool = False
    supports_follow_me: bool = False
    supports_route_overlay: bool = False
    supports_fms_load: bool = False
    supports_weather_probe: bool = False
    supports_native_pushback_planner: bool = False


@dataclass(frozen=True)
class AutomationEnvelope:
    """What autonomous flight means for one aircraft on one simulator.

    The simulator capability alone used to decide this. That confused the
    provider with the aeroplane: the same axis support means a complete
    fixed-wing machine, while a rotorcraft still needs collective, cyclic
    and pedal control plus rotor-specific procedures. The envelope is the
    single place that combines the two.
    """

    simulator: SimulatorCapabilities
    aircraft_class: str
    fixed_wing: bool
    rotorcraft: bool
    powered_lift: bool
    axes: bool
    full_control: bool
    airborne_autopilot_only: bool
    ifr_capable: bool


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
        airport_data_source="simconnect_facilities",
        traffic_backend="simconnect_ai",
        supports_gsx=True,
        supports_follow_me=False,
        supports_route_overlay=False,
        supports_fms_load=False,
        supports_weather_probe=False,
        supports_native_pushback_planner=False,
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
        airport_data_source="apt_dat",
        traffic_backend="xplane_plugin",
        supports_gsx=False,
        supports_follow_me=True,
        supports_route_overlay=True,
        supports_fms_load=True,
        supports_weather_probe=True,
        supports_native_pushback_planner=True,
    ),
}


def capabilities(source: str) -> SimulatorCapabilities:
    return _PROVIDERS.get(source, _MANUAL)


def automation_envelope(state: AircraftState) -> AutomationEnvelope:
    """Combine simulator control support with the aircraft being flown."""
    cap = capabilities(state.source)
    try:
        # Local import: the classifier is an ATC concern, while this module
        # is the low-level simulator capability surface other ATC code reads.
        from ..atc.aircraft_class import HELICOPTER, POWERED_LIFT, of_state
        cls = of_state(state).name
    except Exception:
        # A partially populated state during connection is still an
        # aeroplane-shaped aircraft: the conservative fallback below is
        # fixed-wing airborne assistance, never a pretend helicopter.
        HELICOPTER, POWERED_LIFT = "helicopter", "powered_lift"
        cls = ""
    rotorcraft = cls == HELICOPTER
    powered_lift = cls == POWERED_LIFT
    axes = bool(cap.flight_axes)
    full = bool(cap.autofly and axes)
    airborne_only = bool(cap.autofly and not axes
                         and not rotorcraft and not powered_lift)
    return AutomationEnvelope(
        simulator=cap,
        aircraft_class=cls,
        fixed_wing=not rotorcraft and not powered_lift,
        rotorcraft=rotorcraft,
        powered_lift=powered_lift,
        axes=axes,
        full_control=full,
        airborne_autopilot_only=airborne_only,
        # IFR is a procedure contract, not a fixed-wing feature. Rotorcraft
        # fly vectors, level/speed assignments and controller clearances;
        # what they do not borrow is the runway/ILS phase machine.
        ifr_capable=bool(cap.autofly),
    )


def autofly_limit(state: AircraftState) -> str:
    code = str(getattr(state, "type_code", "") or "").strip().upper()
    title = str(getattr(state, "title", "") or "").lower()
    if code == "BALL" or "hot air balloon" in title or "hotairballoon" in title:
        return ("Autonomous flight control is not available for hot air balloons "
                "(no burner/vent sim controls); radios and checklists stay active.")
    if code == "ORNI" or "ornithopter" in title:
        return ("Autonomous flight control is not available for ornithopters "
                "(non-aerodynamic flapping kinematics); radios and checklists stay active.")
    if int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1) == 4 \
            and getattr(state, "on_ground", True):
        return ("Rocket-powered launch/orbit remains manual on this airframe; "
                "unpowered glide recovery is supported once airborne.")
    env = automation_envelope(state)
    if not env.simulator.autofly:
        return "Autonomous aircraft control is not available for this source."
    if not env.full_control and (state.on_ground or env.rotorcraft):
        return ("Full aircraft control is not available on this simulator. "
                "Use airborne fixed-wing autopilot assistance; taxi, takeoff, "
                "landing, go-around and rotorcraft controls remain manual.")
    return ""
