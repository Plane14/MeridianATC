"""Exercise the real FO director against the X-Plane UDP translation layer."""

from __future__ import annotations

from unittest.mock import Mock

import pytest
from test_xplane import FakeXPlane, eventually

from meridianatc.atc.ap import FlightDirector
from meridianatc.sim.capabilities import (
    autofly_limit,
    automation_envelope,
    capabilities,
)
from meridianatc.sim.state import AircraftState
from meridianatc.sim.xpcontrols import AP, FLAPS, HSI, READS, THROTTLE
from meridianatc.sim.xplane import EXTRA, XPlaneSource


@pytest.fixture
def xp():
    peer = FakeXPlane()
    peer.values[READS["control:autothrottle"]] = -1
    source = XPlaneSource(port=peer.port, discovery_s=0, timeout_s=.2)
    try:
        assert source.connect()
        eventually(lambda: all(key in source._values for key in READS))
        yield peer, source
    finally:
        source.close()
        peer.close()


@pytest.mark.parametrize("event,value,path,expected", [
    ("AP_HEADING_BUG_SET_EX1", 8192, AP + "heading_dial_deg_mag_pilot", 180),
    ("AP_HDG_VAR_SET", -10, AP + "heading_dial_deg_mag_pilot", 350),
    ("HEADING_BUG_SET", 370, AP + "heading_dial_deg_mag_pilot", 10),
    ("AP_ALT_VAR_SET_ENGLISH", 12000, AP + "altitude_dial_ft", 12000),
    ("AP_VS_VAR_SET_ENGLISH", -750, AP + "vvi_dial_fpm", -750),
    ("AP_SPD_VAR_SET", 180, AP + "airspeed_dial_kts", 180),
    ("AP_SPD_VAR_SET_EX1", 18025, AP + "airspeed_dial_kts", 180.25),
    ("FLAPS_SET", 8191.5, FLAPS, .5),
    ("AXIS_FLAPS_SET", -16383, FLAPS, 0),
    ("GEAR_SET", 0, "sim/cockpit2/controls/gear_handle_down", 0),
    ("AP_NAV_SELECT_SET", 2, HSI, 1),
    ("SPOILERS_ARM_ON", 0, "sim/cockpit2/controls/speedbrake_ratio", -.5),
    ("THROTTLE_FULL", 0, THROTTLE + "_all", 1),
    # Trim events keep their own documented ranges: both elevator trim
    # events are bipolar (-16383..16383/16384 per MSFS SDK), and aileron
    # and rudder trims are percent -- none of them the axes' 16K scale.
    ("AXIS_ELEV_TRIM_SET", 8191, "sim/cockpit2/controls/elevator_trim", 8191 / 16383),
    ("AXIS_ELEV_TRIM_SET", -16383, "sim/cockpit2/controls/elevator_trim", -1),
    ("ELEVATOR_TRIM_SET", 8191, "sim/cockpit2/controls/elevator_trim", 8191 / 16383),
    ("ELEVATOR_TRIM_SET", -16383, "sim/cockpit2/controls/elevator_trim", -1),
    ("AILERON_TRIM_SET", 50, "sim/cockpit2/controls/aileron_trim", .5),
    ("RUDDER_TRIM_SET", -50, "sim/cockpit2/controls/rudder_trim", -.5),
])
def test_event_datarefs(xp, event, value, path, expected):
    peer, source = xp
    assert source._send(event.encode(), value)
    eventually(lambda: any(p == path and v == pytest.approx(expected) for p, v in peer.writes))


@pytest.mark.parametrize("event,command", [
    ("AUTOPILOT_ON", "sim/autopilot/servos_on"),
    ("AUTOPILOT_OFF", "sim/autopilot/servos_fdir_off"),
    ("GEAR_UP", "sim/flight_controls/landing_gear_up"),
    ("GEAR_DOWN", "sim/flight_controls/landing_gear_down"),
    ("ENGINE_AUTO_START", "sim/operation/auto_start"),
    ("ENGINE_AUTO_SHUTDOWN", "sim/starters/shut_down"),
    ("YAW_DAMPER_ON", "sim/systems/yaw_damper_on"),
    ("AUTO_THROTTLE_TO_GA", "sim/autopilot/take_off_go_around"),
])
def test_event_commands(xp, event, command):
    peer, source = xp
    assert source._send(event.encode(), 0)
    eventually(lambda: peer.commands == [command])


def test_parking_brake_writes_the_cockpit2_ratio_on_xplane_122(xp):
    """The documented park-brake commands are dead letters on a
    trapped-pressure hydraulic system: probed live on the 12.4.4 Baron,
    neither command nor the legacy ratio write ever released a brake the
    accumulator was holding, while the cockpit2 ratio engages and
    releases cleanly every time."""
    peer, source = xp
    source.version = 120200
    assert source._send(b"PARKING_BRAKE_SET", 1)
    assert source._send(b"PARKING_BRAKE_SET", 0)
    eventually(lambda: (
        "sim/cockpit2/controls/parking_brake_ratio", 1.0) in peer.writes
        and ("sim/cockpit2/controls/parking_brake_ratio", 0.0)
        in peer.writes)


def test_parking_brake_legacy_write_before_xplane_122(xp):
    peer, source = xp
    source.version = 120100
    assert source._send(b"PARKING_BRAKE_SET", 1)
    eventually(lambda: (
        "sim/cockpit2/controls/parking_brake_ratio", 1.0) in peer.writes)


def test_real_director_heading_altitude_vs_speed_and_engagement(xp):
    peer, source = xp
    director = FlightDirector(source)
    assert director.autopilot(True) and director.flight_director(True)
    assert director.heading(270) and director.altitude(15000)
    assert director.vertical_speed(-900) and director.vs_hold(True)
    assert director.speed(220.25) and director.airspeed_hold(True)
    assert director.autothrottle_arm()
    assert director.nav_source(1) and director.nav(True) and director.approach(True)
    assert director.flaps(.5) and director.gear(True) and director.parking_brake(False)
    eventually(lambda: "sim/flight_controls/landing_gear_down" in peer.commands)
    assert "sim/autopilot/servos_on" in peer.commands
    assert "sim/autopilot/heading" in peer.commands
    assert "sim/autopilot/vertical_speed_pre_sel" in peer.commands
    assert "sim/autopilot/NAV" in peer.commands and "sim/autopilot/approach" in peer.commands
    assert "sim/autopilot/fdir_on" in peer.commands
    assert (AP + "heading_dial_deg_mag_pilot", 270) in peer.writes
    assert (AP + "altitude_dial_ft", 15000) in peer.writes
    assert (AP + "vvi_dial_fpm", -900) in peer.writes
    assert (AP + "airspeed_dial_kts", 220.25) in peer.writes
    assert (AP + "autothrottle_enabled", 1) in peer.writes
    assert (AP + "autothrottle_enabled", 0) not in peer.writes
    # Engaging the AP must not grab the pilot's controls: none of the
    # stick, steering, brake or engine-lever overrides is an AP's to
    # latch. The flap write in this batch legitimately owns its
    # quadrant axis, the same way a lever write does.
    held = ("override_joystick", "override_wheel_steer",
            "override_toe_brakes", "override_throttles",
            "override_prop_pitch", "override_mixture")
    assert not any(any(flag in path for flag in held)
                   for path, _ in peer.writes)


def test_vertical_speed_dial_is_not_rewritten_for_sub_hundred_steps(xp):
    """The shaped capture slews the demand continuously, but a cockpit VS
    selector does not get twisted a few feet per minute at control-loop
    rate. Keep the coarse steps; do not shake the stock autopilot with
    every intermediate one."""
    peer, source = xp
    director = FlightDirector(source)
    assert director.vertical_speed(700)
    eventually(lambda: (AP + "vvi_dial_fpm", 700) in peer.writes)
    count = sum(1 for path, _ in peer.writes if path == AP + "vvi_dial_fpm")
    assert director.vertical_speed(740)
    assert director.vertical_speed(760)
    assert sum(1 for path, _ in peer.writes
               if path == AP + "vvi_dial_fpm") == count
    assert director.vertical_speed(800)
    eventually(lambda: (AP + "vvi_dial_fpm", 800) in peer.writes)


def test_autopilot_engagement_turns_the_flight_director_on(xp):
    """X-Plane's servos_on command is a no-op from FD-off, which was the
    live Baron's silent handover to nobody: every mode write "succeeded"
    while control:ap_on stayed zero. Engagement must raise the FD first."""
    peer, source = xp
    director = FlightDirector(source)
    assert director.autopilot(True)
    eventually(lambda: "sim/autopilot/fdir_on" in peer.commands
               and "sim/autopilot/servos_on" in peer.commands)


def test_autopilot_master_is_not_pressed_again_once_engaged(xp):
    """X-Plane's labelled master-on commands still behave as panel-button
    toggles. The FO asks every tick while its telemetry catches up; without
    a readback/pending guard the second press disconnects what the first
    just engaged."""
    peer, source = xp
    director = FlightDirector(source)
    assert director.autopilot(True)
    assert director.autopilot(True)
    assert director.autopilot(True)
    eventually(lambda: "sim/autopilot/servos_on" in peer.commands)
    assert peer.commands.count("sim/autopilot/fdir_on") == 1
    assert peer.commands.count("sim/autopilot/servos_on") == 1
    peer.values[EXTRA["fd_mode"]] = 2
    peer.values[EXTRA["autopilot_mode"]] = 1
    eventually(lambda: source._values.get("fd_mode") == 2
               and source._values.get("autopilot_mode") == 1)
    assert director.autopilot(True)
    assert peer.commands.count("sim/autopilot/fdir_on") == 1
    assert peer.commands.count("sim/autopilot/servos_on") == 1


@pytest.mark.parametrize("root,status,command", [
    ("AP_HDG_HOLD", "heading_status", "heading"),
    ("AP_NAV1_HOLD", "nav_status", "NAV"),
    ("AP_LOC_HOLD", "nav_status", "NAV"),
    ("AP_APR_HOLD", "approach_status", "approach"),
    ("AP_ALT_HOLD", "altitude_hold_status", "altitude_hold"),
    ("AP_VS", "vvi_status", "vertical_speed_pre_sel"),
    ("FLIGHT_LEVEL_CHANGE", "speed_status", "level_change"),
])
def test_mode_requests_are_idempotent_before_and_after_feedback(xp, root, status, command):
    peer, source = xp
    assert source._send(root + "_ON", 0)
    assert source._send(root + "_ON", 0)
    eventually(lambda: len(peer.commands) == 1)
    assert peer.commands == ["sim/autopilot/" + command]
    peer.values[AP + status] = 2
    eventually(lambda: source._values["control:" + status] == 2)
    assert source._send(root + "_ON", 0)
    assert source._send(root + "_OFF", 0)
    assert source._send(root + "_OFF", 0)
    eventually(lambda: len(peer.commands) == 2)
    peer.values[AP + status] = 0
    eventually(lambda: source._values["control:" + status] == 0)
    assert source._send(root + "_OFF", 0)
    assert len(peer.commands) == 2


def test_switches_arm_mach_throttle_and_unknown_inputs(xp):
    peer, source = xp
    assert source._send("AUTO_THROTTLE_ARM", 0)
    assert source._send("AP_AIRSPEED_ON", 0)
    assert source._send("AUTO_THROTTLE_ARM", 0)
    assert source._send("AUTO_THROTTLE_DISCONNECT", 0)
    assert source.set_variable("AUTOPILOT MACH HOLD VAR", .78)
    assert source._send("AP_MACH_ON", 0)
    assert source.set_variable("GENERAL ENG THROTTLE LEVER POSITION:2", 65)
    assert source._send("MASTER_BATTERY_SET", 1)
    assert source._send("AVIONICS_MASTER_SET", 1)
    eventually(lambda: ("sim/cockpit2/switches/avionics_power_on", 1) in peer.writes)
    at = [value for path, value in peer.writes if path == AP + "autothrottle_enabled"]
    assert at == [0, 1, -1, 1]
    assert (AP + "airspeed_dial_kts_mach", pytest.approx(.78)) in peer.writes
    assert (THROTTLE + "[1]", pytest.approx(.65)) in peer.writes
    for i in range(8):
        assert (f"sim/cockpit2/electrical/battery_on[{i}]", 1) in peer.writes
    before = len(peer.writes), len(peer.commands)
    for name in (b"", b"\xff", b"UNKNOWN"):
        assert not source._send(name, 100)
    # The hand-flown channels now write datarefs rather than refuse:
    # the yoke ratios, the steer command and the brake ratios.
    for name, path in ((b"ELEVATOR_SET", "yoke_pitch_ratio"),
                       (b"AILERON_SET", "yoke_roll_ratio"),
                       (b"AXIS_RUDDER_SET", "yoke_heading_ratio"),
                       (b"STEERING_SET", "tire_steer_command_deg[0]"),
                       (b"AXIS_LEFT_BRAKE_SET", "left_brake_ratio"),
                       (b"AXIS_COLLECTIVE_SET", "prop_ratio_all")):
        assert source._send(name, 100)
        eventually(lambda p=path: any(p in w for w, _v in peer.writes))
    before = len(peer.writes), len(peer.commands)
    assert not source._send("FLAPS_SET", -1)
    assert not source._send("AP_NAV_SELECT_SET", 3)
    assert not source._send("AP_ALT_VAR_SET_ENGLISH", float("inf"))
    assert not source._send("STEERING_SET", -16385)
    assert not source.set_variable("AUTOPILOT ALTITUDE LOCK VAR", None)
    assert not source.set_variable("GENERAL ENG THROTTLE LEVER POSITION:17", 10)
    assert not source.set_variable("AUTOPILOT ALTITUDE LOCK VAR", 5000, unit="radians")
    assert before == (len(peer.writes), len(peer.commands))
    with source._lock:
        source._values.pop("control:nav_status", None)
    assert not source._send("AP_NAV1_HOLD_ON", 0)
    source.close()
    assert not source._send("AUTOPILOT_ON", 0)
    assert not source.set_variable("AUTOPILOT ALTITUDE LOCK VAR", 5000)
    assert not source._controls.pending


def test_armed_altitude_capture_is_released_before_a_vs_path(xp):
    peer, source = xp
    peer.values[AP + "altitude_hold_status"] = 1
    eventually(lambda: source._values["control:altitude_hold_status"] == 1)

    assert source._send("AP_ALT_HOLD_OFF", 0)
    eventually(lambda: "sim/autopilot/pitch_sync" in peer.commands)

    peer.values[AP + "altitude_hold_status"] = 0
    eventually(lambda: source._values["control:altitude_hold_status"] == 0)
    count = peer.commands.count("sim/autopilot/pitch_sync")
    assert source._send("AP_ALT_HOLD_OFF", 0)
    assert peer.commands.count("sim/autopilot/pitch_sync") == count


def test_altitude_capture_does_not_let_stale_vs_pending_cancel_alt_hold(xp):
    peer, source = xp
    assert source._send("AP_VS_ON", 0)
    peer.values[AP + "altitude_hold_status"] = 2
    eventually(lambda: source._values["control:altitude_hold_status"] == 2)
    assert source._send("AP_ALT_HOLD_ON", 0)
    assert source._send("AP_VS_OFF", 0)
    eventually(lambda: bool(peer.commands))
    assert peer.commands == ["sim/autopilot/vertical_speed_pre_sel"]


def test_flap_index_and_ap_state_require_real_values(xp):
    peer, source = xp
    peer.values[EXTRA["flap_detents"]] = 4
    peer.values[EXTRA["autopilot_mode"]] = 1
    eventually(lambda: source._values.get("flap_detents") == 4)
    assert source.set_variable("FLAPS HANDLE INDEX", 2)
    eventually(lambda: (FLAPS, pytest.approx(2 / 4)) in peer.writes)
    # servos_on, not the panel's autopilot_on/FD annunciation, is the
    # engagement readback: cockpit2 can show one with the servos still off.
    eventually(lambda: source.read().autopilot)
    peer.values[EXTRA["autopilot_mode"]] = 0
    peer.values[READS["control:ap_on"]] = 1
    eventually(lambda: not source.read().autopilot)


def test_two_position_flap_handle_accepts_both_indices(xp):
    peer, source = xp
    peer.values[EXTRA["flap_detents"]] = 1
    eventually(lambda: source._values.get("flap_detents") == 1)
    assert source.set_variable("FLAPS HANDLE INDEX", 1)
    assert not source.set_variable("FLAPS HANDLE INDEX", 2)
    eventually(lambda: (FLAPS, pytest.approx(1.0)) in peer.writes)
    assert source._send(b"FLAPS_SET", 3000)
    # A two-position lever snaps anything under half to the up stop,
    # rather than reaching for a non-existent middle detent.
    eventually(lambda: (FLAPS, pytest.approx(0.0)) in peer.writes)


def test_flap_event_uses_raw_xplane_detent_count(xp):
    peer, source = xp
    peer.values[EXTRA["flap_detents"]] = 2
    eventually(lambda: source._values.get("flap_detents") == 2)
    assert source._send(b"FLAPS_SET", 8192)
    # Three-position Baron handle: midpoint stays at the 1-of-2 notch (.5).
    eventually(lambda: (FLAPS, pytest.approx(0.5)) in peer.writes)


def test_main_bus_voltage_uses_a_live_bus_not_index_zero(xp):
    """The stock XP12 C172 powers bus index one while index zero reads
    zero; treating index zero as the main bus invents an electrical
    emergency on a healthy aeroplane."""
    peer, source = xp
    peer.values["sim/cockpit2/electrical/bus_volts[0]"] = 0.0
    peer.values["sim/cockpit2/electrical/bus_volts[1]"] = 28.0
    eventually(lambda: source.read().main_bus_volts == pytest.approx(28.0))
    peer.values["sim/cockpit2/electrical/bus_volts[1]"] = 0.0
    eventually(lambda: source.read().main_bus_volts == pytest.approx(0.0))


def test_fixed_pitch_propeller_is_not_put_under_prop_override(xp):
    """A fixed-pitch aeroplane has no propeller lever. Treating the write
    as a blade-angle override removes the structural propeller physics the
    engine needs for takeoff power."""
    peer, source = xp
    source._values["prop_type0"] = 0.0
    director = FlightDirector(source)
    assert director.prop(1.0)
    assert not any("override_prop_pitch" in path or "POINT_pitch_deg_use" in path
                   for path, _ in peer.writes)


def test_capabilities_cover_full_gate_to_gate_control():
    state = AircraftState(source="xplane", connected=True, on_ground=False)
    assert capabilities("xplane").autofly and capabilities("xplane").flight_axes
    assert not autofly_limit(state)
    state.category = "Helicopter"
    assert not autofly_limit(state)
    envelope = automation_envelope(state)
    assert envelope.rotorcraft and envelope.full_control
    assert envelope.ifr_capable
    for source in ("xplane", "simconnect"):
        rotor = automation_envelope(AircraftState(
            source=source, connected=True, category="Helicopter"))
        fixed = automation_envelope(AircraftState(
            source=source, connected=True, category="Airplane",
            type_code="C172"))
        assert rotor.full_control and rotor.ifr_capable
        assert fixed.fixed_wing and fixed.full_control
    assert capabilities("simconnect").flight_axes
    assert autofly_limit(AircraftState(source="manual", connected=True))


@pytest.mark.parametrize("phase,sub", [("taxi_out", "taxi"), ("takeoff", "roll"),
                                      ("landing", "flare"), ("approach", "go_around")])
def test_no_axis_sources_hand_back_before_executing(phase, sub):
    pytest.importorskip("scipy")
    from meridianatc.atc.autonomous import (
        AutonomousFlight,
        AutonomousPhase,
        AutonomousState,
    )

    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState(phase=AutonomousPhase(phase), sub=sub)
    fo._is_helicopter = False
    fo._enabled = True
    fo._handoff = Mock()
    fo._emit = Mock()
    aircraft = AircraftState(source="manual", connected=True, on_ground=False)
    fo._execute_phase(aircraft, 0)
    assert not fo.enabled
    fo._handoff.assert_called_once()
    assert fo._emit.call_args.args[-1] == "log.autofly_manual"


@pytest.mark.parametrize("event,value,axis,override", [
    ("AILERON_SET", 8191, "yoke_roll_ratio", "override_joystick_roll"),
    ("AILERON_SET", -16383, "yoke_roll_ratio", "override_joystick_roll"),
    ("ELEVATOR_SET", 16384, "yoke_pitch_ratio", "override_joystick_pitch"),
    ("AXIS_RUDDER_SET", -8192, "yoke_heading_ratio", "override_joystick_heading"),
    ("AXIS_CYCLIC_LATERAL_SET", 4096, "yoke_roll_ratio", "override_joystick_roll"),
    ("AXIS_CYCLIC_LONGITUDINAL_SET", -4096, "yoke_pitch_ratio", "override_joystick_pitch"),
    ("ROTOR_AXIS_TAIL_ROTOR_SET", 2048, "yoke_heading_ratio", "override_joystick_heading"),
])
def test_flight_axes_drive_yoke_ratios_and_overrides(xp, event, value, axis, override):
    peer, source = xp
    assert source._send(event.encode(), value)
    expected = max(-1.0, min(1.0, value / 16383.0))
    eventually(lambda: (f"sim/joystick/{axis}", pytest.approx(expected)) in peer.writes)
    assert (f"sim/operation/override/{override}", 1) in peer.writes


def test_director_trims_drive_the_trim_actuators(xp):
    peer, source = xp
    director = FlightDirector(source)
    assert director.trim_elevator(.5)
    assert director.trim_aileron(-.25)
    assert director.trim_rudder(1.0)
    eventually(lambda: ("sim/cockpit2/controls/elevator_trim",
                        pytest.approx(.5, abs=1e-3)) in peer.writes)
    eventually(lambda: ("sim/cockpit2/controls/rudder_trim",
                        pytest.approx(1.0, abs=1e-3)) in peer.writes)
    assert ("sim/cockpit2/controls/aileron_trim",
            pytest.approx(-.25, abs=1e-3)) in peer.writes
    # Trims are the cockpit's own actuators: no joystick override latches.
    assert not any("override_joystick" in path for path, _v in peer.writes)


def test_center_controls_releases_flight_controls_but_not_toe_brakes(xp):
    peer, source = xp
    for event in ("AILERON_SET", "ELEVATOR_SET", "AXIS_RUDDER_SET",
                  "STEERING_SET", "AXIS_LEFT_BRAKE_SET"):
        assert source._send(event.encode(), 100)
    assert source._send(b"CENTER_AILER_RUDDER", 0)

    def released(flag):
        prefix = "override_joystick_" if flag in ("pitch", "roll", "heading") else "override_"
        return (f"sim/operation/override/{prefix}{flag}", 0) in peer.writes

    for flag in ("pitch", "roll", "heading", "wheel_steer"):
        eventually(lambda f=flag: released(f))
    # Centring the yoke/rudder is not a brake release: the toe-brake
    # override stays latched and the brake ratios are not zeroed.
    assert "override_toe_brakes" in source._controls._latched_overrides
    assert not released("toe_brakes")
    assert not any(path in ("sim/cockpit2/controls/left_brake_ratio",
                            "sim/cockpit2/controls/right_brake_ratio")
                   and value == 0.0 for path, value in peer.writes)
    # An explicit brake release still hands the pedals back and zeros them.
    assert source._controls.center_controls(release_brakes=True)
    eventually(lambda: released("toe_brakes"))
    assert "override_toe_brakes" not in source._controls._latched_overrides
    for path in ("sim/cockpit2/controls/left_brake_ratio",
                 "sim/cockpit2/controls/right_brake_ratio"):
        eventually(lambda p=path: (p, 0.0) in peer.writes)


def test_center_controls_centres_the_direct_rudder_before_release(xp):
    # The fixed-wing rudder writes the flight model's own heading channel
    # beside the stick; centring must zero it too, or the plugin's
    # per-frame reapplication holds the last pedal into the handback.
    peer, source = xp
    assert source._send(b"AXIS_RUDDER_SET", 8000)
    assert source._send(b"CENTER_AILER_RUDDER", 0)
    direct = "sim/flightmodel2/controls/heading_ratio"
    eventually(lambda: (direct, 0.0) in peer.writes)
    zeroed = peer.writes.index((direct, 0.0))
    release = ("sim/operation/override/override_joystick_heading", 0)
    eventually(lambda: release in peer.writes[zeroed:])


def test_director_center_controls_does_not_relatch_pitch_override(xp):
    """X-Plane's CENTER_AILER_RUDDER translation already centres and
    releases the joystick axes. A follow-up zero elevator write relatches
    the pitch override frozen at zero, exactly the handoff that left the
    live Baron without autopilot pitch authority."""
    peer, source = xp
    director = FlightDirector(source)
    assert director.elevator(.2, immediate=True)
    override = "sim/operation/override/override_joystick_pitch"
    eventually(lambda: (override, 1) in peer.writes)
    first_release = len(peer.writes)
    assert director.center_controls()
    eventually(lambda: (override, 0) in peer.writes)
    assert not any(path == override and value == 1
                   for path, value in peer.writes[first_release:])


def test_engine_levers_latch_and_release_their_overrides(xp):
    # Throttle and mixture own their use paths through X-Plane's
    # overrides, and the constant-speed prop lever latches
    # override_prop_pitch too: XP12.4.4's native path maps the lever
    # onto blade angle (full lever -> coarse stop, ~1200 rpm on the
    # live Baron), so the software governor owns POINT_pitch_deg_use.
    # override_prop_mode is never latched -- its latch freezes the
    # lever->governor pipeline outright.
    peer, source = xp
    for i in range(16):
        peer.values[f"sim/aircraft/prop/acf_prop_type[{i}]"] = 1.0
        source._values[f"prop_type{i}"] = 1.0
    override = "sim/operation/override/"
    assert source._send(b"THROTTLE_SET", 8192)
    assert source.set_variable("GENERAL ENG MIXTURE LEVER POSITION:1", 90)
    assert source.set_variable("GENERAL ENG PROPELLER LEVER POSITION:1", 90)
    assert source._send(b"FLAPS_SET", 8192)
    assert source._send(b"SPOILERS_SET", 8192)
    assert source.set_variable("RECIP ENG COWL FLAP POSITION:1", 50)
    latched = ("override_throttles", "override_mixture",
               "override_prop_pitch")
    assert not any(path == override + "override_prop_mode" and value == 1
                   for path, value in peer.writes)
    invented = ("override_flap_handle", "override_speedbrakes",
                "override_cowl_flaps")
    eventually(lambda: all((override + flag, 1) in peer.writes
                           for flag in latched))
    # X-Plane 12.4.5 registers no override datarefs for the flap, spoiler
    # or cowl-flap handles; writing them is discarded by the sim.
    assert not any(path == override + flag for path, _ in peer.writes
                   for flag in invented)
    # A centred stick does not hand the quadrant back: a stop or a
    # hold is still the FO's flight, and releasing the levers there is
    # how the parked aeroplane's throttle ended up on the pilot's idle
    # hardware between taxi probes.
    assert source._send(b"CENTER_AILER_RUDDER", 0)
    assert not any((override + flag, 0) in peer.writes for flag in latched)
    # Handing the airplane back releases the levers like the axes --
    # a latched quadrant is as dead as a latched stick.
    assert source._send(b"RELEASE_OVERRIDES", 0)
    eventually(lambda: all((override + flag, 0) in peer.writes
                           for flag in latched))


def test_lever_writes_reach_the_engines_use_path(xp):
    # The parked-Baron failure: with a lever override latched X-Plane's
    # engine reads the family's *_use dataref, not the lever the
    # cockpit draws. Every lever write lands on both.
    peer, source = xp
    # The Baron's governor range, the scale a prop lever is mapped
    # through: forward is fine pitch, the minimum.
    for i in range(16):
        peer.values[f"sim/aircraft/prop/acf_prop_type[{i}]"] = 1.0
        peer.values[f"sim/aircraft/prop/acf_min_pitch[{i}]"] = 8.0
        peer.values[f"sim/aircraft/prop/acf_max_pitch[{i}]"] = 45.0
    peer.values["sim/aircraft/controls/acf_RSC_mingov_prp"] = 100.0
    peer.values["sim/aircraft/controls/acf_RSC_redline_prp"] = 260.0
    eventually(lambda: source._values.get("acf_max_pitch1") == 45.0
               and source._values.get("prop_type1") == 1.0
               and source._values.get("acf_rsc_redline") == 260.0)
    assert source.set_variable("GENERAL ENG THROTTLE LEVER POSITION:1", 75)
    assert source.set_variable("GENERAL ENG THROTTLE LEVER POSITION:2", 75)
    assert source.set_variable("GENERAL ENG MIXTURE LEVER POSITION:1", 90)
    assert source.set_variable("GENERAL ENG PROPELLER LEVER POSITION:1", 100)
    eng = "sim/flightmodel/engine/"

    def wrote(path, expected):
        return any(p == path and v == pytest.approx(expected)
                   for p, v in peer.writes)

    act = "sim/cockpit2/engine/actuators/"
    eventually(lambda: wrote(eng + "ENGN_thro_use[0]", .75)
               and wrote(eng + "ENGN_thro_use[1]", .75)
               and wrote(eng + "ENGN_mixt[0]", .9)
               # A constant-speed prop lever commands alpha mode and the
               # governing-speed channel, and the software governor owns
               # blade pitch under override_prop_pitch.
               and wrote(act + "prop_mode[0]", 1)
               and wrote(act + "prop_rotation_speed_rad_sec[0]", 260.0))
    # The levers still move -- the cockpit's handle and the engine's
    # ear are written together.
    act = "sim/cockpit2/engine/actuators/"
    assert wrote(act + "throttle_ratio[0]", .75)
    assert wrote(act + "mixture_ratio[0]", .9)
    assert wrote(act + "prop_ratio[0]", 1.0)
    # The event forms and the collective reach the same use paths:
    # THROTTLE_SET fans out to every engine, and collective up is more
    # blade, the RPM lever's other direction.
    assert source._send(b"THROTTLE_SET", 8192)
    # The software governor's latch is already down from the lever write.
    assert any(path == "sim/operation/override/override_prop_pitch" and value == 1
               for path, value in peer.writes)
    assert source._send(b"AXIS_COLLECTIVE_SET", 8192)
    eventually(lambda: wrote(eng + "ENGN_thro_use[7]", 8192 / 16383)
               and wrote(eng + "POINT_pitch_deg_use[0]",
                         8 + (8192 + 16383.0) / 32766.0 * 37))
    # Governor range absent: the fallback is the usual 8..45 degrees.
    for i in range(16):
        peer.missing.add(f"sim/aircraft/prop/acf_min_pitch[{i}]")
        peer.missing.add(f"sim/aircraft/prop/acf_max_pitch[{i}]")
        source._values.pop(f"acf_min_pitch{i}", None)
        source._values.pop(f"acf_max_pitch{i}", None)
    # Half lever is the midpoint of the constant-speed governing range,
    # again without a blade-pitch override write.
    assert source.set_variable("GENERAL ENG PROPELLER LEVER POSITION:1", 50)
    eventually(lambda: wrote(act + "prop_rotation_speed_rad_sec[0]", 180.0))


def test_the_condition_lever_rides_the_mixture_channel(xp):
    # X-Plane has no condition-lever dataref: on its turboprops the
    # model wires that lever to the mixture channel, so the SimConnect
    # detents go out through the mixture write -- override flag, use
    # path and all.
    peer, source = xp
    act = "sim/cockpit2/engine/actuators/"
    eng = "sim/flightmodel/engine/"

    def wrote(path, expected):
        return any(p == path and v == pytest.approx(expected)
                   for p, v in peer.writes)

    # High idle, engine one: the detent's top stop is the full lever.
    assert source.set_variable("TURB ENG CONDITION LEVER POSITION:1", 2)
    eventually(lambda: wrote(act + "mixture_ratio[0]", 1.0)
               and wrote(eng + "ENGN_mixt[0]", 1.0))
    # Low idle, engine two: half a lever. A stop off the scale is refused.
    assert source.set_variable(
        "TURB ENG CONDITION LEVER POSITION:2", 1, unit="Enum")
    eventually(lambda: wrote(act + "mixture_ratio[1]", .5))
    assert not source.set_variable(
        "TURB ENG CONDITION LEVER POSITION:1", 3)


def test_constant_speed_prop_lever_uses_native_governor_inputs(xp):
    # XP12.4.4's native path maps the lever straight onto blade angle --
    # a full lever parked the live Baron's blades at the coarse stop and
    # lugged the engine at ~1200 rpm -- so the blue lever runs a
    # software governor: it latches override_prop_pitch and servos
    # POINT_pitch_deg_use on the measured prop rpm, alongside the
    # mode/requested-speed cockpit writes.
    peer, source = xp
    for i in range(16):
        peer.values[f"sim/aircraft/prop/acf_prop_type[{i}]"] = 1.0
    peer.values["sim/aircraft/controls/acf_RSC_mingov_prp"] = 100.0
    peer.values["sim/aircraft/controls/acf_RSC_redline_prp"] = 260.0
    eventually(lambda: source._values.get("prop_type0") == 1.0
               and source._values.get("acf_rsc_redline") == 260.0)
    act = "sim/cockpit2/engine/actuators/"
    eng = "sim/flightmodel/engine/"

    assert source.set_variable(
        "GENERAL ENG PROPELLER LEVER POSITION:1", 100)

    def wrote(path, expected):
        return any(p == path and v == pytest.approx(expected)
                   for p, v in peer.writes)

    eventually(lambda: wrote(act + "prop_mode[0]", 1)
               and wrote(act + "prop_rotation_speed_rad_sec[0]", 260.0)
               and wrote(act + "prop_ratio[0]", 1.0)
               and ("sim/operation/override/override_prop_pitch", 1)
               in peer.writes
               # A stopped prop: the servo flattens the command to the
               # fine stop and holds it there.
               and wrote(eng + "POINT_pitch_deg_use[0]", 8.0))

    # Lever to zero feathers the prop and hands pitch back: the latch
    # comes up so the sim's own feather/idle logic owns the blades.
    assert source.set_variable(
        "GENERAL ENG PROPELLER LEVER POSITION:1", 0)
    eventually(lambda: wrote(act + "prop_mode[0]", 0)
               and wrote(act + "prop_rotation_speed_rad_sec[0]", 0.0)
               and ("sim/operation/override/override_prop_pitch", 0)
               in peer.writes)


def test_steering_scales_by_nosewheel_authority(xp):
    peer, source = xp
    peer.values["sim/aircraft/gear/acf_nw_steerdeg1"] = 40.0
    eventually(lambda: source._values.get("steer_deg") == 40.0)
    assert source._send(b"STEERING_SET", 16383)
    eventually(lambda: any(p.endswith("tire_steer_command_deg[0]")
                           and v == pytest.approx(40.0) for p, v in peer.writes))
    assert ("sim/operation/override/override_wheel_steer", 1) in peer.writes
    assert not source._send(b"STEERING_SET", -16384 - 1)


def test_toe_brakes_and_pushback_and_reverser(xp):
    peer, source = xp
    assert source._send(b"AXIS_LEFT_BRAKE_SET", 16383)
    assert source._send(b"AXIS_RIGHT_BRAKE_SET", -16383)
    assert source._send(b"BRAKES", 0)
    assert source._send(b"THROTTLE_REVERSE_THRUST_TOGGLE", 0)
    assert source._send(b"TOGGLE_PUSHBACK", 0)
    assert source._send(b"PUSHBACK_STOP", 0)
    assert source._send(b"CABIN_SEATBELTS_ALERT_SWITCH_TOGGLE", 0)
    eventually(lambda: "sim/engines/thrust_reverse_toggle" in peer.commands
               and "sim/ground_ops/pushback_straight" in peer.commands
               and "sim/ground_ops/pushback_stop" in peer.commands
               and "sim/systems/seatbelt_sign_toggle" in peer.commands)
    writes = dict()
    for path, value in peer.writes:
        writes[path] = value
    assert writes["sim/cockpit2/controls/left_brake_ratio"] == pytest.approx(1.0)
    assert writes["sim/cockpit2/controls/right_brake_ratio"] == pytest.approx(1.0)
    assert writes["sim/operation/override/override_toe_brakes"] == 1


def test_starters_and_bank_mode_and_rotor_channels(xp):
    peer, source = xp
    assert source._send(b"STARTER_SET", 1)
    assert source._send(b"STARTER2_SET", 1)
    assert source._send(b"STARTER_SET", 0)
    assert source._send(b"AP_MAX_BANK_ANGLE_SET", 20)
    assert source._send(b"AXIS_COLLECTIVE_SET", 16384)
    assert source._send(b"AXIS_HELICOPTER_THROTTLE_SET", 0)
    assert source._send(b"HELICOPTER_THROTTLE_SET", 8192)
    assert source._send(b"HELICOPTER_THROTTLE_FULL", 0)
    assert source._send(b"ROTOR_GOV_SWITCH_SET", 1)
    assert source._send(b"ROTOR_BRAKE_ON", 0)
    eventually(lambda: "sim/engines/engage_starters" in peer.commands
               and "sim/starters/engage_starter_2" in peer.commands
               and any(path == "sim/cockpit2/switches/rotor_brake"
                       for path, _ in peer.writes))
    act = "sim/cockpit2/engine/actuators/"
    assert (act + "ignition_key[1]", 4) in peer.writes
    assert (act + "ignition_key[7]", 4) in peer.writes
    writes = dict()
    for path, value in peer.writes:
        writes[path] = value
    assert writes[act + "ignition_key[0]"] == 3
    assert writes[act + "ignition_key[1]"] == 3
    assert writes["sim/cockpit2/autopilot/bank_angle_mode"] == 4  # 20 deg step
    assert writes[act + "prop_ratio_all"] == pytest.approx(1.0)
    assert writes[act + "throttle_ratio_all"] == pytest.approx(1.0)
    assert writes[act + "governor_on[0]"] == 1
    assert writes["sim/cockpit2/switches/rotor_brake"] == 1
    # There are no engage_starter_N_begin/_end commands in Commands.txt;
    # the plain numbered command plus the held ignition key is the crank.
    assert not any(command.endswith(("_begin", "_end"))
                   for command in peer.commands)


def test_fuel_selector_off_uses_the_registered_none_command(xp):
    peer, source = xp
    left = "sim/cockpit2/fuel/fuel_tank_selector_left"
    server_value = peer.values
    server_value[left] = 1
    eventually(lambda: source._values.get("control:fuel_selector_left") == 1)
    assert source.set_variable("FUEL TANK SELECTOR:1", 0)
    eventually(lambda: "sim/fuel/fuel_selector_none" in peer.commands)
    assert "sim/fuel/fuel_selector_off" not in peer.commands


def test_twin_all_fuel_selector_means_each_side_on_its_own_tank(xp):
    """Independent left/right selector systems have no ALL detent; asking
    both engines to feed from ALL must not crossfeed both from the left."""
    peer, source = xp
    source._values["engine_count"] = 2
    peer.commands.clear()

    assert source.set_variable("FUEL TANK SELECTOR:1", 1)
    assert source.set_variable("FUEL TANK SELECTOR:2", 1)

    eventually(lambda: "sim/fuel/left_fuel_selector_lft" in peer.commands
               and "sim/fuel/right_fuel_selector_rgt" in peer.commands)
    assert "sim/fuel/left_fuel_selector_all" not in peer.commands
    assert "sim/fuel/right_fuel_selector_all" not in peer.commands
    assert "sim/fuel/right_fuel_selector_lft" not in peer.commands


def test_engine_and_ice_variables(xp):
    peer, source = xp
    for i in range(16):
        peer.values[f"sim/aircraft/prop/acf_prop_type[{i}]"] = 1.0
        source._values[f"prop_type{i}"] = 1.0
    assert source.set_variable("GENERAL ENG MIXTURE LEVER POSITION:1", 90)
    assert source.set_variable("GENERAL ENG PROPELLER LEVER POSITION:2", 80)
    assert source.set_variable("RECIP ENG COWL FLAP POSITION:1", 50)
    assert source.set_variable("GENERAL ENG ANTI ICE POSITION:1", 1.0)
    assert source.set_variable("PROP DEICE SWITCH:1", 1.0)
    assert source.set_variable("STRUCTURAL DEICE SWITCH", 1.0)
    assert source.set_variable("WINDSHIELD DEICE SWITCH:1", 1.0)
    assert source.set_variable("TRANSPONDER STATE:1", 4.0)
    eventually(lambda: any(
        path == "sim/cockpit2/radios/actuators/transponder_mode"
        for path, _ in peer.writes))
    writes = dict()
    for path, value in peer.writes:
        writes[path] = value
    act = "sim/cockpit2/engine/actuators/"
    ice = "sim/cockpit2/ice/"
    assert writes[act + "mixture_ratio[0]"] == pytest.approx(0.9)
    assert writes[act + "prop_ratio[1]"] == pytest.approx(0.8)
    assert writes[act + "cowl_flap_ratio[0]"] == pytest.approx(0.5)
    assert writes["sim/flightmodel/engine/ENGN_cowl[0]"] == pytest.approx(0.5)
    assert writes[act + "carb_heat_ratio[0]"] == pytest.approx(1.0)
    assert writes[ice + "ice_inlet_heat_on_per_engine[0]"] == 1
    assert writes[ice + "cowling_thermal_anti_ice_per_engine[0]"] == 1
    assert writes[ice + "ice_prop_heat_on_per_engine[0]"] == 1
    assert writes[ice + "ice_prop_heat_on"] == 1
    assert writes[ice + "ice_surface_boot_on"] == 1
    assert writes[ice + "ice_surface_tks_on"] == 1
    assert writes[ice + "ice_window_heat_on"] == 1
    assert writes["sim/cockpit2/radios/actuators/transponder_mode"] == 3


def test_airborne_fo_tick_runs_phase_logic_with_axes(xp):
    pytest.importorskip("scipy")
    from meridianatc.atc.autonomous import (
        AutonomousFlight,
        AutonomousPhase,
        AutonomousState,
    )

    peer, source = xp
    aircraft = AircraftState(source="xplane", connected=True, on_ground=False)
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState(phase=AutonomousPhase.CRUISE)
    fo.get_state = lambda: aircraft
    fo._enabled = True
    fo._is_helicopter = False
    fo._heli = None
    fo.ACTION_INTERVAL = 1
    fo.sim, fo._ap_mode = source, "managed"
    fo._dir = FlightDirector(source)
    for name in ("_manage_comms", "_drive_checklist", "_monitor_weather", "_monitor_emergency",
                 "_execute_phase", "_handoff", "_emit"):
        setattr(fo, name, Mock())
    fo.tick()
    fo._execute_phase.assert_called_once()
    assert fo.enabled


def test_close_hands_the_stick_back_before_the_socket_goes():
    peer = FakeXPlane()
    peer.values[READS["control:autothrottle"]] = -1
    source = XPlaneSource(port=peer.port, discovery_s=0, timeout_s=.2)
    try:
        assert source.connect()
        eventually(lambda: all(key in source._values for key in READS))
        assert source._send(b"ELEVATOR_SET", 4000)
        eventually(lambda: (
            "sim/operation/override/override_joystick_pitch", 1)
            in peer.writes)
        source.close()
        # Released on the way out: a latched override is a dead stick in
        # the pilot's hands for the rest of the X-Plane session.
        eventually(lambda: peer.writes[-1:] and (
            "sim/operation/override/override_joystick_pitch", 0)
            in peer.writes)
    finally:
        source.close()
        peer.close()


def test_helicopter_collective_uses_the_native_all_engines_handle(xp):
    """LOWS live/S76: writing only prop_ratio[0] moved indications without
    engaging X-Plane's native collective path; prop_ratio_all is the
    documented helicopter collective input and lets the model do tail mixing."""
    peer, source = xp
    source._values["prop_type0"] = 3
    source._values["prop_type1"] = 5
    peer.writes.clear()
    assert source._send(b"AXIS_COLLECTIVE_SET", 16384)
    act = "sim/cockpit2/engine/actuators/"
    eventually(lambda: any(path == act + "prop_ratio_all"
                           for path, _ in peer.writes))
    writes = dict(peer.writes)
    # Native helicopter collective is the all-engines prop handle, per
    # X-Plane's own dataref documentation. It is not a direct tail-rotor
    # blade-angle write: the model applies its collective/tail mixing.
    assert writes[act + "prop_ratio_all"] == pytest.approx(1.0)
    assert act + "prop_ratio[0]" not in writes
    assert act + "prop_ratio[1]" not in writes
    # A helicopter collective is the native input handle. Overriding prop
    # pitch bypasses both X-Plane's rotor governor and the model's
    # collective-to-tail-rotor mixing.
    # Releasing a stale override is required before the native handle can
    # work; the invariant is that the override is never latched back on.
    assert writes.get("sim/operation/override/override_prop_pitch", 0.0) == 0.0
    assert not any(path.startswith("sim/flightmodel/engine/POINT_pitch_deg_use")
                   for path in writes)


def test_helicopter_throttle_is_the_native_condition_lever(xp):
    """The live S76 held Nr through a collective ramp only when the lever
    fed X-Plane's own rotor governor; override/ENGN_thro_use bypasses it."""
    peer, source = xp
    peer.writes.clear()
    assert source._send(b"HELICOPTER_THROTTLE_SET", 8192)
    act = "sim/cockpit2/engine/actuators/"
    eventually(lambda: any(path == act + "throttle_ratio_all"
                           for path, _ in peer.writes))
    writes = dict(peer.writes)
    assert writes[act + "throttle_ratio_all"] == pytest.approx(8192 / 16383.0)
    # A stale fixed-wing throttle override must be released before the
    # native governor can own the condition lever; it is never relatched.
    assert writes.get("sim/operation/override/override_throttles", 0.0) == 0.0
    assert not any(path.startswith("sim/flightmodel/engine/ENGN_thro_use")
                   for path in writes)


def test_turb_eng_ignition_switch_drives_igniter_and_command(xp):
    """XP12 turboprops such as the King Air C90B do not auto-engage igniters
    with the starter; TURB ENG IGNITION SWITCH must drive ignition_on,
    igniter_on, and the continuous-ignition command (engines 1-8)."""
    peer, source = xp
    act = "sim/cockpit2/engine/actuators/"

    peer.writes.clear()
    peer.commands.clear()
    assert source.set_variable("TURB ENG IGNITION SWITCH:1", 1.0)
    eventually(lambda: (
        (act + "ignition_on[0]", 1) in peer.writes
        and (act + "igniter_on[0]", 1) in peer.writes
        and "sim/igniters/igniter_contin_on_1" in peer.commands
    ))

    peer.writes.clear()
    peer.commands.clear()
    assert source.set_variable("TURB ENG IGNITION SWITCH:2", 0.0)
    eventually(lambda: (
        (act + "ignition_on[1]", 0) in peer.writes
        and (act + "igniter_on[1]", 0) in peer.writes
        and "sim/igniters/igniter_contin_off_2" in peer.commands
    ))

    # Engines 9-16 have no contin-ignition command; datarefs still go out.
    peer.writes.clear()
    peer.commands.clear()
    assert source.set_variable("TURB ENG IGNITION SWITCH:9", 1.0)
    eventually(lambda: (
        (act + "ignition_on[8]", 1) in peer.writes
        and (act + "igniter_on[8]", 1) in peer.writes
    ))
    assert not peer.commands

    # Invalid engine indices or out-of-range values are rejected cleanly.
    before = (len(peer.writes), len(peer.commands))
    assert not source.set_variable("TURB ENG IGNITION SWITCH:0", 1.0)
    assert not source.set_variable("TURB ENG IGNITION SWITCH:17", 1.0)
    assert not source.set_variable("TURB ENG IGNITION SWITCH:1", -1.0)
    assert not source.set_variable("TURB ENG IGNITION SWITCH:1", 3.0)
    assert (len(peer.writes), len(peer.commands)) == before


def test_robinson_cyclic_friction_writes_its_custom_dataref(xp):
    peer, source = xp
    assert source.set_variable("ROTOR CYCLIC FRICTION RATIO", 0.01)
    eventually(lambda: any(path == "laminar/r22/cyclic_friction_ratio" and value == pytest.approx(0.01)
                       for path, value in peer.writes))
