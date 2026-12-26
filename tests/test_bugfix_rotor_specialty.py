"""Regression tests for confirmed rotorcraft, powered-lift, and specialty bugs."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import autonomous_heli as mod
from meridianatc.atc.autonomous import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous.powered_lift import PoweredLiftFlight
from meridianatc.atc.autonomous.specialty import (
    AirshipFlight,
    GliderFlight,
    GyroplaneFlight,
)
from meridianatc.sim.adapters.rotorcraft import (
    collective_signed_value,
    collective_unipolar_value,
)
from meridianatc.sim.state import AircraftState


class _Session:
    ifr = False
    cleared_takeoff = True
    cleared_landing = True
    assigned_heading = 90.0
    assigned_altitude_ft = None
    assigned_speed_kt = None
    destination = None
    current_station = None
    pending = None
    phase = SimpleNamespace(value="preflight")

    def __init__(self, type_code: str = "R22", title: str = "Robinson R22"):
        self.aircraft = SimpleNamespace(type_code=type_code, title=title)


def _make_heli(monkeypatch, *, type_code="R22", title="Robinson R22", sim=None,
               stage="hover"):
    clock = [1000.0]
    monkeypatch.setattr(mod.time, "monotonic", lambda: clock[0])
    sent: list[tuple[bytes, int]] = []
    owner = SimpleNamespace(
        config=SimpleNamespace(
            immersion=SimpleNamespace(autonomous_pid=False)),
        session=_Session(type_code=type_code, title=title),
        sim=sim,
        get_state=lambda: AircraftState(connected=True),
        crew=Mock(),
        on_event=Mock(),
        state=AutonomousState(),
        _chained=False,
        _send_event=lambda name, value: sent.append((name, value)) or True,
        _emit=Mock(),
        _engines_out=lambda state: (
            (0, 1) if state.engines_running else (1, 1)),
        _use_pids=False,
        _envelope_protection=True,
        _declare_emergency=Mock(),
        _set_error=Mock(),
        _transition=lambda p: setattr(owner.state, "phase", p),
    )
    heli = mod.RotorcraftFlight(owner)
    heli._checklist = lambda *a, **k: None
    heli.state = mod.HeliState(
        stage=stage,
        stage_entered_at=clock[0],
        cruise_alt_ft=1500.0,
        pattern_alt_ft=mod.PATTERN_AGL_FT,
    )
    heli._profile = mod.heli_profile_for(type_code)
    return heli, owner, clock, sent


class _FakeXPlane:
    def __init__(self, values=None, default=0.0):
        self.connected = True
        self._values = {} if values is None else dict(values)
        self._default = default
        self._dref = Mock(return_value=True)
        self.release_overrides = Mock(return_value=True)
        self._controls = SimpleNamespace(enable_xplane_artstab=Mock())

    def value(self, key):
        return self._values.get(key, self._default)


def test_artstab_waits_for_received_dref_skips_native_and_restores(monkeypatch):
    monkeypatch.setattr(mod, "XPlaneSource", _FakeXPlane)

    # Unreceived dataref on XPlaneSource returns default 0.0: must not write or latch.
    sim = _FakeXPlane(values={}, default=0.0)
    heli, owner, _clock, _sent = _make_heli(monkeypatch, sim=sim)
    heli._configure_xplane_artstab("R22")
    sim._dref.assert_not_called()
    assert not getattr(heli, "_artstab_done", False)

    # Once received with bare zero gains, snapshot originals and write Meridian gains.
    sim._values.update({
        "acf_ASr_lo_rate": 0.0,
        "acf_AShiV": 1.0,
        "art_stab_on": 0.0,
    })
    heli._configure_xplane_artstab("R22")
    assert heli._artstab_done is True
    assert heli._artstab_active is True
    sim._dref.assert_any_call("sim/aircraft/artstability/acf_ASr_lo_rate", 1.2)
    assert ("sim/aircraft/artstability/acf_AShiV", 1.0) in heli._artstab_saved
    assert ("sim/cockpit/switches/art_stab_on", 0.0) in heli._artstab_saved

    # Handoff restores the snapshotted values and clears the saved list.
    sim._dref.reset_mock()
    heli.handoff()
    sim._dref.assert_any_call("sim/aircraft/artstability/acf_ASr_lo_rate", 0.0)
    sim._dref.assert_any_call("sim/aircraft/artstability/acf_AShiV", 1.0)
    sim._dref.assert_any_call("sim/cockpit/switches/art_stab_on", 0.0)
    assert heli._artstab_saved == []

    # Native AFCS gains are left untouched.
    native_sim = _FakeXPlane(values={"acf_ASr_lo_rate": 0.45})
    native_heli, _o, _c, _s = _make_heli(
        monkeypatch, type_code="S76", title="Sikorsky S-76C", sim=native_sim)
    native_heli._configure_xplane_artstab("S76")
    native_sim._dref.assert_not_called()
    assert native_heli._artstab_done is True
    assert native_heli._artstab_active is True
    assert native_heli._artstab_saved == []

    # Stub returning None (without _values dict) must not write or latch.
    none_sim = SimpleNamespace(
        connected=True, value=lambda _k: None, _dref=Mock(return_value=True))
    none_heli, _o2, _c2, _s2 = _make_heli(monkeypatch, sim=none_sim)
    none_heli._configure_xplane_artstab("R22")
    none_sim._dref.assert_not_called()
    assert not getattr(none_heli, "_artstab_done", False)

    # Disconnected sim or sim lacking _dref restores safely without raising.
    bare_heli, bare_owner, _c3, _s3 = _make_heli(
        monkeypatch, sim=SimpleNamespace(connected=False))
    bare_heli._artstab_saved = [("sim/aircraft/artstability/acf_ASr_lo_rate", 0.0)]
    bare_heli._artstab_identity = ("", "R22", "Robinson R22")
    bare_heli.handoff()
    bare_owner.sim = SimpleNamespace(connected=True)
    bare_heli.handoff()


def test_artstab_identity_change_does_not_overwrite_new_aircraft(monkeypatch):
    monkeypatch.setattr(mod, "XPlaneSource", _FakeXPlane)
    sim = _FakeXPlane(values={"acf_ASr_lo_rate": 0.0})
    heli, owner, _clock, _sent = _make_heli(
        monkeypatch, type_code="R22", title="Robinson R22", sim=sim)
    heli._configure_xplane_artstab("R22")
    assert heli._artstab_saved
    heli._live_sig = (
        "Robinson R22", "R22", id(None),
        bool(heli._adaptive_live()), bool(heli._use_pids))

    # Switch to S76 with native AFCS gains: R22 snapshot must be dropped, not written.
    sim._dref.reset_mock()
    sim._values["acf_ASr_lo_rate"] = 0.5
    owner.session.aircraft = SimpleNamespace(
        type_code="S76", title="Sikorsky S-76C")
    s76_state = AircraftState(
        connected=True, type_code="S76", title="Sikorsky S-76C")
    heli._sync_live_adaptation(s76_state)
    sim._dref.assert_not_called()
    assert heli._artstab_saved == []


def test_engine_lost_twin_unknown_slot_and_autorotate_unknown_combustion(monkeypatch):
    heli, owner, clock, _sent = _make_heli(
        monkeypatch, type_code="S76", title="Sikorsky S-76C", stage="cruise")
    owner._engines_out = lambda s: (1, 1)
    twin_unknown = AircraftState(
        connected=True,
        on_ground=False,
        engine_count=2,
        engines_running=None,
        eng2_combustion=None,
        altitude_agl_ft=500.0,
        indicated_airspeed_kt=70.0,
    )
    assert heli._engine_lost(twin_unknown) is False
    clock[0] += 3.0
    assert heli._engine_lost(twin_unknown) is False

    # Both engines confirmed out triggers debounced engine loss.
    twin_unknown.eng2_combustion = False
    owner._engines_out = lambda s: (2, 2)
    assert heli._engine_lost(twin_unknown) is False
    clock[0] += 2.5
    assert heli._engine_lost(twin_unknown) is True

    # Unknown combustion in autorotation must not cut throttle to 0.
    throttle_calls = []
    heli._throttle = throttle_calls.append
    unknown_state = AircraftState(
        connected=True,
        on_ground=False,
        engine_count=2,
        engines_running=None,
        eng2_combustion=None,
        altitude_agl_ft=500.0,
        indicated_airspeed_kt=65.0,
    )
    heli._autorotate(unknown_state)
    assert 0 not in throttle_calls

    # Confirmed all-out combustion cuts throttle to 0.
    out_state = AircraftState(
        connected=True,
        on_ground=False,
        engine_count=2,
        engines_running=False,
        eng2_combustion=False,
        altitude_agl_ft=500.0,
        indicated_airspeed_kt=65.0,
    )
    heli._autorotate(out_state)
    assert 0 in throttle_calls


def test_heli_finish_calls_handoff_and_releases_overrides(monkeypatch):
    sim = SimpleNamespace(connected=True, release_overrides=Mock(return_value=True))
    heli, owner, _clock, _sent = _make_heli(
        monkeypatch, sim=sim, stage="done")
    owner.state.phase = AutonomousPhase.SHUTDOWN
    heli._finish()
    sim.release_overrides.assert_called_once()
    assert owner.state.phase == AutonomousPhase.COMPLETE
    # Repeated call does not release again.
    heli._finish()
    sim.release_overrides.assert_called_once()


def test_hold_hover_allows_heavy_twin_liftoff_collective(monkeypatch):
    heli, _owner, clock, _sent = _make_heli(
        monkeypatch, type_code="S76", title="Sikorsky S-76C", stage="hover")
    assert heli._profile.hover_coll_pct == 65.0
    heli.state.coll_trim = 65.0
    heli._weightless_since = clock[0] - 1.0
    heli._lift_coll = 63.0
    heli._lift_coll_at = clock[0] - 0.5
    state = AircraftState(
        connected=True,
        on_ground=False,
        altitude_agl_ft=2.0,
        radio_altitude_ft=2.0,
        collective_position=63.0,
        rotor_rpm_pct=100.0,
        vertical_speed_fpm=0.0,
        pitch_deg=0.0,
        bank_deg=0.0,
    )
    heli._hold_hover(state)
    assert heli._liftoff_coll == pytest.approx(65.0)
    assert heli.state.coll_trim == pytest.approx(65.0)
    assert heli._collective_last_pct > 63.0

    # Fallback when collective_position is unavailable also preserves > 55%.
    heli2, _o2, clock2, _s2 = _make_heli(
        monkeypatch, type_code="H47", title="CH-47 Chinook", stage="hover")
    heli2.state.coll_trim = 65.0
    heli2._weightless_since = clock2[0] - 1.0
    unpub_state = AircraftState(
        connected=True,
        on_ground=False,
        altitude_agl_ft=2.0,
        radio_altitude_ft=2.0,
        rotor_rpm_pct=100.0,
        unavailable=("collective_position",),
    )
    heli2._hold_hover(unpub_state)
    assert heli2._liftoff_coll == pytest.approx(65.0)


def test_fast_loop_no_double_damping_and_positive_cyclic_max(monkeypatch):
    sim = SimpleNamespace(
        connected=True,
        _values={
            "pitch_deg": 0.0,
            "bank_deg": 0.0,
            "pitch_rate_degs": 10.0,
            "roll_rate_degs": 10.0,
            "yaw_rate_degs": 20.0,
            "vertical_speed_fpm": 0.0,
        },
    )
    heli, owner, clock, sent = _make_heli(
        monkeypatch, type_code="R22", sim=sim, stage="cruise")
    heli._ensure_fast_loop = lambda: None
    heli._att_at = clock[0] - 0.2
    heli._pitch_last = -2.0   # +10 deg/s pitch rate
    heli._bank_last = -2.0    # +10 deg/s roll rate
    state = AircraftState(
        connected=True,
        on_ground=False,
        altitude_ft=1500.0,
        altitude_agl_ft=1500.0,
        indicated_airspeed_kt=70.0,
        heading_true=90.0,
        track_true=90.0,
        pitch_deg=0.0,
        bank_deg=0.0,
        yaw_rate_degs=20.0,
    )
    heli._fly(state, alt_target=1500.0, ias_target=80.0, vs_target=0.0, throttle=10000)
    # _fast_trim_long / _fast_bias_lat carry undamped base while debug keeps damped output.
    assert heli._fast_trim_long - heli._axis_long_dbg == pytest.approx(450.0, abs=1.0)
    assert heli._fast_bias_lat - heli._axis_lat_dbg == pytest.approx(350.0, abs=1.0)

    # Precision yaw base omits rate damping when fast loop owns it.
    heli.state.stage = "hover"
    heli._deck_hdg = 90.0
    heli._yaw_trim_err = 0.0
    heli._air_yaw_hdg = 86.0
    heli._air_yaw_at = clock[0] - 0.2
    hover_state = AircraftState(
        connected=True,
        on_ground=False,
        altitude_agl_ft=10.0,
        radio_altitude_ft=10.0,
        indicated_airspeed_kt=0.0,
        heading_true=90.0,
        track_true=90.0,
        yaw_rate_degs=20.0,
    )
    heli._fly(hover_state, agl_target=10.0, ias_target=0.0, vs_target=0.0, throttle=10000)
    assert heli._fast_pedal_base == pytest.approx(0.0)
    assert heli._axis_pedal_dbg < -1000

    # Positive long_axis in _fast_tick_locked reaches CYCLIC_MAX (6000), not capped at 4500.
    sent.clear()
    sim._values["pitch_rate_degs"] = 0.0
    heli._fast_active = True
    heli._fast_until = clock[0] + 1.0
    heli._fast_att_long = False
    heli._fast_att_lat = False
    heli._fast_pedal_live = False
    heli._fast_coll = 0.0
    heli._fast_protect_long = None
    heli._fast_trim_long = 5800.0
    heli._fast_tick_locked(heli._send_generation)
    assert (mod.CYCLIC_LONG_SET, 5800) in sent

    sent.clear()
    heli._fast_trim_long = 7500.0
    heli._fast_tick_locked(heli._send_generation)
    assert (mod.CYCLIC_LONG_SET, mod.CYCLIC_MAX) in sent


def test_sync_live_adaptation_and_deck_hold_flat_deactivate_fast_capture(monkeypatch):
    heli, owner, clock, _sent = _make_heli(
        monkeypatch, type_code="R22", title="Robinson R22", stage="hover")
    heli._fast_active = True
    heli._fast_until = clock[0] + 1.0
    heli._fast_att_long = True
    heli._fast_des_pitch = 10.0
    heli._deck_hold_flat(AircraftState(connected=True, on_ground=True))
    assert heli._fast_active is False
    assert heli._fast_until == 0.0
    assert heli._fast_att_long is False
    assert heli._fast_des_pitch == 0.0

    heli._fast_active = True
    heli._fast_until = clock[0] + 1.0
    heli._fast_att_lat = True
    heli._fast_des_bank = 8.0
    heli._live_sig = (
        "Robinson R22", "R22", id(None),
        bool(heli._adaptive_live()), bool(heli._use_pids))
    owner.session.aircraft = SimpleNamespace(
        type_code="S76", title="Sikorsky S-76C")
    heli._sync_live_adaptation(
        AircraftState(connected=True, type_code="S76", title="Sikorsky S-76C"))
    assert heli._fast_active is False
    assert heli._fast_until == 0.0
    assert heli._fast_att_lat is False
    assert heli._fast_des_bank == 0.0


def _make_pl_owner(state: AircraftState, icao: str = "V22", title: str = "Bell Boeing V-22 Osprey"):
    sim = SimpleNamespace(connected=True, release_overrides=Mock(return_value=True))
    director = Mock()
    director.sim = sim
    director.send = Mock(return_value=True)
    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code=icao, title=title),
        destination=SimpleNamespace(lat=44.5, lon=-73.1, elev_ft=330.0, ident="KBTV"),
        cruise_altitude_ft=4500.0,
        assigned_altitude_ft=None,
        assigned_heading=None,
        assigned_speed_kt=None,
        phase=SimpleNamespace(value="preflight"),
        ifr=False,
        cleared_takeoff=True,
        cleared_landing=True,
        current_station=None,
        pending=None,
    )
    owner = SimpleNamespace(
        config=SimpleNamespace(immersion=SimpleNamespace(autonomous_flight=True)),
        session=session,
        sim=sim,
        get_state=lambda: state,
        crew=SimpleNamespace(checklists=Mock(waiting=False, done=set())),
        director=director,
        on_event=Mock(),
        state=AutonomousState(),
        _chained=False,
        _checklist_active="",
        _checklist_active_since=0.0,
        _checklist_seen_running=False,
        _emit=Mock(),
        _transition=lambda p: setattr(owner.state, "phase", p),
        _magnetic=lambda h, s: h,
        _send_event=Mock(return_value=True),
        _set_error=Mock(),
    )
    return owner


def test_powered_lift_collective_encoding_gov_reset_and_done_handoff():
    msfs_state = AircraftState(
        connected=True,
        source="simconnect",
        type_code="V22",
        title="Bell Boeing V-22 Osprey",
        is_vtol=True,
        num_main_rotors=2,
        on_ground=False,
        altitude_ft=500.0,
        altitude_agl_ft=40.0,
        indicated_airspeed_kt=50.0,
        thrust_vector_ratio=1.0,
        engines_running=True,
    )
    owner = _make_pl_owner(msfs_state)
    pl = PoweredLiftFlight(owner)
    pl.begin(owner.session)

    # MSFS collective routes through send_collective unipolar encoding, never director.collective.
    pl._vertical_thrust(msfs_state, 0.5)
    owner.director.throttle.assert_called_with(1.0)
    owner.director.collective.assert_not_called()
    owner.director.send.assert_called_with(
        b"AXIS_COLLECTIVE_SET", collective_unipolar_value(50.0))
    assert pl._gov_throttle_set is True

    # Outbound/inbound transitions write throttle directly and must clear _gov_throttle_set.
    pl._transition_outbound(msfs_state)
    assert pl._gov_throttle_set is False
    pl._vertical_thrust(msfs_state, 0.6)
    assert pl._gov_throttle_set is True
    pl._transition_inbound(msfs_state)
    assert pl._gov_throttle_set is False

    # Landing re-commands full governor throttle before collective descent.
    owner.director.throttle.reset_mock()
    pl._landing(msfs_state)
    owner.director.throttle.assert_called_with(1.0)

    # X-Plane source routes through signed collective encoding.
    xp_state = AircraftState(
        connected=True,
        source="xplane",
        type_code="V22",
        title="Bell Boeing V-22 Osprey",
        is_vtol=True,
        num_main_rotors=2,
        on_ground=False,
        altitude_agl_ft=40.0,
    )
    owner.director.send.reset_mock()
    pl._vertical_thrust(xp_state, 0.5)
    owner.director.send.assert_called_with(
        b"AXIS_COLLECTIVE_SET", collective_signed_value(50.0))

    # Transitioning from done to COMPLETE calls handoff and releases overrides.
    pl.state.stage = "done"
    pl._last_tick = 0.0
    pl.tick(msfs_state)
    owner.sim.release_overrides.assert_called_once()
    assert owner.state.phase == AutonomousPhase.COMPLETE


def _make_specialty_owner(dest=None):
    sim = SimpleNamespace(connected=True, release_overrides=Mock(return_value=True))
    director = Mock()
    director.sim = sim
    owner = SimpleNamespace(
        config=SimpleNamespace(),
        session=SimpleNamespace(
            aircraft=SimpleNamespace(type_code="ASK21", title="ASK-21"),
            destination=dest,
            assigned_heading=None,
            cruise_altitude_ft=1500.0,
        ),
        sim=sim,
        get_state=lambda: AircraftState(connected=True),
        crew=Mock(),
        director=director,
        on_event=Mock(),
        state=AutonomousState(),
        _transition=lambda p: setattr(owner.state, "phase", p),
        _set_error=Mock(),
    )
    return owner


def test_specialty_guards_handoff_and_glider_throttle():
    # Pure unpowered glider never calls throttle(0.0).
    g_owner = _make_specialty_owner()
    glider = GliderFlight(g_owner)
    glider.stage = "airborne"
    pure = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=2000.0,
        indicated_airspeed_kt=55.0, engine_count=0, engines_running=None,
        throttle_pct=0.0)
    glider.tick(pure)
    g_owner.director.throttle.assert_not_called()

    # Self-launching motor glider on ground keeps throttle free.
    glider.stage = "ground"
    glider._last_tick = 0.0
    motor_ground = AircraftState(
        connected=True, on_ground=True, altitude_agl_ft=0.0,
        indicated_airspeed_kt=20.0, engine_count=1, engines_running=True,
        throttle_pct=100.0)
    glider.tick(motor_ground)
    g_owner.director.throttle.assert_not_called()

    # Airborne motor glider with engine running cuts throttle to 0.0.
    glider.stage = "airborne"
    glider._last_tick = 0.0
    motor_air = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=2000.0,
        indicated_airspeed_kt=55.0, engine_count=1, engines_running=True,
        throttle_pct=50.0)
    glider.tick(motor_air)
    g_owner.director.throttle.assert_called_with(0.0)

    # Airborne motor glider with engine off and throttle open still cuts to 0.0.
    g_owner.director.throttle.reset_mock()
    glider._last_tick = 0.0
    motor_open = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=2000.0,
        indicated_airspeed_kt=55.0, engine_count=1, engines_running=False,
        throttle_pct=40.0)
    glider.tick(motor_open)
    g_owner.director.throttle.assert_called_with(0.0)

    # Guards: stalled, ERROR phase, and relocated prevent _step writes.
    glider._step = Mock()
    glider._hdg_hold = 123.0
    glider._last_tick = 0.0
    glider.tick(AircraftState(connected=True, stalled=True))
    glider._step.assert_not_called()
    glider.tick(AircraftState(connected=True, relocated=True))
    glider._step.assert_not_called()
    assert glider._hdg_hold is None
    g_owner.state.phase = AutonomousPhase.ERROR
    glider.tick(AircraftState(connected=True))
    glider._step.assert_not_called()

    # Glider completion calls handoff and releases overrides.
    g_done_owner = _make_specialty_owner()
    g_done = GliderFlight(g_done_owner)
    g_done.stage = "rollout"
    g_done.tick(AircraftState(connected=True, on_ground=True, ground_speed_kt=0.0))
    g_done_owner.sim.release_overrides.assert_called_once()
    assert g_done_owner.state.phase == AutonomousPhase.COMPLETE

    # Airship completion calls handoff and releases overrides.
    a_owner = _make_specialty_owner(dest=SimpleNamespace(lat=44.5, lon=-73.1))
    airship = AirshipFlight(a_owner)
    airship.stage = "airborne"
    airship.tick(AircraftState(
        connected=True, latitude=44.5, longitude=-73.1,
        altitude_agl_ft=50.0, on_ground=False))
    a_owner.sim.release_overrides.assert_called_once()
    assert a_owner.state.phase == AutonomousPhase.COMPLETE

    # Gyroplane completion calls handoff and releases overrides.
    y_owner = _make_specialty_owner()
    gyro = GyroplaneFlight(y_owner)
    gyro.stage = "rollout"
    gyro.tick(AircraftState(connected=True, on_ground=True, ground_speed_kt=0.0))
    y_owner.sim.release_overrides.assert_called_once()
    assert y_owner.state.phase == AutonomousPhase.COMPLETE
