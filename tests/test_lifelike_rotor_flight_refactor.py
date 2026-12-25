"""Regression tests for the rotorcraft flight/envelope/powerplant refinements.

Covers single-owner cyclic/collective trims, live adaptation re-resolution,
envelope/torque/VRS/H-V/tail-rotor protections, takeoff rating clocks and
helicopter limits, tri-state shutdown/engine-out handling, approach/landing
handoff gates, and per-type wind limits.
"""
from __future__ import annotations

import math
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import adaptation
from meridianatc.atc import autonomous_heli as hm
from meridianatc.atc import powerplant
from meridianatc.atc.adaptation import Adaptation, AdaptivePid
from meridianatc.atc.aircraft_class import HELICOPTER
from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous.engines import EnginesMixin
from meridianatc.atc.autonomous.weather_ops import WeatherOpsMixin
from meridianatc.atc.autonomous_heli import (
    AXIS_MAX,
    COLLECTIVE_SET,
    CYCLIC_LONG_SET,
    CYCLIC_MAX,
    ENGINE_STOP,
    HELI_THROTTLE_SET,
    PEDAL_SET,
    THROTTLE_CRUISE,
    HeliState,
    RotorcraftFlight,
    heli_profile_for,
)
from meridianatc.atc.control import Pid
from meridianatc.atc.powerplant import limits_for


class _Owner:
    def __init__(self, session=None, sim=None, adapt=None, state=None,
                 *, adaptive=True, pids=False):
        self.config = SimpleNamespace(
            immersion=SimpleNamespace(
                autonomous_pid=pids,
                autonomous_adaptive=adaptive),
            flight=SimpleNamespace(aircraft_type=""))
        self.session = session or _session()
        self.sim = sim
        self._adapt = adapt
        self.get_state = lambda: state
        self.crew = SimpleNamespace(checklists=None)
        self.on_event = Mock()
        self.state = AutonomousState()
        self.sent = []
        self._send_event = self._send
        self._emit = Mock()
        self._use_pids = pids
        self._envelope_protection = True
        self._set_error = Mock()
        self._declare_emergency = Mock()
        self._transition = Mock()
        self._checklist_ready = lambda _name: True

    def _send(self, name, value=0):
        self.sent.append((name, value))
        return True

    @staticmethod
    def _engines_out(state):
        flags = hm.combustion(state)
        count = int(getattr(state, "engine_count", 0) or 0)
        if count > 0:
            flags = flags[:count]
        published = [flag for flag in flags if flag is not None]
        return sum(1 for flag in published if not flag), len(published)


def _session(type_code="B407", title="Bell 407"):
    return SimpleNamespace(
        aircraft=SimpleNamespace(type_code=type_code, title=title),
        destination=None, departure=None, phase=None, taxi_path=None,
        taxi_route=[], taxi_crossings=[], crossing_index=0,
        crossing_granted="", hold_short_of="", hold_position=False,
        cleared_takeoff=True, cleared_landing=True,
        assigned_altitude_ft=None, assigned_heading=None,
        assigned_speed_kt=None, current_station=None, pending=None,
        ifr=False, cruise_altitude_ft=3000.0)


def _state(**kw):
    base = SimpleNamespace(
        connected=True, on_ground=False, altitude_ft=1000.0,
        altitude_agl_ft=1000.0, vertical_speed_fpm=0.0,
        indicated_airspeed_kt=60.0, ground_speed_kt=60.0,
        heading_true=90.0, track_true=90.0, pitch_deg=0.0, bank_deg=0.0,
        pitch_rate_degs=0.0, roll_rate_degs=0.0, yaw_rate_degs=0.0,
        rotor_rpm_pct=102.0, engines_running=True, engine_count=1,
        engine_type=3, collective_position=50.0, eng_torque_pct=0.0,
        eng_itt_c=0.0, rotor_lateral_trim_pct=0.0,
        rotor_brake_available=False, rotor_brake_active=False,
        rotor_clutch_active=True, unavailable=(), has_position=False,
        ambient_wind_velocity=0.0, ambient_wind_direction=0.0,
        ambient_temperature_c=15.0, pressure_altitude_ft=0.0,
        latitude=45.0, longitude=5.0)
    for key, value in kw.items():
        setattr(base, key, value)
    return base


def _heli(stage="cruise", type_code="B407", state=None, session=None,
          sim=None, adapt=None, profile=None, *, pids=False, adaptive=True,
          coll_trim=50.0):
    session = session or _session(type_code=type_code,
                                  title=f"Test {type_code}")
    owner = _Owner(session=session, sim=sim, adapt=adapt, state=state,
                   adaptive=adaptive, pids=pids)
    heli = RotorcraftFlight(owner)
    heli.state = HeliState(
        stage=stage, stage_entered_at=time.monotonic(), coll_trim=coll_trim,
        coll_trim_cruise=coll_trim, ias_approach_kt=60.0)
    heli._profile = profile or heli_profile_for(type_code)
    heli._limits = limits_for(type_code, HELICOPTER)
    heli._checklist = lambda *args, **kwargs: None
    heli._last_state = state
    if state is not None:
        heli._last_state = state
    return heli, owner


def _values(owner, name):
    return [value for event, value in owner.sent if event == name]


def _keys(owner):
    return [call.kwargs.get("key") for call in owner._emit.call_args_list]


# -- 1. cyclic trim single owner and bounded persistence ---------------------


def test_cyclic_trim_is_bounded_and_adaptation_rotor_trims_are_sanitized():
    # Old schema three poison is dropped by the store loader.
    legacy = Adaptation.from_dict({
        "schema": 3,
        "trims": {"cyclic": 1917, "pedals": 120, "collective": 90},
        "values": {"cyclic.trim": -92771},
    })
    assert "cyclic" not in legacy.trims
    assert legacy.value("cyclic.trim") == pytest.approx(0.0)

    # A current-schema store with extreme values is bounded on load and
    # its AdaptivePid trims are removed so the rotor controller owns the
    # axes alone.
    adapt = Adaptation.from_dict({
        "schema": 4,
        "trims": {"cyclic": 1917, "pedals": 150, "collective": 80},
        "values": {
            "cyclic.trim": -92771,
            "coll_trim": 999.0,
            "coll.trim.cruise": -50.0,
            "pedals.anti_torque": 999.0,
        },
    })
    state_now = _state(connected=False, on_ground=True, altitude_agl_ft=0.0,
                       altitude_ft=0.0, indicated_airspeed_kt=0.0)
    session = _session(type_code="R22", title="Robinson R22")
    owner = _Owner(session=session, adapt=adapt, state=state_now)
    heli = RotorcraftFlight(owner)
    heli.begin(session)
    assert heli._adapt is adapt
    assert abs(heli.state.cyclic_trim) <= hm.CYCLIC_TRIM_LIMIT
    assert hm.COLL_TRIM_MIN <= heli.state.coll_trim <= hm.COLL_TRIM_MAX
    assert hm.COLL_TRIM_MIN <= heli.state.coll_trim_cruise <= hm.COLL_TRIM_MAX
    assert abs(heli._yaw_trim_err) <= 50.0
    for channel in ("cyclic", "pedals", "collective", "collective_cruise",
                    "rotor"):
        assert channel not in adapt.trims

    # Sustained settled flight with the adaptive loop active never winds
    # either the state trim or the stored scalar past its travel.
    owner.config.immersion.autonomous_pid = True
    owner.config.immersion.autonomous_adaptive = True
    owner._use_pids = True
    heli.state.stage = "cruise"
    heli.state.cyclic_trim = hm.CYCLIC_TRIM_LIMIT - 5.0
    heli._gains = None
    heli._pids = {}
    state = _state(type_code="B407", indicated_airspeed_kt=80.0,
                   ground_speed_kt=80.0, altitude_ft=1000.0,
                   altitude_agl_ft=1000.0, heading_true=90.0,
                   track_true=90.0, collective_position=55.0,
                   rotor_rpm_pct=101.0, engines_running=True)
    for i in range(250):
        state.indicated_airspeed_kt = 80.0 + math.sin(i * 0.7) * 0.8
        heli._fly(state, alt_target=1000.0, ias_target=80.0, vs_target=0.0,
                  throttle=THROTTLE_CRUISE)
        assert abs(heli.state.cyclic_trim) <= hm.CYCLIC_TRIM_LIMIT + 1e-6
    stored = adapt.value("cyclic.trim", 0.0)
    assert abs(stored) <= hm.CYCLIC_TRIM_LIMIT + 1e-6
    for channel in ("cyclic", "pedals", "collective", "collective_cruise",
                    "rotor"):
        assert channel not in adapt.trims


# -- 2. collective trim cadence, physical telemetry and bounds --------------


def test_collective_trim_learning_is_per_second_not_per_call(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(hm.time, "monotonic", lambda: clock[0])

    def run(dt, steps):
        adapt = Adaptation()
        heli, _owner = _heli(type_code="B407", adapt=adapt, coll_trim=30.0)
        heli._adapt = adapt
        state = _state(collective_position=60.0)
        heli._learn_collective_trim(state, 60.0)   # sets clock
        for _ in range(steps):
            clock[0] += dt
            heli._learn_collective_trim(state, 60.0)
        return heli.state.coll_trim

    at_4hz = run(0.25, 16)
    at_1hz = run(1.0, 4)
    assert at_4hz == pytest.approx(at_1hz, abs=0.05)
    assert at_4hz > 30.0


def test_collective_trim_rejects_override_and_clamps_poisoned_loads():
    clock = [10.0]
    old_monotonic = hm.time.monotonic
    hm.time.monotonic = lambda: clock[0]
    try:
        adapt = Adaptation()
        adapt.values["coll_trim"] = 999.0
        adapt.values["coll.trim.cruise"] = -50.0
        state_now = _state(connected=False, on_ground=True,
                           altitude_agl_ft=0.0, altitude_ft=0.0,
                           indicated_airspeed_kt=0.0)
        session = _session(type_code="R22", title="Robinson R22")
        owner = _Owner(session=session, adapt=adapt, state=state_now)
        heli = RotorcraftFlight(owner)
        heli.begin(session)
        assert heli.state.coll_trim == pytest.approx(hm.COLL_TRIM_MAX)
        assert heli.state.coll_trim_cruise == pytest.approx(hm.COLL_TRIM_MIN)
        heli.state.stage = "hover"

        # Unavailable position teaches nothing.
        missing = _state(collective_position=60.0,
                         unavailable=("collective_position",))
        heli._learn_collective_trim(missing, 60.0)
        clock[0] += 1.0
        heli._learn_collective_trim(missing, 60.0)
        assert heli.state.coll_trim == pytest.approx(hm.COLL_TRIM_MAX)

        # Our own override echo teaches nothing either.
        override = _state(collective_position=60.0)
        heli._learn_collective_trim(override, 60.0)
        override.collective_override = True
        clock[0] += 1.0
        heli._learn_collective_trim(override, 60.0)
        assert heli.state.coll_trim == pytest.approx(hm.COLL_TRIM_MAX)

        sim = SimpleNamespace(_controls=SimpleNamespace(
            _latched_overrides={"override_prop_pitch"}))
        owner.sim = sim
        latched = _state(collective_position=60.0)
        heli._learn_collective_trim(latched, 60.0)
        clock[0] += 1.0
        heli._learn_collective_trim(latched, 60.0)
        assert heli.state.coll_trim == pytest.approx(hm.COLL_TRIM_MAX)
    finally:
        hm.time.monotonic = old_monotonic


# -- 3. live identity / adaptation / switch re-resolution -------------------


class _LiveOwner(_Owner):
    def __init__(self, *args, stores=None, **kwargs):
        super().__init__(*args, **kwargs)
        self._stores = stores or {}
        self._identity = ("Robinson R22", "R22")
        self._identity_seen = None
        self._sync_key = None
        self._adapt = None

    def _aircraft_identity(self, state=None):
        if state is not None:
            title = getattr(state, "title", "") or ""
            code = getattr(state, "type_code", "") or ""
            if title or code:
                return title, code
        return self._identity

    def _sync_adaptation(self, state=None):
        title, code = self._aircraft_identity(state)
        adaptive = bool(getattr(self.config.immersion,
                                "autonomous_adaptive", True))
        key = (title, code, adaptive)
        if self._sync_key == key:
            return False
        changed = self._sync_key is not None
        self._sync_key = key
        if adaptive:
            self._adapt = self._stores.get(code, Adaptation(enabled=True))
        else:
            self._adapt = Adaptation(enabled=False)
        return changed


def test_live_identity_and_toggles_refresh_adaptation_gains_and_pids():
    r22 = Adaptation()
    r22.set("coll_trim", 30.0)
    r22.set("cyclic.trim", -500.0)
    r22.set("pedals.anti_torque", 10.0)
    r22.set("pedals.authority.0", 30.0)
    h125 = Adaptation()
    h125.set("coll_trim", 60.0)
    h125.set("cyclic.trim", 1000.0)
    h125.set("pedals.anti_torque", -20.0)
    h125.set("pedals.authority.0", 50.0)
    h125.set("pedals.flip", 1.0)

    state = _state(type_code="R22", title="Robinson R22",
                   connected=False, on_ground=True, altitude_agl_ft=0.0,
                   altitude_ft=0.0, indicated_airspeed_kt=0.0)
    session = _session(type_code="R22", title="Robinson R22")
    owner = _LiveOwner(session=session, state=state, pids=True, adaptive=True,
                       stores={"R22": r22, "H125": h125})
    heli = RotorcraftFlight(owner)
    heli.begin(session)
    assert heli._adapt is r22
    assert heli.state.coll_trim == pytest.approx(30.0)
    assert heli.state.cyclic_trim == pytest.approx(-500.0)
    heli._pids = {"cyclic": object()}
    heli._gains = object()

    # Late live identification settles to the H125.
    moved = _state(type_code="H125", title="Airbus H125",
                   connected=False, on_ground=True, altitude_agl_ft=0.0,
                   altitude_ft=0.0, indicated_airspeed_kt=0.0)
    assert heli._sync_live_adaptation(moved) is True
    assert heli._adapt is h125
    assert heli._pids == {}
    assert heli._gains is None
    assert heli._profile.max_ias_kt == pytest.approx(
        heli_profile_for("H125").max_ias_kt)
    assert heli.state.coll_trim == pytest.approx(60.0)
    assert heli.state.cyclic_trim == pytest.approx(1000.0)
    assert heli._pedal_flip is True
    assert heli._yaw_trim_err == pytest.approx(-20.0)
    assert heli._pedal_authority_b.get(0) == pytest.approx(50.0)

    # Autonomous adaptation toggled off mid-flight: learning is gated and
    # the PIDs fall back to the non-learning controller.
    owner.config.immersion.autonomous_adaptive = False
    assert heli._sync_live_adaptation(moved) is True
    assert heli._adaptive_live() is False
    pid = heli._pid("cyclic")
    assert isinstance(pid, Pid) and not isinstance(pid, AdaptivePid)
    before = heli.state.coll_trim
    heli._learn_collective_trim(moved, 60.0)
    assert heli.state.coll_trim == pytest.approx(before)

    # Toggling autonomous_pid off rebuilds the loops as well.
    owner.config.immersion.autonomous_adaptive = True
    heli._sync_live_adaptation(moved)
    owner._use_pids = False
    assert heli._sync_live_adaptation(moved) is True
    assert heli._pids == {}
    assert heli._use_pids is False


# -- 4. grounded overspeed and legally active torque rating -----------------


def test_grounded_start_overspeed_drives_throttle_down_not_collective():
    state = _state(on_ground=True, altitude_agl_ft=0.0, altitude_ft=0.0,
                   indicated_airspeed_kt=0.0, ground_speed_kt=0.0,
                   rotor_rpm_pct=106.0, collective_position=5.0,
                   engines_running=True)
    heli, owner = _heli(stage="start", type_code="B407", state=state)
    heli.state.coll_trim = 50.0
    heli._collective_last_pct = 5.0
    heli._throttle_last = int(AXIS_MAX * 0.8)
    heli._protect(state, vs=0.0, ias=0.0, agl=0.0)
    assert not _values(owner, COLLECTIVE_SET)
    throttle = _values(owner, HELI_THROTTLE_SET)
    assert throttle
    assert "autonomous.rotorcraft.overspeed" in _keys(owner)
    assert heli._collective_last_pct == pytest.approx(5.0)


@pytest.mark.parametrize("type_code, torque", [("EC35", 72.0),
                                               ("H125", 87.0)])
def test_continuous_torque_limit_governs_after_takeoff_rating_expires(
        type_code, torque):
    active = {"takeoff": True}
    state = _state(on_ground=False, eng_torque_pct=torque,
                   rotor_rpm_pct=102.0, altitude_ft=1000.0)
    heli, owner = _heli(stage="cruise", type_code=type_code, state=state)
    owner._takeoff_rating_active = lambda _s: active["takeoff"]
    heli.state.coll_trim = 50.0
    heli._collective_last_pct = 50.0
    owner.sent.clear()

    # Inside the takeoff window the same torque is legal.
    heli._protect(state, vs=0.0, ias=80.0, agl=1000.0)
    assert "autonomous.rotorcraft.torque" not in _keys(owner)

    # Once the five-minute rating is no longer active, the continuous
    # limit is the ceiling and 72%/87% is over it.
    active["takeoff"] = False
    owner.sent.clear()
    heli._protect(state, vs=0.0, ias=80.0, agl=1000.0)
    assert "autonomous.rotorcraft.torque" in _keys(owner)
    coll = _values(owner, COLLECTIVE_SET)
    assert coll and coll[-1] < int(0.5 * 16384)


# -- 5. takeoff rating clock and helicopter limit table ---------------------


class _EngineWatch(EnginesMixin):
    def __init__(self, stage="hover"):
        self.state = SimpleNamespace(sub="", phase=None, go_around_at=0.0,
                                     takeoff_power_at=0.0, airborne_at=0.0)
        self._heli = SimpleNamespace(state=SimpleNamespace(stage=stage))
        self.session = None


def test_grounded_hover_wait_does_not_consume_takeoff_rating_clock():
    watch = _EngineWatch("hover")
    grounded = SimpleNamespace(on_ground=True, altitude_agl_ft=0.0,
                               vertical_speed_fpm=0.0,
                               collective_position=5.0)
    for t in (0.0, 100.0, 200.0, 300.0, 400.0):
        assert not watch._takeoff_rating_active(grounded, t)
    assert getattr(watch, "_rotor_takeoff_power_at", 0.0) == 0.0

    airborne = SimpleNamespace(on_ground=False, altitude_agl_ft=0.5,
                               vertical_speed_fpm=100.0,
                               collective_position=55.0)
    assert watch._takeoff_rating_active(airborne, 1000.0)
    assert watch._rotor_takeoff_power_at == 1000.0
    assert watch._takeoff_rating_active(airborne, 1299.0)
    assert not watch._takeoff_rating_active(airborne, 1301.0)


@pytest.mark.parametrize("type_code", sorted(hm._HELI_PROFILES))
def test_every_heli_profile_key_has_type_specific_limits(type_code):
    lim = limits_for(type_code, HELICOPTER)
    assert lim is not powerplant._CLASS_LIMITS["helicopter"]
    assert lim.source
    assert lim.tq_takeoff_pct > 0.0 or lim.rpm_max > 0.0


def test_limits_lookup_is_class_qualified():
    heli = limits_for("H125", HELICOPTER)
    assert heli.tq_takeoff_pct == 90.0
    wrong_class = limits_for("H125", "piston_single")
    assert wrong_class.tq_takeoff_pct == 0.0
    assert wrong_class is not heli
    fw_code = limits_for("BE9L", HELICOPTER)
    assert fw_code is powerplant._CLASS_LIMITS["helicopter"]
    assert fw_code.tq_takeoff_nm == 0.0


# -- 6. VRS, tail-rotor margin and H-V guards --------------------------------


def test_vrs_recovery_reduces_collective_and_adds_forward_cyclic():
    state = _state(on_ground=False, altitude_agl_ft=300.0, altitude_ft=300.0,
                   indicated_airspeed_kt=8.0, ground_speed_kt=8.0,
                   vertical_speed_fpm=-1500.0, collective_position=55.0,
                   rotor_rpm_pct=102.0)
    heli, owner = _heli(stage="approach", type_code="B407", state=state)
    heli.state.coll_trim = 50.0
    heli._collective_last_pct = 55.0
    heli._protect(state, vs=-1500.0, ias=8.0, agl=300.0)
    coll = _values(owner, COLLECTIVE_SET)
    assert coll and coll[-1] <= int(50.0 / 100.0 * 16384.0)
    long_axis = _values(owner, CYCLIC_LONG_SET)
    assert long_axis and long_axis[-1] < 0
    assert "autonomous.rotorcraft.vrs" in _keys(owner)

    # A fast steep sink is not VRS: the generic sink pull still adds pitch.
    fast = _state(on_ground=False, altitude_agl_ft=300.0, altitude_ft=300.0,
                  indicated_airspeed_kt=70.0, ground_speed_kt=70.0,
                  vertical_speed_fpm=-2000.0, collective_position=50.0,
                  rotor_rpm_pct=102.0)
    heli2, owner2 = _heli(stage="approach", type_code="B407", state=fast)
    heli2.state.coll_trim = 50.0
    heli2._protect(fast, vs=-2000.0, ias=70.0, agl=300.0)
    coll2 = _values(owner2, COLLECTIVE_SET)
    assert coll2 and coll2[-1] > int(50.0 / 100.0 * 16384.0)


def test_tail_rotor_margin_warns_and_derates_collective_and_pedals():
    hostile = _state(on_ground=False, altitude_ft=8000.0,
                     pressure_altitude_ft=8000.0,
                     ambient_temperature_c=30.0,
                     eng_torque_pct=88.0, rotor_rpm_pct=92.0,
                     collective_position=55.0,
                     ambient_wind_velocity=25.0,
                     ambient_wind_direction=0.0,
                     heading_true=90.0)
    heli, owner = _heli(stage="cruise", type_code="B407", state=hostile)
    heli.state.coll_trim = 50.0
    heli._collective_last_pct = 55.0
    assert heli._tail_rotor_margin(hostile) < hm.TAIL_ROTOR_MARGIN_WARN
    heli._protect(hostile, vs=0.0, ias=80.0, agl=8000.0)
    assert "autonomous.rotorcraft.tail_rotor_margin" in _keys(owner)
    assert heli._collective_last_pct < 45.0

    # Pedal authority is capped by the same margin.
    session = _session(type_code="B407")
    session.assigned_heading = 0.0
    clean = _state(on_ground=False, heading_true=90.0, track_true=90.0,
                   rotor_rpm_pct=102.0)
    heli_clean, owner_clean = _heli(stage="cruise", type_code="B407",
                                    state=clean, session=_session(
                                        type_code="B407"))
    heli_clean.session = session
    heli_clean._fly(clean, alt_target=1000.0, ias_target=60.0, vs_target=0.0,
                    throttle=THROTTLE_CRUISE)
    clean_pedal = max((abs(v) for v in _values(owner_clean, PEDAL_SET)),
                      default=0)
    heli_bad, owner_bad = _heli(stage="cruise", type_code="B407",
                                state=hostile,
                                session=_session(type_code="B407"))
    heli_bad.session = session
    heli_bad._fly(hostile, alt_target=1000.0, ias_target=60.0,
                  vs_target=0.0, throttle=THROTTLE_CRUISE)
    bad_pedal = max((abs(v) for v in _values(owner_bad, PEDAL_SET)), default=0)
    assert bad_pedal < clean_pedal


def test_hv_envelope_dwell_forces_climb_and_acceleration_out(monkeypatch):
    clock = [50.0]
    monkeypatch.setattr(hm.time, "monotonic", lambda: clock[0])
    state = _state(on_ground=False, altitude_agl_ft=100.0,
                   altitude_ft=100.0, indicated_airspeed_kt=8.0,
                   ground_speed_kt=8.0, track_true=90.0,
                   heading_true=90.0, rotor_rpm_pct=102.0)
    heli, owner = _heli(stage="approach", type_code="R22", state=state)
    assert heli._in_hv_avoid(100.0, 8.0) is True
    assert heli._in_hv_avoid(10.0, 8.0) is False
    assert heli._in_hv_avoid(400.0, 8.0) is False
    assert heli._hv_dwell_exceeded(state, 100.0, 8.0) is False
    clock[0] += hm.HV_DWELL_LIMIT_S + 1.0
    assert heli._hv_dwell_exceeded(state, 100.0, 8.0) is True
    heli._fly(state, agl_target=100.0, ias_target=8.0, vs_target=0.0,
              throttle=THROTTLE_CRUISE)
    assert heli._collective_demand_pct > 30.0
    assert "autonomous.rotorcraft.hv_guard" in _keys(owner)


# -- 7. tri-state shutdown and RPM-collapse engine-out ----------------------


def _shutdown_state(**kw):
    base = _state(on_ground=True, ground_speed_kt=0.0, altitude_agl_ft=0.0,
                  altitude_ft=0.0, vertical_speed_fpm=0.0,
                  engines_running=None, engine_count=1,
                  rotor_rpm_pct=None, rotor_brake_available=False,
                  collective_position=0.0)
    for key, value in kw.items():
        setattr(base, key, value)
    return base


def test_all_none_combustion_and_rpm_shutdown_holds_electrics():
    heli, owner = _heli(stage="shutdown", type_code="R22")
    owner._checklists_settled = lambda: True
    unknown = _shutdown_state()
    heli._shutdown(unknown)
    names = [n for n, _ in owner.sent]
    assert b"AVIONICS_MASTER_SET" not in names
    assert b"MASTER_BATTERY_SET" not in names
    assert heli.state.stage == "shutdown"

    # After cool-down it asks the engine to stop but still does not cut
    # electrics without positive stopped evidence or the timeout.
    heli.state.shutdown_at = time.monotonic() - 130.0
    owner.sent.clear()
    heli._shutdown(unknown)
    names = [n for n, _ in owner.sent]
    assert ENGINE_STOP in names
    assert b"AVIONICS_MASTER_SET" not in names
    assert b"MASTER_BATTERY_SET" not in names
    assert "autonomous.rotorcraft.shutdown_hold" in _keys(owner)

    # Conservative timeout eventually secures if the channels stay absent.
    heli.state.shutdown_at = time.monotonic() - (
        hm.SHUTDOWN_SECURE_TIMEOUT_S + 5.0)
    owner.sent.clear()
    heli._shutdown(unknown)
    names = [n for n, _ in owner.sent]
    assert b"AVIONICS_MASTER_SET" in names
    assert b"MASTER_BATTERY_SET" in names
    assert heli.state.stage == "done"


def test_published_combustion_off_without_rpm_also_waits_for_rotor_proof():
    heli, owner = _heli(stage="shutdown", type_code="R22")
    owner._checklists_settled = lambda: True
    state = _shutdown_state(engines_running=False, rotor_rpm_pct=None)
    heli._shutdown(state)
    names = [n for n, _ in owner.sent]
    assert b"AVIONICS_MASTER_SET" not in names
    assert b"MASTER_BATTERY_SET" not in names
    heli.state.shutdown_at = time.monotonic() - 130.0
    owner.sent.clear()
    heli._shutdown(state)
    names = [n for n, _ in owner.sent]
    assert b"AVIONICS_MASTER_SET" not in names
    assert heli.state.stage == "shutdown"


def test_rpm_collapse_with_unavailable_combustion_enters_autorotation():
    heli, owner = _heli(stage="cruise", type_code="R22")
    state = _state(on_ground=False, rotor_rpm_pct=55.0,
                   engines_running=None, engine_count=1,
                   altitude_agl_ft=500.0, altitude_ft=500.0,
                   indicated_airspeed_kt=65.0, ground_speed_kt=65.0,
                   vertical_speed_fpm=-500.0, heading_true=90.0,
                   track_true=90.0, has_position=False,
                   unavailable=("engines_running",))
    assert heli._engine_lost(state) is False
    heli._engine_lost_since = time.monotonic() - 3.0
    assert heli._engine_lost(state) is True
    heli._last_tick = 0.0
    heli.tick(state)
    assert heli.state.stage == "autorotate"
    owner._declare_emergency.assert_called_once()


# -- 8. approach/landing handoff, hover gate and touchdown commit ----------


def test_high_speed_low_arrival_goes_around_instead_of_landing():
    state = _state(on_ground=False, altitude_agl_ft=30.0, altitude_ft=30.0,
                   indicated_airspeed_kt=35.0, ground_speed_kt=35.0,
                   vertical_speed_fpm=-200.0, heading_true=90.0,
                   track_true=90.0, rotor_rpm_pct=102.0)
    heli, owner = _heli(stage="approach", type_code="B407", state=state)
    heli._fly = Mock()
    heli._approach_to_the_spot(state, agl=30.0, dist=0.08)
    assert heli.state.stage == "approach"
    assert heli._fly.called
    kw = heli._fly.call_args.kwargs
    assert kw["vs_target"] > 0.0
    assert kw["ias_target"] > 15.0
    assert kw["agl_target"] >= heli._departure_safe_agl_ft()
    assert "autonomous.rotorcraft.go_around" in _keys(owner)


def test_hover_gate_rejects_five_feet_and_fifteen_knots():
    state = _state(on_ground=False, altitude_agl_ft=5.0, altitude_ft=5.0,
                   ground_speed_kt=15.0, indicated_airspeed_kt=15.0,
                   vertical_speed_fpm=0.0, heading_true=90.0,
                   track_true=90.0, rotor_rpm_pct=102.0)
    heli, _owner = _heli(stage="hover", type_code="R22", state=state)
    heli._liftoff_ready = lambda _s: True
    heli._hold_hover = Mock()
    heli._deck_hdg = 90.0
    heli._hover_stable_at = time.monotonic() - 5.0
    heli._hover_control(state)
    assert heli.state.stage == "hover"
    assert heli._hover_stable_at == 0.0


def test_hard_banked_touchdown_defers_collective_chop_and_secure():
    state = _state(on_ground=True, altitude_agl_ft=0.0, altitude_ft=0.0,
                   ground_speed_kt=2.0, vertical_speed_fpm=-800.0,
                   bank_deg=14.0, rotor_rpm_pct=100.0,
                   engines_running=True, heading_true=90.0)
    heli, owner = _heli(stage="landing", type_code="B407", state=state)
    heli.state.coll_trim = 50.0
    heli._landing(state)
    assert heli.state.stage == "landing"
    assert heli._touchdown_hard is True
    assert heli._touchdown_sink_fpm == pytest.approx(-800.0)
    assert heli._touchdown_bank_deg == pytest.approx(14.0)
    assert heli._collective_last_pct > 5.0
    names = [n for n, _ in owner.sent]
    assert b"MASTER_BATTERY_SET" not in names
    assert b"AVIONICS_MASTER_SET" not in names
    assert ENGINE_STOP not in names


# -- 9. per-type crosswind/tailwind and wind-shift handling -----------------


def test_crosswind_and_tailwind_limits_are_component_based():
    profile = heli_profile_for("R22")
    assert profile.max_crosswind_kt < profile.max_wind_kt
    assert profile.max_tailwind_kt < profile.max_wind_kt
    heli, owner = _heli(stage="hover", type_code="R22",
                        profile=profile)
    crosswind = _state(on_ground=False, heading_true=0.0,
                       ambient_wind_direction=90.0,
                       ambient_wind_velocity=profile.max_crosswind_kt + 5.0)
    _speed, _head, cross, tail = heli._wind_components(crosswind, 0.0)
    assert cross == pytest.approx(profile.max_crosswind_kt + 5.0)
    assert tail == pytest.approx(0.0)
    assert heli._check_wind_limits(crosswind, "hover") is False
    assert "autonomous.rotorcraft.wind_limit" in _keys(owner)

    tailwind = _state(on_ground=False, heading_true=0.0,
                      ambient_wind_direction=180.0,
                      ambient_wind_velocity=profile.max_tailwind_kt + 4.0)
    _speed, _head, cross, tail = heli._wind_components(tailwind, 0.0)
    assert tail == pytest.approx(profile.max_tailwind_kt + 4.0)
    assert heli._check_wind_limits(tailwind, "approach") is False


def test_landing_recomputes_into_wind_heading_when_wind_shifts():
    state = _state(on_ground=False, altitude_agl_ft=15.0, altitude_ft=15.0,
                   vertical_speed_fpm=-100.0, ground_speed_kt=0.0,
                   indicated_airspeed_kt=0.0, heading_true=135.0,
                   track_true=135.0, ambient_wind_direction=270.0,
                   ambient_wind_velocity=10.0, rotor_rpm_pct=100.0)
    heli, owner = _heli(stage="landing", type_code="R22", state=state)
    heli._fly = Mock()
    heli._landing(state)
    assert heli._land_hdg == pytest.approx(270.0)
    state.ambient_wind_direction = 180.0
    state.ambient_wind_velocity = 12.0
    heli._landing(state)
    assert heli._land_hdg == pytest.approx(180.0)
    assert "autonomous.rotorcraft.wind_shift" in _keys(owner)


def test_hover_taxi_and_departure_check_wind_limits():
    profile = heli_profile_for("R22")
    wind = _state(on_ground=False, heading_true=90.0,
                  ambient_wind_direction=180.0,
                  ambient_wind_velocity=profile.max_crosswind_kt + 8.0)
    heli, owner = _heli(stage="departure", type_code="R22",
                        profile=profile, state=wind)
    heli._fly = Mock()
    heli._departure(wind)
    assert "autonomous.rotorcraft.wind_limit" in _keys(owner)

    heli2, owner2 = _heli(stage="taxi", type_code="R22",
                          profile=profile, state=wind)
    heli2._fly = Mock()
    heli2._taxi_stop_and_hold(wind, target_kt=6.0, hover=True)
    assert "autonomous.rotorcraft.wind_limit" in _keys(owner2)
    assert heli2._fly.call_args.kwargs["ias_target"] <= 4.0


def test_weather_ops_wind_limits_use_the_helicopter_profile():
    shell = SimpleNamespace(
        _is_helicopter=True,
        session=SimpleNamespace(aircraft=SimpleNamespace(type_code="R22")),
        _last_state=None)
    cross, tail = WeatherOpsMixin._wind_limits(shell)
    profile = heli_profile_for("R22")
    assert cross == pytest.approx(profile.max_crosswind_kt)
    assert tail == pytest.approx(profile.max_tailwind_kt)
    assert cross < 99.0 and tail < 99.0
