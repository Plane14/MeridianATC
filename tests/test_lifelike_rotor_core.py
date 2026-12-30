"""Regression tests for rotorcraft wire, handoff, interlock, sensor, and taxi handling."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import autonomous_heli as hm
from meridianatc.atc.aircraft_class import HELICOPTER
from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous.checklists import ChecklistsMixin
from meridianatc.atc.autonomous_heli import (
    COLLECTIVE_SET,
    CYCLIC_LONG_SET,
    DEFAULT_HELI_PROFILE,
    ENGINE_STOP,
    HELI_THROTTLE_SET,
    PEDAL_SET,
    HeliState,
    RotorcraftFlight,
    _collective_position,
    _engines_lit,
    _rotor_brake_available,
    _rotor_rpm,
)
from meridianatc.atc.powerplant import limits_for
from meridianatc.sim.adapters.rotorcraft import RotorcraftAdapter


class _Owner:
    def __init__(self, state=None, session=None, sim=None, director=None):
        self.config = SimpleNamespace(
            immersion=SimpleNamespace(autonomous_pid=False))
        self.session = session or SimpleNamespace(
            aircraft=SimpleNamespace(type_code="R22", title="Robinson R22"),
            destination=None, taxi_path=None, phase=None,
            cleared_takeoff=True, cleared_landing=True)
        self.sim = sim
        self.director = director
        self.get_state = lambda: state
        self.crew = SimpleNamespace(checklists=None)
        self.on_event = Mock()
        self.state = AutonomousState()
        self.sent = []
        self._send_event = self._send
        self._emit = Mock()
        self._engines_out = self._engines_out
        self._use_pids = False
        self._envelope_protection = True
        self._set_error = Mock()
        self._declare_emergency = Mock()
        self._transition = Mock()
        self._checklist_ready = lambda name: True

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


def _heli(stage="cruise", type_code="R22", state=None, session=None, sim=None,
          director=None):
    owner = _Owner(state=state, session=session, sim=sim, director=director)
    heli = RotorcraftFlight(owner)
    heli.state = HeliState(
        stage=stage, stage_entered_at=time.monotonic(), coll_trim=50.0,
        ias_approach_kt=60.0)
    heli._profile = DEFAULT_HELI_PROFILE
    heli._limits = limits_for(type_code, HELICOPTER)
    heli._checklist = lambda *args, **kwargs: None
    return heli, owner


def _values(owner, name):
    return [value for event, value in owner.sent if event == name]


# -- 1. collective wire mapping and fallback --------------------------------


class _Director:
    def __init__(self, failed=(), kind="simconnect"):
        self.calls = []
        self.failed = set(failed)
        if kind is not None:
            self.sim = SimpleNamespace(kind=kind)

    def send(self, name, value=0):
        self.calls.append((name, value))
        return name not in self.failed


def test_rotorcraft_adapter_collective_is_unipolar_with_named_fallback():
    director = _Director()
    adapter = RotorcraftAdapter(director)
    assert adapter.collective(0.0)
    assert adapter.collective(50.0)
    assert adapter.collective(100.0)
    assert [(name, value) for name, value in director.calls] == [
        (b"AXIS_COLLECTIVE_SET", 0),
        (b"AXIS_COLLECTIVE_SET", 8192),
        (b"AXIS_COLLECTIVE_SET", 16384),
    ]
    assert all(0 <= value <= 16384 for _name, value in director.calls)

    failed = _Director(failed={b"AXIS_COLLECTIVE_SET"})
    adapter2 = RotorcraftAdapter(failed)
    assert adapter2.collective(75.0)
    assert failed.calls == [
        (b"AXIS_COLLECTIVE_SET", 12288),
        (b"HELICOPTER_COLLECTIVE_SET", 12288),
    ]

    failed_all = _Director(failed={
        b"AXIS_COLLECTIVE_SET", b"HELICOPTER_COLLECTIVE_SET"})
    adapter3 = RotorcraftAdapter(failed_all)
    assert adapter3.collective(25.0)
    assert failed_all.calls[-1] == (b"COLLECTIVE_SET", 4096)


def test_rotorcraft_adapter_keeps_signed_axis_only_for_xplane():
    director = _Director(kind="xplane")
    adapter = RotorcraftAdapter(director)
    assert adapter.collective(0.0)
    assert adapter.collective(100.0)
    assert adapter.collective(50.0)
    assert director.calls == [
        (b"AXIS_COLLECTIVE_SET", -16383),
        (b"AXIS_COLLECTIVE_SET", 16383),
        (b"AXIS_COLLECTIVE_SET", 0),
    ]


def test_controller_collective_validates_range_and_falls_back(monkeypatch):
    heli, owner = _heli(sim=SimpleNamespace(kind="simconnect"))
    heli._collective(-20.0)
    heli._collective(150.0)
    assert _values(owner, COLLECTIVE_SET) == [0, 16384]

    ok_axis = _values(owner, COLLECTIVE_SET)
    assert all(0 <= value <= 16384 for value in ok_axis)

    heli2, owner2 = _heli(sim=SimpleNamespace(kind="simconnect"))
    owner2._send_event = lambda name, value=0: (
        owner2.sent.append((name, value)) or name != COLLECTIVE_SET)
    # First event fails, named fallback succeeds.
    heli2._collective(60.0)
    assert owner2.sent[-1] == (b"HELICOPTER_COLLECTIVE_SET",
                               int(round(0.6 * 16384)))

    heli3, owner3 = _heli(sim=SimpleNamespace(kind="simconnect"))
    owner3._send_event = lambda name, value=0: (
        owner3.sent.append((name, value))
        or name == b"COLLECTIVE_SET")
    heli3._collective(60.0)
    assert [name for name, _ in owner3.sent] == [
        COLLECTIVE_SET, b"HELICOPTER_COLLECTIVE_SET", b"COLLECTIVE_SET"]
    assert all(0 <= value <= 16384 for _name, value in owner3.sent)

    heli4, owner4 = _heli(sim=SimpleNamespace(kind="xplane"))
    heli4._collective(0.0)
    heli4._collective(100.0)
    assert _values(owner4, COLLECTIVE_SET) == [-16383, 16383]


class _ChecklistHarness(ChecklistsMixin):
    pass


def test_checklist_collective_uses_same_validated_mapping():
    flight = _ChecklistHarness()
    flight.state = AutonomousState()
    flight.state.phase = None
    flight.sim = SimpleNamespace(kind="simconnect")
    flight.director = Mock()
    flight.director.send.return_value = True
    state = SimpleNamespace(unavailable=(), source="simconnect")
    assert flight._switch_for(state, "collective_position", 75)
    flight.director.send.assert_called_with(b"AXIS_COLLECTIVE_SET", 12288)

    flight.director.send.reset_mock()
    flight.director.send.side_effect = (
        lambda name, value=0: name != b"AXIS_COLLECTIVE_SET")
    assert flight._switch_for(state, "collective_position", 50)
    assert flight.director.send.call_args_list[-1].args == (
        b"HELICOPTER_COLLECTIVE_SET", 8192)


# -- 2. handoff, slew, fast-thread race, chained reset ----------------------


def test_zero_tail_rotor_is_immediate_not_slew_limited():
    heli, owner = _heli()
    heli._send_tail_rotor(10000)
    heli._send_tail_rotor(0)
    assert _values(owner, PEDAL_SET)[-1] == 0


def test_handoff_stops_fast_thread_and_no_write_follows_release():
    sim = SimpleNamespace(
        _values={
            "pitch_deg": 0.0, "bank_deg": 0.0,
            "pitch_rate_degs": 0.0, "roll_rate_degs": 0.0,
            "vertical_speed_fpm": 0.0, "yaw_rate_degs": 0.0,
        },
        _lock=None,
        release_overrides=Mock(),
    )
    heli, owner = _heli(sim=sim)
    entered = threading.Event()
    release = threading.Event()
    original = heli._collective

    def slow_collective(pct, **kwargs):
        entered.set()
        release.wait(2.0)
        return original(pct, **kwargs)

    heli._collective = slow_collective
    heli._ensure_fast_loop()
    heli._fast_active = True
    heli._fast_until = time.monotonic() + 5.0
    heli._fast_coll = 55.0
    heli._fast_trim_long = -1500.0
    heli._fast_att_long = False
    heli._fast_att_lat = False
    heli._fast_pedal_live = False
    heli._fast_bias_lat = 0.0
    assert entered.wait(2.0)

    handoff = threading.Thread(target=heli.handoff)
    handoff.start()
    # handoff bumps generation/deactivates synchronously before waiting lock
    for _ in range(100):
        if not heli._fast_active:
            break
        time.sleep(0.005)
    assert not heli._fast_active
    release.set()
    handoff.join(2.0)
    assert not handoff.is_alive()
    sim.release_overrides.assert_called_once()
    assert heli._fast_thread is None or not heli._fast_thread.is_alive()
    count = len(owner.sent)
    time.sleep(0.2)
    assert len(owner.sent) == count
    assert _values(owner, PEDAL_SET)[-1] == 0


def test_chained_leg_resets_gains_artstab_and_pids():
    state_now = SimpleNamespace(
        service_ceiling_ft=14000.0, design_cruise_alt_ft=0.0,
        barber_pole_kt=0.0, design_vc_kt=0.0, connected=False,
        on_ground=True, altitude_agl_ft=0.0, indicated_airspeed_kt=0.0,
        altitude_ft=0.0)
    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code="R22", title="Robinson R22"),
        destination=SimpleNamespace(lat=45.0, lon=5.0, elev_ft=0.0,
                                    ident="DEST"),
        cruise_altitude_ft=3000.0, phase=None, ifr=False)
    owner = _Owner(state=state_now, session=session)
    heli = RotorcraftFlight(owner)
    heli.begin(session)
    heli._gains = object()
    heli._pids = {"collective": object()}
    heli._artstab_done = True
    heli._artstab_active = True
    heli.begin(session)
    assert heli._gains is None
    assert heli._pids == {}
    assert heli._artstab_done is False
    assert heli._artstab_active is False


# -- 3. landing / shutdown interlocks ---------------------------------------


def _ground_state(**kw):
    base = SimpleNamespace(
        on_ground=True, ground_speed_kt=0.0, rotor_rpm_pct=60.0,
        engines_running=True, engine_count=1, eng_itt_c=0.0,
        rotor_brake_available=False, rotor_brake_active=False,
        collective_position=0.0, unavailable=(), heading_true=90.0,
        altitude_agl_ft=0.0, vertical_speed_fpm=0.0)
    for key, value in kw.items():
        setattr(base, key, value)
    return base


def test_landing_debounces_bounce_and_parking_brake_only_after_settle():
    heli, owner = _heli(stage="landing")
    heli._fly = Mock()
    state = _ground_state()
    heli._landing(state)
    assert heli.state.stage == "landing"
    assert b"PARKING_BRAKE_SET" not in [n for n, _ in owner.sent]

    # Bounce before commitment: clear the contact latch and keep landing.
    bounced = _ground_state(on_ground=False, altitude_agl_ft=5.0,
                            vertical_speed_fpm=-120.0)
    heli._landing(bounced)
    assert heli.state.stage == "landing"
    assert heli._ground_contact_ticks == 0

    for _ in range(hm.TOUCHDOWN_SETTLE_TICKS):
        heli._landing(state)
    assert heli.state.stage == "shutdown"
    assert b"PARKING_BRAKE_SET" in [n for n, _ in owner.sent]
    assert heil_pb(owner) == 1


def heil_pb(owner):
    vals = _values(owner, b"PARKING_BRAKE_SET")
    return vals[-1] if vals else None


def test_shutdown_bounce_returns_to_landing_without_cutting_controls():
    heli, owner = _heli(stage="shutdown")
    state = _ground_state(on_ground=False, altitude_agl_ft=4.0,
                          ground_speed_kt=3.0)
    heli._shutdown(state)
    assert heli.state.stage == "landing"
    assert not _values(owner, HELI_THROTTLE_SET)
    assert not _values(owner, b"PARKING_BRAKE_SET")


def test_rotor_brake_requires_availability_true_and_low_rpm():
    heli, owner = _heli(stage="shutdown", type_code="B06")
    owner._checklists_settled = lambda: True
    heli.state.shutdown_at = time.monotonic() - 130.0
    high = _ground_state(rotor_rpm_pct=100.0, rotor_brake_available=True,
                         engines_running=True)
    heli._shutdown(high)
    assert b"ROTOR_BRAKE_ON" not in [n for n, _ in owner.sent]

    low = _ground_state(rotor_rpm_pct=20.0, rotor_brake_available=True,
                        engines_running=True)
    heli._shutdown(low)
    assert b"ROTOR_BRAKE_ON" in [n for n, _ in owner.sent]

    heli2, owner2 = _heli(stage="shutdown", type_code="B06")
    owner2._checklists_settled = lambda: True
    heli2.state.shutdown_at = time.monotonic() - 130.0
    unknown = _ground_state(rotor_rpm_pct=20.0,
                            rotor_brake_available=None)
    heli2._shutdown(unknown)
    assert b"ROTOR_BRAKE_ON" not in [n for n, _ in owner2.sent]
    assert _rotor_brake_available(unknown) is False


def test_checklist_rotor_brake_action_is_rpm_and_availability_gated():
    flight = _ChecklistHarness()
    flight.state = AutonomousState()
    flight.director = Mock()
    flight.director.send.return_value = True
    high = SimpleNamespace(unavailable=(), rotor_brake_available=True,
                           rotor_rpm_pct=100.0)
    assert not flight._switch_for(high, "rotor_brake_active", True)
    flight.director.send.assert_not_called()

    low = SimpleNamespace(unavailable=(), rotor_brake_available=True,
                          rotor_rpm_pct=20.0)
    assert flight._switch_for(low, "rotor_brake_active", True)
    flight.director.send.assert_called_with(b"ROTOR_BRAKE_ON", 0)

    flight.director.send.reset_mock()
    missing = SimpleNamespace(unavailable=(), rotor_brake_available=None,
                              rotor_rpm_pct=20.0)
    assert not flight._switch_for(missing, "rotor_brake_active", True)
    flight.director.send.assert_not_called()


def test_shutdown_retries_engine_stop_holds_electrics_and_secures():
    heli, owner = _heli(stage="shutdown", type_code="B06")
    owner._checklists_settled = lambda: True
    owner._shutdown_engines = Mock()
    heli.state.shutdown_at = time.monotonic() - 500.0
    running = _ground_state(engines_running=True, rotor_rpm_pct=60.0,
                            eng_itt_c=0.0)
    heli._shutdown(running)
    assert _values(owner, ENGINE_STOP) == [1]
    assert not _values(owner, b"MASTER_BATTERY_SET")
    assert heli.state.stage == "shutdown"
    assert any(c.kwargs.get("key") == "autonomous.rotorcraft.shutdown_hold"
               for c in owner._emit.call_args_list)

    heli._engine_stop_retry_at = time.monotonic() - 6.0
    heli._shutdown(running)
    assert _values(owner, ENGINE_STOP) == [1, 1]
    owner._shutdown_engines.assert_called_once()

    stopped = _ground_state(engines_running=False, rotor_rpm_pct=0.0)
    heli._shutdown(stopped)
    assert b"AVIONICS_MASTER_SET" in [n for n, _ in owner.sent]
    assert b"MASTER_BATTERY_SET" in [n for n, _ in owner.sent]
    assert heli.state.stage == "done"


def test_engine_out_landing_applies_parking_brake():
    heli, owner = _heli(stage="autorotate")
    state = _ground_state(engines_running=False, rotor_rpm_pct=10.0)
    heli._autorotate(state)
    assert (b"PARKING_BRAKE_SET", 1) in owner.sent
    assert heli.state.stage == "shutdown"


def test_checklist_holds_cool_down_electrical_and_cutoff_interlocks():
    flight = _ChecklistHarness()
    flight.state = AutonomousState()
    flight.state.shutdown_at = time.monotonic()
    flight._is_helicopter = True
    flight._checklist_active = "shutdown"
    flight.crew = SimpleNamespace(checklists=None)
    flight.director = Mock()
    flight.director.mixture.return_value = True
    state = SimpleNamespace(
        type_code="R22", category="Helicopter", unavailable=(),
        on_ground=True, ground_speed_kt=0.0, engines_running=True,
        engine_count=1, rotor_rpm_pct=60.0, collective_position=0.0)
    item = SimpleNamespace(
        challenge_in=lambda _lang: "Idle cool-down",
        response_in=lambda _lang: "", checks=())
    assert flight._rotor_shutdown_cool_hold(state, item, "shutdown")
    assert not flight._checklist_electrical_allowed(state, False)
    assert not flight._switch_for(state, "mixture_pct", 0)
    flight.director.mixture.assert_not_called()

    flight.state.shutdown_at = time.monotonic() - 125.0
    assert not flight._rotor_shutdown_cool_hold(state, item, "shutdown")
    assert flight._switch_for(state, "mixture_pct", 0)
    flight.director.mixture.assert_called_once_with(0.0)

    stopped = SimpleNamespace(
        type_code="R22", category="Helicopter", unavailable=(),
        on_ground=True, engines_running=False, rotor_rpm_pct=0.0)
    assert flight._checklist_electrical_allowed(stopped, False)


def test_checklist_engine_item_respects_cooldown_and_low_collective():
    flight = _ChecklistHarness()
    flight.state = AutonomousState()
    flight.state.shutdown_at = time.monotonic()
    flight._shutdown_engines = Mock()
    flight._is_helicopter = True
    flight.crew = SimpleNamespace(checklists=None)
    flight.director = Mock()
    state = SimpleNamespace(
        type_code="R22", category="Helicopter", unavailable=(),
        on_ground=True, ground_speed_kt=0.0, engines_running=True,
        rotor_rpm_pct=60.0, collective_position=0.0)
    assert not flight._engines_for_checklist(False, state)
    flight._shutdown_engines.assert_not_called()

    flight.state.shutdown_at = time.monotonic() - 125.0
    assert flight._engines_for_checklist(False, state)
    flight._shutdown_engines.assert_called_once()

    flight._shutdown_engines.reset_mock()
    high_coll = SimpleNamespace(
        type_code="R22", category="Helicopter", unavailable=(),
        on_ground=True, ground_speed_kt=0.0, engines_running=True,
        rotor_rpm_pct=60.0, collective_position=55.0)
    assert not flight._engines_for_checklist(False, high_coll)
    flight._shutdown_engines.assert_not_called()


# -- 4. sensor absence vs published zero ------------------------------------


def test_engines_lit_requires_all_reported_twin_slots():
    assert not _engines_lit(SimpleNamespace(
        engine_count=2, engines_running=True, eng2_combustion=None))
    assert not _engines_lit(SimpleNamespace(
        engine_count=2, engines_running=True, eng2_combustion=False))
    assert _engines_lit(SimpleNamespace(
        engine_count=2, engines_running=True, eng2_combustion=True))
    assert _engines_lit(SimpleNamespace(
        engine_count=1, engines_running=True))


def test_no_rpm_telemetry_still_captures_deck_heading():
    heli, owner = _heli(stage="hover")
    state = _ground_state(
        rotor_rpm_pct=0.0, unavailable=("rotor_rpm_pct",),
        engines_running=True, heading_true=75.0)
    assert _rotor_rpm(state) is None
    heli._hold_deck_heading(state)
    assert heli._deck_hdg == pytest.approx(75.0)
    assert any(name == PEDAL_SET for name, _ in owner.sent)


def test_published_zero_rotor_blocks_hover_gate_but_unavailable_may_open():
    heli, _owner = _heli(stage="hover")
    heli._hold_hover = Mock()
    heli._checklist_ready = lambda _n: True
    heli._departure_release = True
    heli.state.stage_entered_at = time.monotonic() - 60.0
    state = _ground_state(
        rotor_rpm_pct=0.0, engines_running=True,
        rotor_clutch_active=True)
    # Published zero is a stopped/braked rotor, not a missing sensor.
    heli._hover(state)
    heli._hold_hover.assert_not_called()

    heli2, _owner2 = _heli(stage="hover")
    heli2._hold_hover = Mock()
    heli2._checklist_ready = lambda _n: True
    heli2._departure_release = True
    heli2.state.stage_entered_at = time.monotonic() - 60.0
    missing = _ground_state(
        rotor_rpm_pct=0.0, unavailable=("rotor_rpm_pct",),
        engines_running=True, rotor_clutch_active=True)
    heli2._hover(missing)
    heli2._hold_hover.assert_called()


def test_missing_collective_position_is_not_zero_for_learning():
    state = _ground_state(
        unavailable=("collective_position",), collective_position=0.0)
    assert _collective_position(state) is None
    heli, _owner = _heli(stage="hover")
    heli.state.coll_trim = 42.0
    state.on_ground = False
    state.altitude_agl_ft = 10.0
    state.indicated_airspeed_kt = 0.0
    state.rotor_rpm_pct = 100.0
    state.vertical_speed_fpm = 0.0
    state.track_true = 90.0
    state.pitch_deg = state.bank_deg = 0.0
    state.rotor_lateral_trim_pct = 0.0
    state.has_position = False
    heli._fly(state, agl_target=10.0, ias_target=0.0, vs_target=0.0,
              throttle=hm.THROTTLE_HOVER)
    assert heli.state.coll_trim == pytest.approx(42.0)


# -- 5. wheeled vs skid taxi and castoring ----------------------------------


class _FakeDirector:
    def __init__(self):
        self.steering_calls = []
        self.brake_splits = []
        self.brake_calls = []

    def steering(self, value):
        self.steering_calls.append(value)
        return True

    def brakes_split(self, left, right):
        self.brake_splits.append((left, right))
        return True

    def brakes(self, value):
        self.brake_calls.append(value)
        return True


def _taxi_setup(gear_kind, *, castor=None, source="simconnect",
                path=((45.0, 5.0), (45.0, 5.002))):
    director = _FakeDirector()
    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code="S76" if gear_kind.startswith("wheeled")
                                 else "R22", title=""),
        destination=None, taxi_path=list(path), phase=None,
        cleared_takeoff=True, cleared_landing=True)
    sim = SimpleNamespace(kind=source)
    owner = _Owner(session=session, sim=sim, director=director)
    heli = RotorcraftFlight(owner)
    heli.state = HeliState(stage="taxi", stage_entered_at=time.monotonic(),
                           coll_trim=45.0, ias_approach_kt=60.0)
    heli._profile = DEFAULT_HELI_PROFILE
    heli._limits = limits_for("S76" if gear_kind.startswith("wheeled")
                              else "R22", HELICOPTER)
    heli._cat_profile = SimpleNamespace(
        gear_kind=gear_kind, retractable_gear=gear_kind == "wheeled_retract")
    heli._checklist = lambda *args, **kwargs: None
    heli._departure_release = True
    state = _ground_state(
        type_code="S76" if gear_kind.startswith("wheeled") else "R22",
        source=source, castoring_wheel=castor,
        latitude=path[0][0], longitude=path[0][1], has_position=True,
        heading_true=0.0, track_true=0.0, ground_speed_kt=2.0,
        engines_running=True, rotor_rpm_pct=100.0, collective_position=5.0,
        rotor_clutch_active=True)
    return heli, state, director


def test_wheeled_heli_taxis_on_wheels_with_steering_and_low_collective():
    heli, state, director = _taxi_setup("wheeled_retract")
    heli._taxi(state)
    assert heli.state.stage == "taxi"
    assert (b"PARKING_BRAKE_SET", 0) in heli.owner.sent
    assert director.steering_calls and any(
        abs(value) > 0.05 for value in director.steering_calls)
    coll = _values(heli.owner, COLLECTIVE_SET)
    assert coll and coll[-1] <= int(0.10 * 16384)
    cyc = _values(heli.owner, CYCLIC_LONG_SET)
    assert cyc and cyc[-1] < 0


def test_skid_heli_does_not_roll_and_uses_vertical_lift_hover_taxi():
    heli, state, director = _taxi_setup("skid", source="simconnect")
    # The liftoff gate now requires the type's green Nr band sustained and
    # the hover readiness clock, not the generic spool floor.
    state.rotor_rpm_pct = 102.0
    heli.state.stage_entered_at = time.monotonic() - 20.0
    heli._rotor_green_since = time.monotonic() - 2.0
    called = []
    heli._hold_hover = lambda st: called.append(st)
    heli._taxi(state)
    assert heli.state.stage == "taxi"
    assert called, "skid helicopter must lift vertically, not roll"
    assert not director.steering_calls
    assert not director.brake_splits
    assert not _values(heli.owner, CYCLIC_LONG_SET)


def test_castoring_wheeled_heli_uses_differential_brakes_on_msfs():
    heli, state, director = _taxi_setup(
        "wheeled_fixed", castor=True, source="simconnect")
    state.heading_true = 0.0
    heli._taxi(state)
    assert director.brake_splits
    left, right = director.brake_splits[-1]
    assert abs(left - right) > 0.05
    assert max(left, right) > 0.0
    assert all(abs(v) < 1e-9 for v in director.steering_calls)


def test_castoring_wheeled_heli_uses_steering_override_on_xplane():
    heli, state, director = _taxi_setup(
        "wheeled_fixed", castor=True, source="xplane")
    state.heading_true = 0.0
    heli._taxi(state)
    assert director.steering_calls
    assert any(abs(v) > 0.05 for v in director.steering_calls)
    assert not any(max(l, r) > 0.0 for l, r in director.brake_splits)
