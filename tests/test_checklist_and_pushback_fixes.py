"""Regression tests for checklist following, scoping, and pushback safety fixes."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc import checklist, checklist_files
from meridianatc.atc.autonomous import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous.checklists import ChecklistsMixin, _want_check_on
from meridianatc.atc.autonomous.phases_ground import PhasesGroundMixin
from meridianatc.atc.autonomous.pushback_helpers import PushbackHelpersMixin
from meridianatc.integrations import gsx
from meridianatc.sim.source import SimConnectSource
from meridianatc.sim.state import AircraftState, engine_vars


def test_want_check_on_handles_max_and_lists():
    assert _want_check_on(5, op="max") is False
    assert _want_check_on(True, op="eq") is True
    assert _want_check_on([1, 16], op="in") is True
    assert _want_check_on(0, op="eq") is False


def test_float_equality_tolerance_accepts_xp_be58_rounding():
    chk = checklist.Check(var="prop_pct", op="eq", value=90.0)
    assert checklist.holds(chk, 89.99999761581421, 90.0) is True
    chk_mix = checklist.Check(var="mixture_pct", op="eq", value=95.0)
    assert checklist.holds(chk_mix, 94.9999988079071, 95.0) is True


def test_engine_vars_maps_engines_running_to_combustion():
    names = list(engine_vars("engines_running"))
    assert names[0] == "engines_running"
    assert names[1] == "eng2_combustion"
    assert names[2] == "eng3_combustion"


def test_checklist_scoping_keeps_xplane_kingair_off_msfs_and_fenix_intact():
    msfs_be9l = [p.name for p in checklist_files._add_ons("Beechcraft C90 GTX King Air", "BE9L", "MSFS 2024")]
    assert "xplane-kingair-c90.json" not in msfs_be9l
    xp_be9l = [p.name for p in checklist_files._add_ons("King Air C90B", "BE9L", "X-Plane 12")]
    assert "xplane-kingair-c90.json" in xp_be9l

    fenix = [p.name for p in checklist_files._add_ons("FenixA320 - Lufthansa", "A320", "simconnect")]
    assert fenix[-1] in ("fenix-a320.json", "fenix_a320.json")

    arrow = [p.name for p in checklist_files._add_ons("Just Flight PA-28R Arrow III", "PA28", "simconnect")]
    assert "pa-28r-turbo-arrow.json" not in arrow


def test_switch_for_fuel_selector_max_transponder_magneto_and_multi_engine():
    class DummyCL(ChecklistsMixin):
        pass

    cl = DummyCL()
    cl.director = Mock()
    cl._ground_brake = Mock(return_value=True)
    cl._gear_allowed = lambda _s: True
    state = AircraftState(source="xplane", engine_count=2, engines_running=True, on_ground=True)

    # fuel_selector with list -> unwraps safely, writes both engines.
    cl._switch_for(state, "fuel_selector", [1, 16], op="in")
    cl.director.write.assert_any_call("FUEL TANK SELECTOR:1", 1.0)
    cl.director.write.assert_any_call("FUEL TANK SELECTOR:2", 1.0)

    # fuel_selector eq 0 -> OFF (0.0), not forced to 1.0.
    cl.director.write.reset_mock()
    cl._switch_for(state, "fuel_selector", 0, op="eq")
    cl.director.write.assert_any_call("FUEL TANK SELECTOR:1", 0.0)

    # op == "max" drives APU / speedbrake to 0.0, never ON or 5.0.
    cl.director.write.reset_mock()
    cl._switch_for(state, "apu_pct", 5, op="max")
    cl.director.write.assert_any_call("APU SWITCH", 0.0)
    cl.director.write.reset_mock()
    cl._switch_for(state, "speedbrake_pct", 5.0, op="max")
    cl.director.write.assert_any_call("SPOILERS HANDLE POSITION", 0.0)

    # transponder_state prefers 4 (ALT) over 3 (ON).
    cl.director.write.reset_mock()
    cl._switch_for(state, "transponder_state", [3, 4], op="in")
    cl.director.write.assert_any_call("TRANSPONDER STATE:1", 4.0)

    # X-Plane magneto uses "IGNITION KEY:{n}" (with space).
    cl.director.write.reset_mock()
    cl._magneto(cl.director, 2, 3, state)
    cl.director.write.assert_called_with("IGNITION KEY:2", 3.0)

    # Multi-engine generator_on writes both :1 and :2.
    cl.director.write.reset_mock()
    cl._switch_for(state, "generator_on", True, op="eq")
    cl.director.write.assert_any_call("GENERAL ENG GENERATOR SWITCH:1", 1.0)
    cl.director.write.assert_any_call("GENERAL ENG GENERATOR SWITCH:2", 1.0)


def test_checklist_ready_does_not_cache_missing_when_book_is_none():
    class DummyCL(ChecklistsMixin):
        pass

    cl = DummyCL()
    cl.state = AutonomousState()
    cl.crew = SimpleNamespace(checklists=SimpleNamespace(book=None, rules="vfr", done=set()))
    assert cl._checklist_ready("before_landing") is False
    assert "before_landing" not in cl.state.checklists_missing


def test_push_failed_latches_error_and_never_enters_taxi_out():
    class DummyGround(PhasesGroundMixin):
        pass

    g = DummyGround()
    g.director = Mock()
    g.brain = SimpleNamespace(ground=None)
    g.session = SimpleNamespace(phase=SimpleNamespace(value="preflight"))
    g.state = AutonomousState(
        phase=AutonomousPhase.PUSHBACK,
        sub="wait",
        sub_entered_at=time.monotonic() - 10.0,
        moved_since_push=True,
        still_since=time.monotonic() - 10.0,
        push_start_lat=41.3,
        push_start_lon=2.09,
        push_distance_m=30.0,
    )
    g._ground_brake = Mock()
    g._sub_age = lambda: 10.0
    g._stand_clear = lambda: (True, "")
    g._emit = Mock()
    g._set_error = Mock()
    g._transition = Mock()
    g._powerout_possible = lambda _s: False
    g._pushback_skippable = lambda: False

    # Extreme speed runaway trips failsafe and calls _set_error instead of TAXI_OUT.
    st = AircraftState(
        source="simconnect", on_ground=True, ground_speed_kt=24.0,
        latitude=41.3005, longitude=2.09, bank_deg=0.0, pitch_deg=0.0,
    )
    g._phase_pushback(st, time.monotonic())
    assert g.state.push_failed is True
    g._set_error.assert_called()
    g._transition.assert_not_called()

    # Subsequent upright stationary tick stays latched in error, NEVER enters
    # TAXI_OUT, and does not count/log the same latched error again every tick.
    st.ground_speed_kt = 0.0
    calls_after_first = g._set_error.call_count
    g._phase_pushback(st, time.monotonic())
    g._transition.assert_not_called()
    assert g._set_error.call_count == calls_after_first


def test_simconnect_pushback_stop_never_toggles_stock_on_top_of_gsx():
    src = SimConnectSource.__new__(SimConnectSource)
    src._connected = True
    src._push_mode = ""
    src._push_sent_at = float("-inf")
    src._send = Mock(return_value=True)
    assert src.pushback_stop() is False
    src._send.assert_not_called()

    src._push_mode = "guided"
    src._send = Mock(return_value=True)
    assert src.pushback_stop() is True
    assert src._send.call_args_list[0].args == (b"TOGGLE_PUSHBACK", 0)


def test_gsx_distinguishes_requested_from_tug_attached_and_ignores_water_drift():
    st_req = gsx.GsxState(available=True, pushback=gsx.REQUESTED)
    assert st_req.being_pushed is True
    assert st_req.tug_attached is False
    st_run = gsx.GsxState(available=True, pushback=gsx.RUNNING)
    assert st_run.tug_attached is True
    st_srv = gsx.GsxState(available=True, refuelling=gsx.REQUESTED)
    assert st_srv.service_active is True
    assert st_srv.being_serviced is False

    water_ac = AircraftState(on_ground=True, surface_type=2, ground_speed_kt=3.0, engines_running=False)
    assert gsx.from_aircraft(water_ac).available is False


def test_pushback_skippable_includes_sf50_and_water_powerout():
    class DummyPB(PushbackHelpersMixin):
        pass

    pb = DummyPB()
    pb._aircraft_class = "business_jet"
    pb.state = AutonomousState(aircraft_type="SF50")
    assert pb._pushback_skippable() is True
    pb.state = AutonomousState(aircraft_type="DHC2")
    pb._on_water = lambda _s: True
    assert pb._powerout_possible(AircraftState(surface_type=2)) is True


def test_unsent_pushback_radio_retry_does_not_spend_an_ask():
    """A busy frequency can refuse the FO's pushback call. Only a call that
    actually went out may count toward the three unanswered asks."""
    from meridianatc.atc.session import Phase

    class DummyGround(PhasesGroundMixin):
        pass

    flight = DummyGround()
    flight.director = Mock()
    flight.brain = SimpleNamespace(ground=None)
    flight.session = SimpleNamespace(phase=Phase.PREFLIGHT)
    now = time.monotonic()
    flight.state = AutonomousState(
        phase=AutonomousPhase.PUSHBACK,
        sub="wait",
        sub_entered_at=now - 45.0,
        push_radio=True,
    )
    flight._stand_clear = lambda: (True, "")
    flight._powerout_possible = lambda _state: False
    flight._ground_brake = Mock()
    flight._ground_confirm_push = Mock(return_value=False)
    flight._fo_say = Mock(return_value=False)
    flight._emit = Mock()
    flight._set_error = Mock()
    flight._transition = Mock()
    flight._sub_age = lambda: now - flight.state.sub_entered_at
    state = AircraftState(
        source="simconnect", on_ground=True, ground_speed_kt=0.0,
        pushback_wait=False, pushback_attached=False,
    )

    flight._phase_pushback(state, now)
    assert flight.state.push_retries == 0

    flight.state.sub_entered_at = now - 45.0
    flight._fo_say.return_value = True
    flight._phase_pushback(state, now)
    assert flight.state.push_retries == 1


def test_com1_standby_respects_source_validation_before_event_fallback():
    from meridianatc.atc.ap import FlightDirector

    sim = SimpleNamespace(set_com=Mock(return_value=False), connected=True)
    fd = FlightDirector(sim)
    fd.send = Mock(return_value=True)
    assert fd.com1_standby(121.5) is False
    fd.send.assert_not_called()

    legacy = SimpleNamespace(
        set_com=Mock(side_effect=TypeError("legacy signature")),
        connected=True,
    )
    fd = FlightDirector(legacy)
    fd.send = Mock(return_value=True)
    assert fd.com1_standby(121.5) is True
    fd.send.assert_called_once_with(b"COM_STBY_RADIO_SET_HZ", 121500000)
