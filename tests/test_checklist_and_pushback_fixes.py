"""Regression tests for checklist following, scoping, and pushback safety fixes."""

from __future__ import annotations

import json
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import checklist, checklist_files
from meridianatc.atc.autonomous import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous._shared import engine_number_from_text
from meridianatc.atc.autonomous.checklists import ChecklistsMixin, _want_check_on
from meridianatc.atc.autonomous.emergencies import AutonomousEmergenciesMixin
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


def test_slow_pushback_overshoot_stops_and_recovers_to_taxi():
    """A slow ground overshoot is a bad push, not a manual-recovery wreck."""
    class DummyGround(PhasesGroundMixin):
        pass

    now = time.monotonic()
    g = DummyGround()
    g.director = Mock()
    g.brain = SimpleNamespace(ground=None)
    g.session = SimpleNamespace(phase=SimpleNamespace(value="preflight"))
    g.state = AutonomousState(
        phase=AutonomousPhase.PUSHBACK,
        sub="wait",
        sub_entered_at=now - 80.0,
        moved_since_push=True,
        push_moved_at=now - 70.0,
        still_since=now,
        push_start_lat=40.36919,
        push_start_lon=-3.77984,
        push_distance_m=25.0,
    )
    g._ground_brake = Mock()
    g._sub_age = lambda: 80.0
    g._stand_clear = lambda: (True, "")
    g._emit = Mock()
    g._set_error = Mock()
    g._transition = Mock()
    g._goto_sub = Mock()
    # About 81 m north of the push start: the LEMD overshoot geometry that
    # used to latch "manual recovery required" even at zero knots.
    st = AircraftState(
        source="xplane", on_ground=True, ground_speed_kt=0.0,
        latitude=40.36919 + (81.0 / 111320.0), longitude=-3.77984,
    )

    g._phase_pushback(st, now)
    assert g.state.push_failed is False
    assert g.state.push_recovery is True
    assert g.state.push_stop_sent is True
    g.director.pushback_stop.assert_called()
    g._set_error.assert_not_called()
    g._transition.assert_not_called()  # still the same tick; wait for a stop

    # Once the stopped push has been stationary for the normal completion
    # dwell, the existing handoff to taxi is allowed to replan from reality.
    g.state.still_since = now - 6.0
    g._phase_pushback(st, now + 1.0)
    g._transition.assert_called_once_with(AutonomousPhase.TAXI_OUT)


def test_fixed_turbine_shutdown_cutoff_waits_for_poh_cooling():
    class DummyCL(ChecklistsMixin):
        pass

    cl = DummyCL()
    cl.director = Mock()
    cl.crew = SimpleNamespace(checklists=SimpleNamespace(running="shutdown"))
    cl.state = AutonomousState(
        turbine_cooldown_at=time.monotonic() - 30.0)
    state = AircraftState(
        source="xplane", type_code="BE9L", engine_type=5, engine_count=2,
        on_ground=True, ground_speed_kt=0.0, throttle_pct=0.0,
        condition_pct=100.0)

    # King Air/PT6 cooling is one minute: thirty seconds is not enough for
    # the condition levers to cut fuel, even though the aeroplane is parked.
    assert cl._fixed_turbine_state(state) is True
    assert cl._fixed_turbine_shutdown_allowed(state) is False
    assert cl._switch_for(state, "condition_pct", 10, op="max") is False
    cl.director.condition.assert_not_called()

    cl.state.turbine_cooldown_at = time.monotonic() - 61.0
    assert cl._fixed_turbine_shutdown_allowed(state) is True
    cl._switch_for(state, "condition_pct", 10, op="max")
    cl.director.condition.assert_called()

    # A hot power lever is independently not a cutoff, even after the clock.
    state.throttle_pct = 70.0
    assert cl._fixed_turbine_shutdown_allowed(state) is False


def test_airliner_shutdown_uses_three_minutes_counting_taxi_time():
    class DummyCL(ChecklistsMixin):
        pass

    cl = DummyCL()
    cl.crew = SimpleNamespace(checklists=SimpleNamespace(running="shutdown"))
    cl.state = AutonomousState(
        turbine_cooldown_at=time.monotonic() - 120.0)
    state = AircraftState(
        source="simconnect", type_code="A320", engine_type=1, engine_count=2,
        on_ground=True, ground_speed_kt=0.0, throttle_pct=0.0)
    assert cl._fixed_turbine_shutdown_cooled(state) is False
    cl.state.turbine_cooldown_at = time.monotonic() - 181.0
    assert cl._fixed_turbine_shutdown_cooled(state) is True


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


def _words_en(value):
    return value if isinstance(value, str) else (value or {}).get("en", "")


@pytest.mark.parametrize(("title", "code", "simulator"), [
    ("", "B58", "xplane"),
    ("", "BE58", "xplane"),
    ("B58 Baron", "B58", "xplane"),
    ("Baron 58", "B58", "xplane"),
])
def test_be58_b58_aliases_select_the_xplane_baron(title, code, simulator):
    names = [p.name for p in checklist_files._add_ons(title, code, simulator)]
    assert "xplane-baron-58.json" in names
    book = checklist_files.load("piston_twin", code, title=title, simulator=simulator)
    assert book.type_code == "BE58"
    assert any("xplane-baron-58.json" in f for f in book.files)
    starting = book.checklists["engine_start"]
    left = [it for it in starting.items
            if _words_en(it.challenge).lower().startswith("left magneto")]
    assert left
    for item in left[:2]:
        assert [c.var for c in item.checks] == ["magneto1_left", "magneto1_right"]


def test_variant_boundaries_and_type_codes_match_without_crossing():
    a320_200 = [p.name for p in checklist_files._add_ons(
        "Airbus A320-200", "A320", "msfs")]
    assert "a320-neo.json" not in a320_200
    a320_neo = [p.name for p in checklist_files._add_ons(
        "Airbus A320neo", "A20N", "msfs")]
    assert "a320-neo.json" in a320_neo
    assert [p.name for p in checklist_files._add_ons("", "A320", "msfs")] == [
        "a320-neo.json"]
    assert "airbus-a310.json" in [p.name for p in checklist_files._add_ons(
        "Airbus A310-300", "A310", "msfs")]
    assert "a220.json" in [p.name for p in checklist_files._add_ons(
        "Synaptic A220-300", "A220", "msfs")]
    assert "inibuilds-a350.json" in [p.name for p in checklist_files._add_ons(
        "iniBuilds A350-900", "A359", "msfs")]
    assert "xplane-cessna-172.json" in [
        p.name for p in checklist_files._add_ons("", "C172", "xplane")]
    assert "cabri-g2.json" in [
        p.name for p in checklist_files._add_ons("", "G2CA", "simconnect")]
    assert "xplane-kingair-c90.json" in [
        p.name for p in checklist_files._add_ons("", "BE9L", "xplane")]


def test_xplane_engine_and_fuel_selector_checks_use_correct_engines():
    cirrus = checklist_files.load("piston_single", "SR22",
                                  title="Cirrus SR22", simulator="xplane")
    starting = cirrus.checklists["before_start"].items
    fuel = next(it for it in starting if _words_en(it.challenge).lower() == "fuel selector")
    assert fuel.checks[0].value == [2, 3]
    after = cirrus.checklists["after_start"].items
    alternator = next(it for it in after
                      if "Alternator" in _words_en(it.challenge))
    assert [c.var for c in alternator.checks] == ["alternator_on"]

    rv10 = checklist_files.load("piston_single", "RV10",
                                title="Van's RV-10", simulator="xplane")
    fuel = next(it for it in rv10.checklists["before_start"].items
                if _words_en(it.challenge).lower() == "fuel selector")
    assert fuel.checks[0].value == [2, 3]

    c172 = checklist_files.load("piston_single", "C172",
                                title="Cessna 172 Skyhawk", simulator="xplane")
    fuel = next(it for it in c172.checklists["before_takeoff"].items
                if _words_en(it.challenge).lower() == "fuel selector valve")
    assert fuel.checks[0].value == [1]

    baron = checklist_files.load("piston_twin", "B58",
                                 title="Beechcraft Baron 58", simulator="xplane")
    runup = baron.checklists["before_takeoff"].items
    left = next(it for it in runup
                if _words_en(it.challenge) ==
                "Left magneto switch, right then left")
    assert [c.var for c in left.checks] == ["magneto1_left", "magneto1_right"]

    kingair = checklist_files.load("turboprop_twin", "BE9L",
                                   title="King Air C90B", simulator="xplane")
    right_cond = next(it for it in kingair.checklists["engine_start"].items
                      if _words_en(it.challenge) == "Right Condition Lever")
    assert [c.var for c in right_cond.checks] == ["eng2_condition_pct"]
    challenges = [_words_en(it.challenge).lower()
                  for it in kingair.checklists["engine_start"].items]
    assert not any(ch.startswith("at twelve percent turbine rpm")
                   for ch in challenges)


def test_rotorcraft_and_turbine_emergency_procedures_are_type_correct():
    heli = checklist_files.load("helicopter", own=Path("__no_such_folder__"))
    eng_text = " ".join(_words_en(it.challenge) + " " + _words_en(it.response)
                        for it in heli.checklists["emergency_engine"].items)
    assert "Autorotation" in eng_text
    assert "Carburetor" not in eng_text and "Magnetos" not in eng_text
    fire_text = " ".join(_words_en(it.challenge)
                         for it in heli.checklists["emergency_fire"].items)
    assert "extinguisher" in fire_text.lower()
    assert "mixture" not in fire_text.lower()
    assert "confined_area" in heli.checklists
    auto = next(it for it in heli.checklists["after_start"].items
                if _words_en(it.challenge) == "Governor")
    assert [c.var for c in auto.checks] == ["rotor_governor_on"]
    anti_ice = next(it for it in heli.checklists["before_takeoff"].items
                    if _words_en(it.challenge) == "Anti-ice and pitot heat")
    assert anti_ice.checks == ()

    lift = checklist_files.load("powered_lift",
                                own=Path("__no_such_folder__"))
    lift_text = " ".join(_words_en(it.challenge) + " " + _words_en(it.response)
                         for it in lift.checklists["emergency_engine"].items)
    assert "gliding" in lift_text.lower()
    assert "mixture" not in lift_text.lower()
    assert "propellers" not in lift_text.lower()

    tprop = checklist_files.load("turboprop_single",
                                 own=Path("__no_such_folder__"))
    tp_text = " ".join(_words_en(it.challenge)
                       for it in tprop.checklists["emergency_engine"].items)
    assert "Condition lever" in tp_text
    assert "Carburetor" not in tp_text and "Magnetos" not in tp_text

    twin = checklist_files.load("piston_twin",
                                own=Path("__no_such_folder__"))
    twin_fire = " ".join(_words_en(it.challenge)
                         for it in twin.checklists["emergency_fire"].items)
    assert "thrust lever" not in twin_fire.lower()
    assert "Mixture" in twin_fire


def test_rotorcraft_poh_cards_have_cooldown_governor_and_autorotation():
    for name in ("bell-407-poh", "h125-poh", "ec135-poh",
                 "bell-uh-1h-poh", "robinson-r66"):
        data = json.loads((checklist_files.TYPES / f"{name}.json")
                          .read_text(encoding="utf-8"))
        after = data["checklists"]["after_start"]["items"]
        checks = []
        for item in after:
            raw = item.get("check")
            checks.extend(raw if isinstance(raw, list) else [raw])
        assert any(isinstance(c, dict) and c.get("var") == "rotor_governor_on"
                   for c in checks), name
        shutdown = data["checklists"]["shutdown"]["items"]
        cool = [it for it in shutdown
                if "cool" in str(it.get("challenge")).lower()
                or "idle" in str(it.get("challenge")).lower()]
        assert cool, name
        assert any(isinstance(it.get("check"), dict)
                   and it["check"].get("var") == "engines_running"
                   for it in cool), name
        assert "emergency_engine" in data["checklists"], name

    r22 = json.loads((checklist_files.TYPES / "xplane-robinson-r22.json")
                     .read_text(encoding="utf-8"))
    airspeed = next(it for it in r22["checklists"]["emergency_engine"]["items"]
                    if it["challenge"] == "Airspeed")
    assert "sixty-five" in airspeed["response"]


def test_poh_cards_sort_after_plain_type_markers():
    bell = [p.name for p in checklist_files._add_ons(
        "Bell 407", "B407", "msfs")]
    assert bell.index("bell-407.json") < bell.index("bell-407-poh.json")
    h125 = [p.name for p in checklist_files._add_ons(
        "Airbus H125", "AS50", "simconnect")]
    assert h125.index("h125.json") < h125.index("h125-poh.json")
    ec135 = [p.name for p in checklist_files._add_ons(
        "EC135 T1", "EC35", "simconnect")]
    assert ec135.index("ec135-t1.json") < ec135.index("ec135-poh.json")
    huey = [p.name for p in checklist_files._add_ons(
        "Bell UH-1H Huey", "UH1", "simconnect")]
    assert huey.index("bell-uh-1h-huey.json") < huey.index(
        "bell-uh-1h-poh.json")


def test_validation_rejects_blank_words_and_malformed_in_checks():
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "bad.json"
        path.write_text(json.dumps({
            "no_check": ["parking_brake", "not_a_real_variable"],
            "checklists": {"before_start": {"items": [
                {"challenge": "   ", "response": "check"},
                {"challenge": "Bad", "response": "check",
                 "check": {"var": "parking_brake", "op": "in", "value": []}},
            ]}},
        }), encoding="utf-8")
        book = checklist_files._merge("piston_single", "", [path])
    assert any("English fallback" in problem for problem in book.problems)
    assert any("nonempty list" in problem for problem in book.problems)
    assert any("no_check names unknown variables" in problem
               for problem in book.problems)
    items = book.checklists["before_start"].items
    assert len(items) == 1 and items[0].checks == ()


def test_holds_handles_numeric_transponder_codes_and_in_guard():
    check = checklist.Check(var="transponder_code", op="eq", value="1200")
    assert checklist.holds(check, 1200.0, "1200")
    in_check = checklist.Check(var="flaps_index", op="in", value=[1])
    assert checklist.holds(in_check, 1, 1) is False


def test_reference_unresolved_accepts_in_operator_lists():
    item = SimpleNamespace(checks=(
        checklist.Check(var="flaps_index", op="in", value=[0, 1]),
    ))
    runner = SimpleNamespace(_expected=lambda check: [0, 1])
    assert ChecklistsMixin._reference_unresolved(runner, item) is False

    referenced = SimpleNamespace(checks=(
        checklist.Check(var="autopilot_altitude_ft", op="in", value=["$altitude"]),
    ))
    unresolved = SimpleNamespace(_expected=lambda check: None)
    assert ChecklistsMixin._reference_unresolved(unresolved, referenced) is True

    squawked = SimpleNamespace(checks=(
        checklist.Check(var="transponder_code", op="eq", value="$squawk"),
    ))
    assert ChecklistsMixin._reference_unresolved(unresolved, squawked) is True

    frequency = SimpleNamespace(checks=(
        checklist.Check(var="com1_standby", op="eq", value="$frequency"),
    ))
    assert ChecklistsMixin._reference_unresolved(unresolved, frequency) is False


def test_storm_converter_cleans_responses_and_detects_digits():
    from tools import convert_storm_checklists as conv

    assert "value" in conv._accepts("verification", "1200")
    assert conv._response(None, "Check current conditions and forecast.") == "check"
    assert conv._response(None, "Verify magnetos switch is OFF.") == "off"
    assert conv._response("NAV", "") == "nav"


def test_pushback_wait_entry_clears_engine_start_creep_memory():
    """Creep during engine start is not evidence that the tug has pushed."""
    from meridianatc.atc.autonomous.plumbing import PlumbingMixin

    class DummyPlumbing(PlumbingMixin):
        pass

    p = DummyPlumbing()
    p.state = AutonomousState(
        phase=AutonomousPhase.PUSHBACK,
        moved_since_push=True,
        still_since=time.monotonic() - 3.0,
        push_moved_at=time.monotonic() - 4.0,
        push_prev_lat=40.0,
        push_prev_lon=-3.0,
        push_prev_at=time.monotonic() - 1.0,
    )
    p._apply_sub_resets("wait")
    assert p.state.moved_since_push is False
    assert p.state.still_since == 0.0
    assert p.state.push_moved_at == 0.0
    assert p.state.push_prev_lat is None
    assert p.state.push_prev_lon is None
    assert p.state.push_prev_at == 0.0


def test_rotorcraft_shutdown_sequence_and_cutoff_interlock():
    """POH order: electrical load off, engine cut, rotor brake only afterward."""
    path = Path("meridianatc/atc/checklists/helicopter.json")
    card = json.loads(path.read_text())["checklists"]["shutdown"]["items"]
    names = [
        x["challenge"].get("en") if isinstance(x["challenge"], dict) else x["challenge"]
        for x in card
    ]
    assert names.index("Avionics master") < names.index("Engine")
    assert names.index("Engine") < names.index("Rotor brake")

    class DummyCL(ChecklistsMixin):
        pass

    cl = DummyCL()
    cl.crew = SimpleNamespace(checklists=SimpleNamespace(running="shutdown"))
    cl.state = AutonomousState(shutdown_at=time.monotonic())
    state = SimpleNamespace(
        source="simconnect", type_code="H160", title="Bell 407",
        rotor_rpm_pct=100.0, rotor_brake_active=False,
        rotor_clutch_active=True, collective_position=0.0,
        unavailable=(), shutdown_at=cl.state.shutdown_at,
    )
    assert cl._is_rotorcraft_state(state) is True
    assert cl._rotor_shutdown_allowed(state) is False
    cl.state.shutdown_at = time.monotonic() - 121.0
    state.shutdown_at = cl.state.shutdown_at
    assert cl._rotor_shutdown_allowed(state) is True


def test_business_jet_shutdown_checks_combustion_not_idle_throttle():
    card = json.loads(
        Path("meridianatc/atc/checklists/business_jet.json").read_text()
    )["checklists"]["shutdown"]["items"]
    engine_item = next(
        x for x in card
        if (x["challenge"].get("en") if isinstance(x["challenge"], dict) else x["challenge"])
        == "Engines / thrust levers"
    )
    assert engine_item["check"] == {
        "var": "engines_running", "op": "eq", "value": False,
    }


def test_msfs_pack_statuses_are_requested_and_apu_uses_key_events():
    names = [entry[0] for entry in SimConnectSource.REQUESTS]
    assert "PNEUMATICS_PACK_STATUS:1" in names
    assert "PNEUMATICS_PACK_STATUS:2" in names

    src = SimConnectSource.__new__(SimConnectSource)
    src._state = AircraftState(source="simconnect", apu_gen_on=False)
    src._switch_pending = lambda: {}
    src._live_switch_value = lambda _name: False
    src._send = Mock(return_value=True)
    assert src._set_via_key_event("APU GENERATOR SWITCH", 1.0) is True
    src._send.assert_called_with(b"APU_GENERATOR_SWITCH_TOGGLE", 0)

    src._send.reset_mock()
    assert src._set_via_key_event("TURB ENG IGNITION SWITCH:2", 1.0) is True
    src._send.assert_called_with(b"TURBINE_IGNITION_SWITCH_SET2", 1)


def test_msfs_thrust_vector_is_read_and_written_as_tilt_axis():
    names = [entry[0] for entry in SimConnectSource.REQUESTS]
    assert "ENG_TILT_PITCH_PERCENT_EX1:1" in names
    assert "ENG_TILT_PITCH_PERCENT_EX1:index" in SimConnectSource.OUR_VARIABLES

    calls = []
    event = SimpleNamespace(value=42)

    def transmit(*args):
        calls.append(args)
        return 0

    src = SimConnectSource.__new__(SimConnectSource)
    src._state = AircraftState(source="simconnect")
    src._state_lock = None
    src._dead_events = set()
    src._events = {}
    src._event = Mock(return_value=event)
    src._sim = SimpleNamespace(
        hSimConnect=7,
        dll=SimpleNamespace(TransmitClientEvent_EX1=transmit))
    assert src._set_via_key_event("THRUST VECTOR RATIO", 0.9) is True
    assert calls == [(7, 0, 42, 1, 0x10, 0, int(round(0.9 * 16383.0)), 0, 0, 0)]


def test_msfs_pack_commands_use_indexed_modular_pneumatics_event():
    calls = []
    event = SimpleNamespace(value=43)

    def transmit(*args):
        calls.append(args)
        return 0

    src = SimConnectSource.__new__(SimConnectSource)
    src._state_lock = None
    src._dead_events = set()
    src._events = {}
    src._event = Mock(return_value=event)
    src._sim = SimpleNamespace(
        hSimConnect=7,
        dll=SimpleNamespace(TransmitClientEvent_EX1=transmit))
    assert src._send(b"PACK_LEFT_SET", 1) is True
    assert src._send(b"PACK_RIGHT_SET", 0) is True
    assert calls == [
        (7, 0, 43, 1, 0x10, 1, 1, 0, 0, 0),
        (7, 0, 43, 1, 0x10, 2, 0, 0, 0, 0),
    ]


def test_alt_transponder_response_is_never_satisfied_by_mode_on():
    problems = []
    item = checklist_files._item({
        "challenge": "Transponder",
        "response": "ALT",
        "check": {"var": "transponder_state", "op": "in", "value": [3, 4]},
    }, "test", problems)
    assert not problems
    assert item.checks[0].op == "eq"
    assert item.checks[0].value == 4


def test_manual_items_are_explicitly_separate_from_verified_switch_items():
    problems = []
    manual = checklist_files._item({
        "challenge": "Takeoff briefing", "response": "complete",
    }, "test", problems)
    verified = checklist_files._item({
        "challenge": "Battery", "response": "on",
        "check": {"var": "battery_master", "op": "eq", "value": True},
    }, "test", problems)
    assert manual.execution == "manual"
    assert verified.execution == "verified"
    assert not manual.checks
    assert verified.checks


def test_reference_engine_start_sequences_are_not_before_start_circular_gates():
    baron = checklist_files.load("piston_twin", "B58",
                                 title="Beechcraft Baron 58", simulator="xplane")
    before_text = " ".join(_words_en(it.challenge)
                           for it in baron.checklists["before_start"].items)
    start_text = " ".join(_words_en(it.challenge)
                          for it in baron.checklists["engine_start"].items)
    assert "magneto" not in before_text.lower()
    assert "magneto" in start_text.lower()

    kingair = checklist_files.load("turboprop_twin", "BE9L",
                                   title="King Air C90B", simulator="xplane")
    before_text = " ".join(_words_en(it.challenge)
                           for it in kingair.checklists["before_start"].items)
    start_text = " ".join(
        _words_en(it.challenge) + " " + _words_en(it.response)
        for it in kingair.checklists["engine_start"].items)
    assert "twelve percent turbine" not in before_text.lower()
    assert "12% turbine rpm" in start_text.lower()


def test_kingair_all_switches_off_retracts_inspection_light_test():
    kingair = checklist_files.load("turboprop_twin", "BE9L",
                                   title="King Air C90B", simulator="xplane")
    item = next(it for it in kingair.checklists["before_start"].items
                if _words_en(it.challenge) == "All Switches")
    expected = {("landing_light", False), ("taxi_light", False),
                ("strobe_light", False)}
    assert item.execution == "verified"
    assert {(check.var, check.value) for check in item.checks} == expected
    assert {(check.var, check.value) for check in item.actions} == expected


def test_challenger_650_has_a_type_card_and_zibo_matches_zibo_titles():
    assert "xplane-challenger-650.json" in [
        p.name for p in checklist_files._add_ons("Challenger 650", "CL60", "xplane")]
    zibo = [p.name for p in checklist_files._add_ons(
        "Boeing 737-800 (Zibo Mod)", "B738", "xplane")]
    assert "xplane-zibo-738.json" in zibo
    assert zibo[-1] == "xplane-zibo-738.json"


def test_compound_alt_and_alt_off_transponder_responses_are_distinct():
    problems = []
    alt = checklist_files._item({
        "challenge": "Altimeter and transponder", "response": "set / ALT",
        "check": {"var": "transponder_state", "op": "in", "value": [3, 4]},
    }, "test", problems)
    alt_off = checklist_files._item({
        "challenge": "Transponder", "response": "ALT OFF",
        "check": {"var": "transponder_state", "op": "in", "value": [3, 4]},
    }, "test", problems)
    assert alt.checks[0].value == 4
    assert alt_off.checks[0].value == 3


def test_engine_tagged_check_verifies_only_that_engine_strictly():
    runner = checklist.ChecklistRunner(lambda text: None, clock=lambda: 0.0)
    runner.strict_verification = True
    runner._state = SimpleNamespace(
        mixture_pct=100.0, eng2_mixture_pct=0.0, engine_count=2,
        unavailable=())
    item = checklist_files.Item(
        challenge={"en": "Left mixture"}, response={"en": "rich"},
        checks=(checklist_files.Check("mixture_pct", "min", 95,
                                      engine=1),))
    verdict, _actual, _expected, _fresh, _check = runner._verify(
        item, SimpleNamespace(value=None))
    assert verdict is True


def test_engine_start_line_sync_distinguishes_direction_side_and_position():
    class H(PushbackHelpersMixin):
        pass

    book = checklist_files.load("turboprop_twin", "BE9L",
                                title="King Air C90B", simulator="xplane")
    card = book.checklists["engine_start"]

    def waits(index, words, positive, engine=2):
        item = card.items[index]
        run = SimpleNamespace(index=index)
        runner = SimpleNamespace(
            running="engine_start", rules="vfr", _run=run,
            book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
            pending=lambda: (item, "waiting"))
        h = H()
        h.crew = SimpleNamespace(checklists=runner)
        h._checklist_active = "engine_start"
        return h._engine_start_waits_for_line(
            *words, engine=engine, positive=positive)

    ignition = ("ignition", "starter", "start switch")
    cranking = ("starter", "start switch", "engine start")
    fuel = ("condition lever", "fuel control", "fuel lever")
    # Before the right start-switch line the procedure waits; the auto-
    # ignition arming line alone does not engage the starter.
    assert waits(0, cranking, True) is False
    assert waits(1, cranking, True) is False
    assert waits(2, cranking, True) is True
    assert waits(2, ignition, True) is True
    # At the right condition line fuel may be introduced when N1 reaches 12%.
    assert waits(3, fuel, True) is True
    # A retry after that line is not deadlocked by the earlier ON lines or the
    # later OFF line, and the opposite engine's lines do not count.
    assert waits(3, ignition, True) is True
    # Before the right starter-cut line the cutoff waits; on the line it cuts.
    assert waits(3, ignition, False) is False
    assert waits(7, ignition, False) is True


def test_xplane_c90_auto_ignition_arm_is_not_misverified_as_the_start_switch():
    kingair = checklist_files.load("turboprop_twin", "BE9L",
                                   title="King Air C90B", simulator="xplane")
    arms = [it for it in kingair.checklists["engine_start"].items
            if "auto ignition arm" in _words_en(it.challenge).lower()]
    assert len(arms) == 2
    assert all(not it.checks and it.execution == "manual" for it in arms)


def test_turboprop_start_sequence_waits_for_start_switch_then_condition_line():
    class H(PushbackHelpersMixin, ChecklistsMixin):
        pass

    book = checklist_files.load("turboprop_twin", "BE9L",
                                title="King Air C90B", simulator="xplane")
    card = book.checklists["engine_start"]
    h = H()
    h.director = Mock()
    h.director.write.return_value = True
    h.director.starter.return_value = True
    h.state = AutonomousState()
    h._engine_start_procedure = None
    state = SimpleNamespace(
        engines_running=False, eng2_combustion=False,
        eng2_n1_pct=0.0, eng2_n2_pct=0.0, eng2_rpm=0.0,
        type_code="BE9L", title="King Air C90B")

    def line(index):
        item = card.items[index]
        run = SimpleNamespace(index=index)
        h.crew = SimpleNamespace(checklists=SimpleNamespace(
            running="engine_start", rules="vfr", _run=run,
            book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
            pending=lambda: (item, "waiting")))
        h._checklist_active = "engine_start"

    line(1)  # Auto ignition arm is not yet the cranking line.
    assert h._start_turboprop_procedural(state, 2)
    proc = h._engine_start_procedure
    proc["at"] -= 2.0
    assert h._start_turboprop_procedural(state, 2)
    assert proc["stage"] == "prepare"

    line(2)  # Right ignition/engine-start switch arms cranking.
    assert h._start_turboprop_procedural(state, 2)
    assert proc["stage"] == "crank"

    line(3)  # At the condition-lever line, 12% N1 introduces fuel.
    state.eng2_n1_pct = 13.0
    proc["at"] -= 2.0
    assert h._start_turboprop_procedural(state, 2)
    assert proc["stage"] == "lightoff"
    h.director.write.assert_any_call(
        "TURB ENG CONDITION LEVER POSITION:2", 1.0, unit="Enum")


def test_turboprop_lightoff_does_not_abandon_the_active_engine_before_cutoff():
    class H(PushbackHelpersMixin, ChecklistsMixin):
        pass

    book = checklist_files.load("turboprop_twin", "BE9L",
                                title="King Air C90B", simulator="xplane")
    card = book.checklists["engine_start"]
    h = H()
    h.director = Mock()
    h.director.write.return_value = True
    h.director.starter.return_value = True
    state = SimpleNamespace(
        engines_running=False, eng2_combustion=True,
        eng2_n1_pct=41.0, eng2_n2_pct=20.0, eng2_rpm=0.0,
        type_code="BE9L", title="King Air C90B")
    item = card.items[3]  # cutoff line still ahead: the procedure must not finish
    run = SimpleNamespace(index=3)
    h.crew = SimpleNamespace(checklists=SimpleNamespace(
        running="engine_start", rules="vfr", _run=run,
        book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
        pending=lambda: (item, "waiting")))
    h._checklist_active = "engine_start"
    h._engine_start_procedure = {
        "kind": "turboprop", "engine": 2, "stage": "lightoff",
        "at": time.monotonic(), "attempt": 0, "failed": False,
    }

    assert h._start_turboprop_procedural(state, 2)
    proc = h._engine_start_procedure
    assert proc is not None
    assert proc["engine"] == 2
    assert proc["stage"] == "stabilize"


def test_all_engines_lit_does_not_clear_the_active_turboprop_cutoff():
    class H(PushbackHelpersMixin, AutonomousEmergenciesMixin, ChecklistsMixin):
        pass

    h = H()
    h.state = AutonomousState()
    h.director = Mock()
    h.director.write.return_value = True
    h.director.starter.return_value = True
    h._aircraft_class = "turboprop_twin"
    h._engine_start_procedure = {
        "kind": "turboprop", "engine": 1, "stage": "stabilize",
        "at": time.monotonic() - 5.0, "attempt": 0, "failed": False,
    }
    state = SimpleNamespace(
        engines_running=True, eng2_combustion=True, engine_count=2,
        eng_n1_pct=55.0, eng2_n1_pct=52.0,
        eng_n2_pct=0.0, eng2_n2_pct=0.0,
        eng_rpm=0.0, eng2_rpm=0.0,
        type_code="BE9L", title="King Air C90B", source="xplane")

    h._start_engines(state)

    h.director.starter.assert_called_once_with(False, 1)
    h.director.write.assert_any_call(
        "TURB ENG IGNITION SWITCH:1", 0.0, unit=None)
    assert h._engine_start_procedure is None


def test_pushback_keeps_ticking_an_active_typed_start_after_lightoff():
    class H(PhasesGroundMixin, AutonomousEmergenciesMixin):
        pass

    h = H()
    h.director = Mock()
    h.brain = SimpleNamespace(ground=None)
    h.session = SimpleNamespace(phase=SimpleNamespace(value="preflight"))
    h.state = AutonomousState(
        phase=AutonomousPhase.PUSHBACK, sub="engines",
        engines_started_at=time.monotonic())
    h._engine_start_procedure = {
        "kind": "turboprop", "engine": 1, "stage": "stabilize",
        "at": time.monotonic(), "attempt": 0, "failed": False,
    }
    h._stand_clear = lambda: (True, "")
    h._checklists_ready = Mock(return_value=True)
    h._checklist_ready = Mock(return_value=False)
    h._run_checklist_for_phase = Mock()
    h._ground_brake = Mock()
    h._start_engines = Mock()
    h._goto_sub = Mock()
    state = AircraftState(
        source="xplane", on_ground=True, engine_count=2,
        engines_running=True, eng2_combustion=True)

    h._phase_pushback(state, time.monotonic())

    h._start_engines.assert_called_once_with(state)
    h._goto_sub.assert_not_called()


def test_engine_start_line_sync_distinguishes_quad_engine_numbers():
    class H(PushbackHelpersMixin):
        pass

    card = checklist_files.Checklist("engine_start", {"en": "engine start"}, (
        checklist_files.Item({"en": "Engine 3 Start Switch"}, {"en": "start"}),
        checklist_files.Item({"en": "Engine 4 Start Switch"}, {"en": "start"}),
    ))

    def waits(index, engine):
        item = card.items[index]
        run = SimpleNamespace(index=index)
        runner = SimpleNamespace(
            running="engine_start", rules="vfr", _run=run,
            book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
            pending=lambda: (item, "waiting"))
        h = H()
        h.crew = SimpleNamespace(checklists=runner)
        h._checklist_active = "engine_start"
        return h._engine_start_waits_for_line(
            "start switch", engine=engine, positive=True)

    assert waits(0, 3) is True
    assert waits(0, 4) is False
    assert waits(1, 4) is True


def test_transitory_start_lines_are_activation_not_cutoff_and_monitors_are_not():
    def future_blocks(challenge, response, positive=True):
        class H(PushbackHelpersMixin):
            pass

        dummy = checklist_files.Item({"en": "Prestart"}, {"en": "set"})
        item = checklist_files.Item({"en": challenge}, {"en": response})
        card = checklist_files.Checklist(
            "engine_start", {"en": "engine start"}, (dummy, item))
        run = SimpleNamespace(index=0)
        runner = SimpleNamespace(
            running="engine_start", rules="vfr", _run=run,
            book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
            pending=lambda: (dummy, "waiting"))
        h = H()
        h.crew = SimpleNamespace(checklists=runner)
        h._checklist_active = "engine_start"
        return not h._engine_start_waits_for_line(
            "engine start", "starter", "start switch",
            engine=None, positive=positive)

    assert future_blocks("STARTER", "on - 2 sec then off", positive=True)
    assert not future_blocks("STARTER", "on - 2 sec then off", positive=False)
    assert future_blocks("Second Engine", "repeat the start sequence", positive=True)
    assert not future_blocks("Engine Start Bleed Source", "determine", positive=True)
    assert not future_blocks("Engine 2 start sequence", "monitor", positive=True)
    assert future_blocks("START Switch", "off", positive=False)
    assert not future_blocks("STARTER MASTER Switch", "off", positive=False)


def test_spool_percent_monitors_are_not_fuel_introduction_lines():
    class H(PushbackHelpersMixin):
        pass

    book = checklist_files.load(
        "turboprop_single", "TBM8", title="Black Square TBM 850",
        simulator="msfs")
    card = book.checklists["engine_start"]

    def waits(index):
        item = card.items[index]
        run = SimpleNamespace(index=index)
        runner = SimpleNamespace(
            running="engine_start", rules="vfr", _run=run,
            book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
            pending=lambda: (item, "waiting"))
        h = H()
        h.crew = SimpleNamespace(checklists=runner)
        h._checklist_active = "engine_start"
        return h._engine_start_waits_for_line(
            "condition lever", "fuel control", "fuel lever", "fuel flow",
            "throttle_fuel", engine=1, positive=True)

    # The 13% gas-generator monitor only reports motoring speed. Fuel is
    # introduced one line later, when the condition lever goes to low idle.
    assert waits(13) is False
    assert waits(14) is True


def test_card_threshold_reader_uses_written_combined_cutoff_percentages():
    class H(ChecklistsMixin, PushbackHelpersMixin):
        pass

    item = checklist_files.Item(
        {"en": "Engine 1 Fuel Flow, Ignition and Cutout"},
        {"en": "fuel flow and ignition at twenty percent n-two, cutout at fifty-one percent"})
    card = checklist_files.Checklist("engine_start", {"en": "engine start"}, (item,))
    h = H()
    h.crew = SimpleNamespace(checklists=SimpleNamespace(
        rules="vfr",
        book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card})))
    assert h._engine_start_card_threshold(1, positive=True) == 20.0
    assert h._engine_start_card_threshold(1, positive=False) == 51.0


def test_quad_and_explicit_engine_checks_keep_their_numbered_slots():
    b747 = checklist_files.load("airliner", "B748", title="Boeing 747-8i", simulator="msfs")
    items = b747.checklists["engine_start"].items
    start4 = next(it for it in items if "Engine 4" in _words_en(it.challenge)
                  and "Start Switch" in _words_en(it.challenge))
    start3 = next(it for it in items if "Engine 3" in _words_en(it.challenge)
                  and "Start Switch" in _words_en(it.challenge))
    assert start4.checks[0].var == "eng4_ignition_on"
    assert start4.checks[0].engine == 4
    assert start3.checks[0].var == "eng3_ignition_on"
    assert start3.checks[0].engine == 3


def test_condensed_first_engine_cards_scope_start_controls_to_the_engine_being_started():
    zibo = checklist_files.load("airliner", "B738", title="Zibo 737-800", simulator="xplane")
    items = zibo.checklists["engine_start"].items
    lever = next(it for it in items if "Engine Start Lever" in _words_en(it.challenge))
    cutoff = next(it for it in items if "off at 56% n2" in str(it.response).lower())
    assert lever.checks[0].engine == 1
    assert cutoff.checks[0].engine == 1


def test_a220_motoring_time_and_combined_thresholds_are_read_from_the_card():
    class H(ChecklistsMixin, PushbackHelpersMixin):
        pass

    book = checklist_files.load("airliner", "A220", title="Synaptic Airbus A220-300", simulator="msfs")
    card = book.checklists["engine_start"]
    h = H()
    h.crew = SimpleNamespace(checklists=SimpleNamespace(
        rules="vfr",
        book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card})))
    assert h._engine_start_motoring_requirement(1) == (12.0, 45.0)
    assert h._engine_start_motoring_requirement(2) == (12.0, 45.0)
    assert h._engine_start_card_threshold(1, positive=True) == 18.0
    assert h._engine_start_card_threshold(1, positive=False) == 51.0
    assert h._engine_start_card_threshold(2, positive=True) == 18.0
    assert h._engine_start_card_threshold(2, positive=False) == 51.0


def test_spool_percentages_are_not_engine_numbers_and_adjacent_cutoff_rows_inherit_them():
    assert engine_number_from_text("gas generator 13% or maximum") is None
    assert engine_number_from_text("generator 13% on") is None
    assert engine_number_from_text("Generator 1 & 2 on") is None

    class H(ChecklistsMixin, PushbackHelpersMixin):
        pass

    book = checklist_files.load(
        "turboprop_single", "KODI", title="SWS Kodiak 100", simulator="msfs")
    card = book.checklists["engine_start"]
    h = H()
    h.crew = SimpleNamespace(checklists=SimpleNamespace(
        rules="vfr",
        book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card})))
    assert h._engine_start_card_threshold(1, positive=True) == 14.0
    assert h._engine_start_card_threshold(1, positive=False) == 52.0


def test_zero_fuel_flow_priming_line_does_not_count_as_fuel_introduction():
    class H(ChecklistsMixin, PushbackHelpersMixin):
        pass

    book = checklist_files.load(
        "turboprop_single", "KODI", title="SWS Kodiak 100", simulator="msfs")
    card = book.checklists["engine_start"]

    def waits(index):
        item = card.items[index]
        run = SimpleNamespace(index=index)
        runner = SimpleNamespace(
            running="engine_start", rules="vfr", _run=run,
            book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
            pending=lambda: (item, "waiting"))
        h = H()
        h.crew = SimpleNamespace(checklists=runner)
        h._checklist_active = "engine_start"
        return h._engine_start_waits_for_line(
            "condition lever", "fuel control", "fuel lever", "fuel flow",
            "throttle_fuel", engine=1, positive=True)

    assert waits(8) is False
    assert waits(11) is True


def test_turboprop_start_does_not_finish_before_the_starter_cut_line():
    class H(PushbackHelpersMixin, ChecklistsMixin):
        pass

    book = checklist_files.load("turboprop_twin", "BE9L",
                                title="King Air C90B", simulator="xplane")
    card = book.checklists["engine_start"]
    h = H()
    h.director = Mock()
    h.director.write.return_value = True
    h.director.starter.return_value = True
    state = SimpleNamespace(
        engines_running=False, eng2_combustion=False,
        eng2_n1_pct=51.0, eng2_n2_pct=51.0, eng2_rpm=0.0,
        type_code="BE9L", title="King Air C90B")

    def line(index):
        item = card.items[index]
        run = SimpleNamespace(index=index)
        h.crew = SimpleNamespace(checklists=SimpleNamespace(
            running="engine_start", rules="vfr", _run=run,
            book=SimpleNamespace(for_rules=lambda rules: {"engine_start": card}),
            pending=lambda: (item, "waiting")))
        h._checklist_active = "engine_start"

    h._engine_start_procedure = {
        "kind": "turboprop", "engine": 2, "stage": "stabilize",
        "at": time.monotonic() - 5.0    }
    line(3)  # The right cutoff line is still ahead at index seven.
    assert h._start_turboprop_procedural(state, 2)
    assert h._engine_start_procedure is not None

    line(7)  # Right ignition/start switch off at the published 51% N1.
    assert h._start_turboprop_procedural(state, 2)
    assert h._engine_start_procedure is None
    h.director.starter.assert_any_call(False, 2)
    h.director.write.assert_any_call("TURB ENG IGNITION SWITCH:2", 0.0, unit=None)


def test_airbus_a330_apu_master_rows_check_the_apu_not_the_battery():
    import json
    from pathlib import Path

    data = json.loads((Path("meridianatc/atc/checklists/types/airbus-a330.json")).read_text())
    rows = [item for card in data["checklists"].values()
            for item in card.get("items", ())
            if item.get("challenge") == "APU Master Switch"]
    assert rows
    assert {row["check"]["var"] for row in rows} == {"apu_on"}


def test_c208_engine_start_does_not_run_the_external_power_alternative():
    import json
    from pathlib import Path

    data = json.loads((Path(
        "meridianatc/atc/checklists/types/cessna-208-caravan.json")).read_text())
    rows = data["checklists"]["engine_start"]["items"]
    assert rows
    assert not any(row.get("challenge") == "Auxiliary Power Unit"
                   for row in rows)
    assert not any(row.get("challenge") == "Battery Switch"
                   and row.get("response") == "off" for row in rows)


def test_c400_dual_alternator_row_does_not_invent_a_second_engine():
    import json
    from pathlib import Path

    data = json.loads((Path(
        "meridianatc/atc/checklists/types/cessna-400-corvalis-tt.json")).read_text())
    rows = [item for card in data["checklists"].values()
            for item in card.get("items", ())
            if item.get("challenge") == "Left and Right Alternator Switches"]
    assert rows
    assert {row["check"]["var"] for row in rows} == {"alternator_on"}
    assert all("engine" not in row["check"] for row in rows)
