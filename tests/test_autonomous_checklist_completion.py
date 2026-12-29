"""Completion means the checklist runner finished, not that a phase asked."""


import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import aircraft_class, checklist_files
from meridianatc.atc import interphone as ip
from meridianatc.atc import profile as flight_profile
from meridianatc.atc.autonomous import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous.checklists import ChecklistsMixin
from meridianatc.atc.checklist import ChecklistRunner
from meridianatc.atc.checklist_files import Book, Check, Checklist, Item
from meridianatc.atc.crew import CrewDirector
from meridianatc.config import Config


class _Harness(ChecklistsMixin):
    pass


def _live_fo(*names):
    fo = _Harness()
    fo.state = AutonomousState()
    runner = ChecklistRunner(Mock())
    item = Item({'en': 'Lights'}, {'en': 'on'})
    runner.begin(Book('piston_single', 'C172', {
        name: Checklist(name, {'en': name}, (item,)) for name in names
    }))
    fo.crew = SimpleNamespace(checklists=runner)
    fo._checklist_item_id = 0
    fo._checklist_sent = set()
    return fo, runner


def _fo(book_cards, done=()):
    runner = SimpleNamespace(
        done=set(done), rules="vfr",
        book=SimpleNamespace(for_rules=lambda rules: book_cards))
    fo = _Harness()
    fo.state = AutonomousState()
    fo.crew = SimpleNamespace(checklists=runner)
    return fo


def test_a_present_but_unfinished_checklist_is_not_ready():
    fo = _fo({"before_takeoff": object()})
    assert not fo._checklist_ready("before_takeoff")


def test_a_completed_checklist_is_ready_and_recorded():
    fo = _fo({"before_takeoff": object()}, done={"before_takeoff"})
    assert fo._checklist_ready("before_takeoff")
    assert "before_takeoff" in fo.state.checklists_finished


def test_a_card_absent_from_the_aircraft_book_is_not_a_blocking_debt():
    fo = _fo({"after_start": object()})
    assert fo._checklist_ready("before_takeoff")
    assert "before_takeoff" in fo.state.checklists_missing


def test_checklist_readiness_requires_every_named_card():
    fo = _fo({"before_start": object(), "after_start": object()},
             done={"before_start"})
    assert not fo._checklists_ready("before_start", "after_start")
    fo.crew.checklists.done.add("after_start")
    assert fo._checklists_ready("before_start", "after_start")


def test_missing_cards_do_not_block_ordered_phase_starts_and_reset_allows_reuse():
    fo, runner = _live_fo("before_start", "taxi")
    state = SimpleNamespace()

    fo._run_checklist_for_phase("preflight")
    fo._run_checklist_for_phase("before_start")
    fo._run_checklist_for_phase("taxi")

    assert runner.running == ""
    assert fo._checklist_active == "before_start"
    assert fo.state.checklist_deferred == ["taxi"]

    runner.tick(state)
    assert runner.running == "before_start"
    assert runner.confirm()
    runner.tick(state)
    assert "before_start" in runner.done

    fo._drive_checklist(state, 10.0)
    runner.tick(state)
    assert runner.running == "taxi"
    assert fo._checklist_ready("before_start")

    fo2, runner2 = _live_fo("before_start")
    runner2.done.add("before_start")
    assert fo2._checklist_ready("before_start")
    runner2.reset()
    assert not fo2._checklist_ready("before_start")
    fo2._run_checklist_for_phase("before_start")
    assert fo2._checklist_active == "before_start"
    assert "before_start" in fo2.state.checklists_completed


def _pilot_crew(runner, autonomous=True):
    crew = CrewDirector.__new__(CrewDirector)
    crew.config = SimpleNamespace(immersion=SimpleNamespace(
        enabled=False, copilot=False, checklists=False,
        autonomous_flight=autonomous))
    crew._class = None
    crew.checklists = runner
    return crew


def test_manual_ownership_blocks_the_fo_and_survives_only_valid_pilot_starts():
    fo, runner = _live_fo("before_start", "taxi")
    state = SimpleNamespace()
    runner.start("before_start")
    runner.tick(state)
    assert not runner.manual_run

    runner.start("taxi", manual=True)
    assert runner.manual_run
    fo._drive_checklist(state, 20.0)
    assert runner.running == "before_start"
    assert runner.pending()[1] == "waiting"
    runner.tick(state)
    assert runner.running == "taxi"
    assert runner.manual_run

    runner.begin(runner.book)
    assert not runner.manual_run

    runner.start("before_start")
    runner.tick(state)
    runner.start("missing", manual=True)
    assert runner.manual_run
    runner.tick(state)
    assert runner.running == "before_start"
    assert not runner.manual_run
    assert runner.fo_answer()
    runner.tick(state)
    assert "before_start" in runner.done


def test_a_queued_fo_answer_is_stale_after_a_card_switch():
    _fo, runner = _live_fo("before_start", "taxi")
    state = SimpleNamespace()
    runner.start("before_start")
    runner.tick(state)
    runner.start("taxi")
    assert runner.fo_answer()
    runner.tick(state)

    assert runner.running == "taxi"
    assert "before_start" not in runner.done
    assert "taxi" not in runner.done
    assert runner.pending()[0] is not None


def test_waiting_for_the_pilot_is_true_only_for_the_pilots_run():
    _fo, runner = _live_fo("before_start")
    crew = _pilot_crew(runner, autonomous=True)
    state = SimpleNamespace()

    runner.hear(ip.Said(who=ip.FIRST_OFFICER, what=ip.CHECKLIST,
                        checklist="before_start"))
    runner.tick(state)
    assert runner.manual_run
    assert crew.waiting_for_the_pilot()

    runner.begin(runner.book)
    runner.start("before_start")
    runner.tick(state)
    assert not runner.manual_run
    assert not crew.waiting_for_the_pilot()


def test_reset_approach_checklists_rearms_only_the_next_approach():
    fo, runner = _live_fo("approach", "before_landing", "cruise", "emergency")
    state = SimpleNamespace()
    runner.start("approach")
    runner.tick(state)
    runner.done.update({"approach", "before_landing", "cruise", "emergency"})
    for cards in (fo.state.checklists_completed, fo.state.checklists_finished,
                  fo.state.checklists_missing):
        cards.update({"approach", "before_landing", "cruise", "emergency"})
    fo.state.checklist_deferred[:] = ["approach", "before_landing"]
    fo._checklist_active = "approach"

    fo._reset_approach_checklists()

    assert runner.running == ""
    assert "approach" not in runner.done
    assert "before_landing" not in runner.done
    assert {"cruise", "emergency"} <= runner.done
    assert {"cruise", "emergency"} <= fo.state.checklists_completed
    assert fo.state.checklist_deferred == []
    assert fo._checklist_active == ""

    fo._run_checklist_for_phase("approach")
    runner.tick(state)
    assert runner.running == "approach"


def test_a_rules_change_retires_credit_for_an_ifr_only_item():
    fo = _Harness()
    fo.state = AutonomousState()
    runner = ChecklistRunner(Mock())
    vfr_item = Item({'en': 'Lights'}, {'en': 'on'})
    ifr_item = Item({'en': 'Clearance'}, {'en': 'check'}, rules='ifr')
    card = Checklist('before_takeoff', {'en': 'before takeoff'},
                     (vfr_item, ifr_item))
    book = Book('piston_single', 'C172', {'before_takeoff': card})
    runner.begin(book, rules='ifr')
    fo.crew = SimpleNamespace(checklists=runner)

    runner.done.add('before_takeoff')
    assert fo._checklist_ready('before_takeoff')

    crew = _pilot_crew(runner)
    crew.config = Config()
    crew._class = aircraft_class.classify("C172")
    crew._title = ""
    crew._simulator = "simconnect"
    crew._type_code = "C172"
    crew._book_read_at = time.monotonic()
    crew._know_the_aeroplane(
        SimpleNamespace(type_code="C172", source="simconnect"),
        SimpleNamespace(
            ifr=False,
            profile=flight_profile.FlightProfile(
                flight_profile.GENERAL_AVIATION)))
    assert runner.book is book and runner.rules == "vfr"

    assert 'before_takeoff' not in runner.done
    assert not fo._checklist_ready('before_takeoff')


def test_airborne_ground_card_and_cutoff_guards_and_multiengine_writes():
    fo, runner = _live_fo("before_takeoff")
    fo.director = Mock()
    state = SimpleNamespace(
        unavailable=(), on_ground=False, ground_speed_kt=110.0,
        engine_count=2, source="xplane", engines_running=True,
        throttle_pct=50.0, fuel_selector=1, mixture_pct=20.0,
        magneto_pos=0)
    runner.start("before_takeoff")
    runner.tick(state)

    check = Check(var="throttle_pct", op="max", value=5)
    assert not fo._move_for_check(state, check)
    fo.director.throttle.assert_not_called()

    assert not fo._switch_for(state, "fuel_selector", 0, op="eq")
    assert not any(call.args[0].startswith("FUEL TANK SELECTOR")
                   for call in fo.director.write.call_args_list)

    assert fo._switch_for(state, "mixture_pct", 95, op="max")
    fo.director.mixture.assert_called_with(0.95)

    assert fo._switch_for(state, "magneto_pos", 3, op="eq")
    fo.director.write.assert_any_call("IGNITION KEY:1", 3.0)
    fo.director.write.assert_any_call("IGNITION KEY:2", 3.0)


def test_lancair_cannot_command_cutoff_after_start(tmp_path):
    book = checklist_files.load("turboprop_single", "EVOT", own=tmp_path,
                                title="Lancair Evolution", simulator="xplane")
    assert not book.problems

    def condition_settings(name, rules):
        return [(check.op, check.value)
                for item in book.for_rules(rules)[name].for_rules(rules)
                for check in item.checks if check.var == "condition_pct"]

    for rules in ("vfr", "ifr"):
        assert ("max", 10) in condition_settings("before_start", rules)
        assert ("near", 50) in condition_settings("engine_start", rules)
        after_start = condition_settings("after_start", rules)
        assert ("max", 10) not in after_start


def _shutdown_fo(response: str, *, shutdown_at: float, rotor: bool = True,
                 state=None):
    item = Item({'en': 'Throttle'}, {'en': response}, accept=('off', 'set'))
    brake = Item({'en': 'Rotor brake'},
                 {'en': 'applied below 40 percent Nr'}, accept=('on', 'check'))
    card = Checklist('shutdown', {'en': 'shutdown'}, (item, brake))
    runner = ChecklistRunner(Mock())
    runner.begin(Book('helicopter', 'R66', {'shutdown': card}))
    fo = _Harness()
    fo.state = AutonomousState()
    fo.state.shutdown_at = shutdown_at
    fo._is_helicopter = rotor
    fo.crew = SimpleNamespace(checklists=runner)
    fo._checklist_item_id = 0
    fo._checklist_sent = set()
    fo.director = Mock()
    if state is None:
        state = SimpleNamespace(
            unavailable=(), rotor_rpm_pct=100.0, eng_itt_c=0.0,
            collective_position=0.0, engines_running=True, on_ground=True,
            ground_speed_kt=0.0)
    runner.start('shutdown')
    runner.tick(state)
    return fo, runner, state


@pytest.mark.parametrize("response", [
    "idle for 2 minute cool-down, then cutoff",
    "idle 2 minutes, cutoff",
])
def test_a_rotorcraft_cool_down_step_is_held_until_the_turbine_has_cooled(
        response):
    fo, runner, state = _shutdown_fo(response, shutdown_at=time.monotonic())
    for now in (1.0, 2.0, 4.0, 6.0, 8.0):
        fo._drive_checklist(state, now)
        runner.tick(state)
        assert runner.pending()[1] == "waiting"
    assert runner.running == "shutdown"
    assert runner.snapshot(state)["active"]["index"] == 0


def test_a_held_cool_down_step_is_not_skipped_with_a_continue():
    fo, runner, state = _shutdown_fo(
        "idle for 2 minute cool-down, then cutoff",
        shutdown_at=time.monotonic())
    fo._drive_checklist(state, 1.0)
    runner.hear(ip.Said(who=ip.FIRST_OFFICER, what=ip.HOLD))
    runner.tick(state)
    for now in (2.0, 4.0, 6.0, 8.0, 10.0):
        fo._drive_checklist(state, now)
        runner.tick(state)
    assert runner.pending()[1] == "held"
    active = runner.snapshot(state)["active"]
    assert active["index"] == 0 and active["open"] == []


def test_a_held_cool_down_step_is_answered_once_the_turbine_has_cooled():
    fo, runner, state = _shutdown_fo(
        "idle 2 minutes, cutoff", shutdown_at=time.monotonic() - 300.0)
    fo._drive_checklist(state, 1.0)
    runner.hear(ip.Said(who=ip.FIRST_OFFICER, what=ip.HOLD))
    runner.tick(state)
    assert runner.pending()[1] == "held"
    fo._checklist_item_since = 0.0
    fo._drive_checklist(state, 3.0)
    runner.tick(state)
    active = runner.snapshot(state)["active"]
    assert active["index"] == 1 and active["open"] == []
    assert runner.pending()[0].challenge_in("en") == "Rotor brake"


def test_a_cool_down_step_without_a_started_clock_is_not_held():
    fo, runner, state = _shutdown_fo(
        "idle 2 minutes, cutoff", shutdown_at=0.0)
    fo._drive_checklist(state, 1.0)
    fo._drive_checklist(state, 5.0)
    runner.tick(state)
    assert runner.snapshot(state)["active"]["index"] == 1


def test_a_fixed_wing_cool_down_step_is_not_held_by_the_rotorcraft_gate():
    state = SimpleNamespace(unavailable=(), on_ground=True,
                            ground_speed_kt=0.0, engines_running=True)
    fo, runner, state = _shutdown_fo(
        "idle 2 minutes, cutoff", shutdown_at=time.monotonic(), rotor=False,
        state=state)
    fo._drive_checklist(state, 1.0)
    fo._drive_checklist(state, 5.0)
    runner.tick(state)
    assert runner.snapshot(state)["active"]["index"] == 1


def test_a_minimum_on_the_levers_drives_them_to_full_forward():
    fo, _runner = _live_fo("before_start")
    fo.director = Mock()
    state = SimpleNamespace(
        unavailable=(), on_ground=True, ground_speed_kt=0.0, engine_count=2,
        engines_running=False, source="xplane", mixture_pct=80.0,
        prop_pct=80.0)
    assert fo._move_for_check(state, Check(var="mixture_pct", op="min",
                                           value=95))
    fo.director.mixture.assert_called_once_with(1.0)
    assert fo._move_for_check(state, Check(var="prop_pct", op="min",
                                           value=90))
    fo.director.prop.assert_called_once_with(1.0)


def test_a_minimum_on_other_controls_keeps_its_own_value():
    fo, _runner = _live_fo("before_start")
    fo.director = Mock()
    state = SimpleNamespace(
        unavailable=(), on_ground=True, ground_speed_kt=0.0, engine_count=1,
        engines_running=False, source="xplane")
    assert fo._switch_for(state, "throttle_pct", 50.0, op="min")
    fo.director.throttle.assert_called_once_with(0.5)


def test_a_negative_monotonic_shutdown_clock_is_still_a_clock():
    """Monotonic time's epoch is unspecified; a shutdown timestamp may be
    negative on a freshly booted platform and is not the zero sentinel."""
    fo = _Harness()
    fo.state = AutonomousState()
    fo.state.shutdown_at = -240.0
    assert fo._rotor_shutdown_clock(SimpleNamespace()) == -240.0


def test_a_negative_monotonic_shutdown_clock_can_be_cooled():
    fo, runner, state = _shutdown_fo(
        "idle 2 minutes, cutoff", shutdown_at=-300.0)
    fo._drive_checklist(state, 1.0)
    runner.hear(ip.Said(who=ip.FIRST_OFFICER, what=ip.HOLD))
    runner.tick(state)
    assert runner.pending()[1] == "held"
    fo._checklist_item_since = 0.0
    fo._drive_checklist(state, 3.0)
    runner.tick(state)
    assert runner.snapshot(state)["active"]["index"] == 1


def _single_check_runner(check, state, response="on"):
    runner = ChecklistRunner(Mock())
    item = Item({"en": "Battery"}, {"en": response}, accept=(response,),
                checks=(check,), execution="verified")
    runner.begin(Book("piston_single", "C172", {
        "before_start": Checklist("before_start", {"en": "before start"}, (item,))
    }))
    runner.start("before_start")
    runner.tick(state)
    return runner


def test_an_optional_unresolved_reference_is_not_an_open_item():
    state = SimpleNamespace(com1_standby=None, unavailable=(), engine_count=1)
    runner = _single_check_runner(
        Check("com1_standby", "eq", "$frequency", optional_reference=True),
        state, response="set")

    assert runner.confirm()
    runner.tick(state)
    assert "before_start" in runner.done
    assert not runner.open_items


def test_strict_verification_missing_data_is_open_not_agreement():
    state = SimpleNamespace(battery_master=None, unavailable=(), engine_count=1)
    runner = _single_check_runner(Check("battery_master", "eq", True), state)

    assert runner.confirm()
    runner.tick(state)
    assert runner._run.objected
    assert "before_start" not in runner.done

    # Repeating the answer does not manufacture evidence. The card can end,
    # but the line remains explicitly open and is not a clean completion.
    assert runner.confirm()
    runner.tick(state)
    runner.tick(state)
    assert "before_start" in runner.done
    assert runner.open_items["before_start"] == ["Battery"]
    snap = runner.snapshot(state)
    assert snap["open_items"]["before_start"] == ["Battery"]
    assert snap["checklists"][0]["open"] == ["Battery"]

    fo = _Harness()
    fo.state = AutonomousState()
    fo.crew = SimpleNamespace(checklists=runner)
    assert not fo._checklist_ready("before_start")
    assert "before_start" not in fo.state.checklists_finished


def test_open_transient_switch_row_reconciles_only_its_exact_later_state():
    state = SimpleNamespace(ignition_on=True, unavailable=(), engine_count=1)
    runner = ChecklistRunner(Mock())
    on_item = Item({"en": "Ignition and Engine Start Switch"}, {"en": "on"},
                   accept=("on",), checks=(Check("ignition_on", "eq", True),),
                   execution="verified")
    off_item = Item({"en": "Ignition and Engine Start Switch"}, {"en": "off at 51% n1"},
                    accept=("off",), checks=(Check("ignition_on", "eq", False),),
                    execution="verified")
    runner.begin(Book("turboprop_multi", "BE9L", {
        "engine_start": Checklist("engine_start", {"en": "engine start"},
                                  (on_item, off_item))
    }))
    runner.start("engine_start")
    runner.tick(state)

    # The ON row passes while the switch is selected for the start.
    assert runner.confirm()
    runner.tick(state)
    assert runner._run is not None and runner._run.index == 1

    # The later OFF row is left open while the switch is still ON. The
    # same-named earlier row currently passing must not close it by accident.
    assert runner.confirm()
    runner.tick(state)
    assert runner.confirm()
    runner.tick(state)
    runner.tick(state)
    assert runner.open_items["engine_start"] == ["Ignition and Engine Start Switch"]
    runner.tick(state)
    assert runner.open_items["engine_start"] == ["Ignition and Engine Start Switch"]

    # Once the physical switch is correctly OFF after starter cut, the exact
    # open row closes even though that makes the earlier transient ON row false.
    state.ignition_on = False
    runner.tick(state)
    assert not runner.open_items


def test_a_skipped_item_does_not_reconcile_merely_because_the_switch_is_right():
    state = SimpleNamespace(battery_master=True, unavailable=(), engine_count=1)
    runner = _single_check_runner(Check("battery_master", "eq", True), state)

    assert runner.skip()
    runner.tick(state)
    runner.tick(state)
    assert runner.open_items["before_start"] == ["Battery"]
    runner.tick(state)
    assert runner.open_items["before_start"] == ["Battery"]


def test_strict_verification_accepts_a_verified_multiengine_state():
    state = SimpleNamespace(fuel_pump_on=True, eng2_fuel_pump_on=True,
                            unavailable=(), engine_count=2)
    runner = _single_check_runner(Check("fuel_pump_on", "eq", True), state)

    assert runner.confirm()
    runner.tick(state)
    assert "before_start" in runner.done
    assert not runner.open_items

    fo = _Harness()
    fo.state = AutonomousState()
    fo.crew = SimpleNamespace(checklists=runner)
    assert fo._checklist_ready("before_start")


def test_strict_verification_requires_every_declared_engine_slot():
    state = SimpleNamespace(fuel_pump_on=True, eng2_fuel_pump_on=None,
                            unavailable=(), engine_count=2)
    runner = _single_check_runner(Check("fuel_pump_on", "eq", True), state)

    assert runner.confirm()
    runner.tick(state)
    assert runner._run.objected
    assert "before_start" not in runner.done


def test_jet_start_profiles_match_reference_fuel_and_starter_cutoff():
    from meridianatc.atc.autonomous.pushback_helpers import PushbackHelpersMixin

    assert PushbackHelpersMixin._jet_start_profile(
        SimpleNamespace(type_code="B738", title="Boeing 737-800")) == (25.0, 56.0)
    assert PushbackHelpersMixin._jet_start_profile(
        SimpleNamespace(type_code="A320", title="Airbus A320")) == (0.0, 50.0)
    assert PushbackHelpersMixin._jet_start_profile(
        SimpleNamespace(type_code="B461", title="BAe 146")) == (10.0, 45.0)
    assert PushbackHelpersMixin._jet_start_profile(
        SimpleNamespace(type_code="SF50", title="Cirrus Vision SF50")) == (20.0, 54.0)
    assert PushbackHelpersMixin._jet_start_profile(
        SimpleNamespace(type_code="B744", title="Boeing 747-400")) == (20.0, 50.0)


def test_engine_start_card_does_not_move_procedure_owned_levers_early():
    fo = _Harness()
    fo.state = AutonomousState()
    fo.director = Mock()
    fo._checklist_sent = set()
    runner = SimpleNamespace(running="engine_start",
                             _expected=lambda check: check.value)
    fo.crew = SimpleNamespace(checklists=runner)
    state = SimpleNamespace(condition_pct=0.0, unavailable=(), on_ground=True,
                            ground_speed_kt=0.0, engines_running=False)

    check = Check("condition_pct", "near", 50, 15)
    assert not fo._move_for_check(state, check)
    fo.director.condition.assert_not_called()


def test_engine_named_checklist_lines_move_only_that_engine():
    fo = _Harness()
    fo.state = AutonomousState()
    fo.director = Mock()
    fo._checklist_sent = set()
    runner = SimpleNamespace(running="shutdown",
                             _expected=lambda check: check.value)
    fo.crew = SimpleNamespace(checklists=runner)
    state = SimpleNamespace(condition_pct=0.0, eng2_condition_pct=50.0,
                            engine_count=2, unavailable=(), on_ground=True,
                            ground_speed_kt=0.0)
    item = SimpleNamespace(
        checks=(Check("condition_pct", "near", 50, 15),),
        challenge_in=lambda lang: "Left condition lever",
        response_in=lambda lang: "low idle")

    assert fo._perform_check_item(state, item)
    assert any(call.args[0] == "GENERAL ENG MIXTURE LEVER POSITION:1"
               for call in fo.director.write.call_args_list) \
        or any(call.args[0] == "TURB ENG CONDITION LEVER POSITION:1"
               for call in fo.director.write.call_args_list)
    assert not any(str(call.args[0]).endswith(":2")
                   for call in fo.director.write.call_args_list)


def test_checklist_line_engine_detection():
    item = SimpleNamespace(
        challenge_in=lambda lang: "Right ignition and engine start switch",
        response_in=lambda lang: "on")
    assert ChecklistsMixin._item_engine(item) == 2
    item = SimpleNamespace(
        challenge_in=lambda lang: "Both ignition switches",
        response_in=lambda lang: "on")
    assert ChecklistsMixin._item_engine(item) is None


def test_shutdown_cutoff_gate_distinguishes_cooldown_from_cutoff_steps():
    def fo_at(challenge, response):
        item = Item({"en": challenge}, {"en": response})
        cards = {"shutdown": object()}
        runner = SimpleNamespace(
            done=set(), open_items={}, running="shutdown", rules="vfr",
            book=SimpleNamespace(for_rules=lambda rules: cards),
            pending=lambda: (item, "waiting"))
        fo = _Harness()
        fo.state = AutonomousState()
        fo.crew = SimpleNamespace(checklists=runner)
        return fo

    assert not fo_at("Engine Cooldown", "1 minute at idle")._shutdown_checklist_allows_cutoff()
    assert fo_at("Start Levers", "cutoff")._shutdown_checklist_allows_cutoff()
    assert fo_at("ENGINE 2", "shutdown")._shutdown_checklist_allows_cutoff()
    assert fo_at("Condition Levers", "fuel cutoff")._shutdown_checklist_allows_cutoff()
    assert fo_at("Mixture", "idle cutoff")._shutdown_checklist_allows_cutoff()


def test_no_check_strips_verification_but_keeps_physical_action():
    item = Item({"en": "Fuel pump"}, {"en": "on"},
                checks=(Check("fuel_pump_on", "eq", True),))
    book = Book("piston_single", "C172", {
        "shutdown": Checklist("shutdown", {"en": "shutdown"}, (item,))})
    checklist_files._uncheck(book, {"fuel_pump_on"})
    stripped = book.checklists["shutdown"].items[0]
    assert not stripped.checks
    assert [a.var for a in stripped.actions] == ["fuel_pump_on"]

    fo = _Harness()
    fo.state = AutonomousState()
    fo.crew = SimpleNamespace(checklists=SimpleNamespace(
        running="", strict_verification=True))
    fo.director = Mock()
    fo._checklist_sent = set()
    state = SimpleNamespace(
        unavailable=(), on_ground=True, ground_speed_kt=0.0,
        engine_count=1, source="simconnect")
    assert fo._perform_check_item(state, stripped)
    fo.director.write.assert_called_with(
        "GENERAL ENG FUEL PUMP SWITCH:1", 1.0)


def test_checklist_line_engine_detection_accepts_r_l_prefixes():
    item = SimpleNamespace(
        challenge_in=lambda lang: "R Boost Pump",
        response_in=lambda lang: "on")
    assert ChecklistsMixin._item_engine(item) == 2
    item = SimpleNamespace(
        challenge_in=lambda lang: "L Boost Pump",
        response_in=lambda lang: "on")
    assert ChecklistsMixin._item_engine(item) == 1


def test_checklist_gates_can_be_relaxed_without_hiding_open_items_from_the_runner():
    fo = _fo({"before_takeoff": object()})
    fo.config = SimpleNamespace(
        immersion=SimpleNamespace(
            first_officer=SimpleNamespace(checklist_gates=False)))
    assert fo._checklist_ready("before_takeoff")


def test_takeoff_flap_retraction_waits_until_safely_airborne():
    fo = _Harness()
    fo.state = AutonomousState()
    item = SimpleNamespace(checks=(Check("flaps_index", "eq", 0),))
    runner = SimpleNamespace(running="takeoff",
                             _expected=lambda check: check.value)
    ground = SimpleNamespace(on_ground=True, altitude_agl_ft=0.0)
    airborne = SimpleNamespace(on_ground=False, altitude_agl_ft=500.0)
    assert fo._phase_condition_pending(runner, item, ground)
    assert not fo._phase_condition_pending(runner, item, airborne)


def test_shutdown_cooldown_line_is_a_timed_hold_not_an_instant_answer():
    fo = _Harness()
    fo._checklist_item_since = 100.0
    runner = SimpleNamespace(running="shutdown")
    item = Item({"en": "Engine Cooldown"}, {"en": "1 minute at idle"})
    assert fo._shutdown_cooldown_pending(runner, item, 130.0)
    assert not fo._shutdown_cooldown_pending(runner, item, 161.0)


def test_engine_start_condition_line_waits_for_its_turbine_threshold():
    runner = SimpleNamespace(running="engine_start")
    item = Item(
        {"en": "Right Condition Lever"},
        {"en": "low idle at 12% turbine rpm"},
        checks=(Check("eng2_condition_pct", "near", 50, 15, engine=2),))
    low = SimpleNamespace(eng2_n1_pct=5.0, eng2_combustion=False)
    motoring = SimpleNamespace(eng2_n1_pct=12.5, eng2_combustion=False)
    fo = _Harness()
    fo._engine_start_procedure = {"engine": 2, "stage": "crank"}
    assert fo._engine_start_condition_pending(runner, item, low)
    assert not fo._engine_start_condition_pending(runner, item, motoring)


def test_engine_start_starter_cut_and_generator_wait_for_their_procedure_time():
    runner = SimpleNamespace(running="engine_start")
    cutoff = Item(
        {"en": "Right Ignition and Engine Start Switch"},
        {"en": "off at 51% n1"},
        checks=(Check("eng2_ignition_on", "eq", False, engine=2),))
    generator = Item(
        {"en": "Right Generator"}, {"en": "on"},
        checks=(Check("eng2_generator_on", "eq", True, engine=2),))
    motoring = SimpleNamespace(eng2_n1_pct=20.0, eng2_combustion=False)
    running = SimpleNamespace(eng2_n1_pct=52.0, eng2_combustion=True)
    fo = _Harness()
    fo._engine_start_procedure = {"engine": 2, "stage": "lightoff"}
    assert fo._engine_start_condition_pending(runner, cutoff, motoring)
    assert fo._engine_start_condition_pending(runner, generator, motoring)
    assert not fo._engine_start_condition_pending(runner, cutoff, running)
    assert not fo._engine_start_condition_pending(runner, generator, running)


def test_finished_first_engine_start_line_is_not_held_by_the_second_engine():
    runner = SimpleNamespace(running="engine_start")
    cutoff = Item(
        {"en": "Engine Start Switch"}, {"en": "off at 63% n2"},
        checks=(Check("ignition_on", "eq", False, engine=1),))
    state = SimpleNamespace(eng_n2_pct=58.0, eng2_n2_pct=0.0,
                            eng_combustion=True, eng2_combustion=False)
    fo = _Harness()
    fo._engine_start_procedure = {"engine": 2, "stage": "prepare"}
    assert not fo._engine_start_condition_pending(runner, cutoff, state)

    fo._engine_start_procedure = {"engine": 1, "stage": "stabilize"}
    assert fo._engine_start_condition_pending(runner, cutoff, state)


def test_engine_start_manual_threshold_lines_wait_even_without_a_check():
    runner = SimpleNamespace(running="engine_start")
    item = Item({"en": "Engine 2 Fuel Lever"}, {"en": "open at 15% n2"})
    low = SimpleNamespace(eng2_n2_pct=9.0)
    motoring = SimpleNamespace(eng2_n2_pct=15.4)
    fo = _Harness()
    fo._engine_start_procedure = {"engine": 2, "stage": "crank"}
    assert fo._engine_start_condition_pending(runner, item, low)
    assert not fo._engine_start_condition_pending(runner, item, motoring)


def test_engine_start_combined_cutoff_line_waits_for_the_final_threshold():
    runner = SimpleNamespace(running="engine_start")
    item = Item(
        {"en": "Engine 1 Fuel Flow, Ignition and Cutout"},
        {"en": "fuel flow and ignition at 18-20% n2, cutout at 51% n2"})
    fuel_time = SimpleNamespace(eng_n2_pct=20.0)
    cutout_time = SimpleNamespace(eng_n2_pct=51.2)
    fo = _Harness()
    fo._engine_start_procedure = {"engine": 1, "stage": "motor"}
    assert fo._engine_start_condition_pending(runner, item, fuel_time)
    assert not fo._engine_start_condition_pending(runner, item, cutout_time)


def test_checklist_line_engine_detection_supports_three_and_four_engine_aircraft():
    item = SimpleNamespace(
        challenge_in=lambda lang: "Engine 4 (Right Outboard) - Start Switch",
        response_in=lambda lang: "start")
    assert ChecklistsMixin._item_engine(item) == 4
    item = SimpleNamespace(
        challenge_in=lambda lang: "Engine Master 1, then 2",
        response_in=lambda lang: "on")
    assert ChecklistsMixin._item_engine(item) is None


def test_high_idle_after_start_is_a_checklist_control_not_procedure_owned():
    check = Check("eng2_condition_pct", "near", 90, 10, engine=2)
    fo = _Harness()
    fo.state = AutonomousState()
    fo.crew = SimpleNamespace(checklists=SimpleNamespace(
        running="engine_start", _expected=lambda c: c.value))
    fo.director = Mock()
    fo._checklist_sent = set()
    state = SimpleNamespace(on_ground=True, ground_speed_kt=0.0,
                            engine_count=2, eng2_condition_pct=50.0)
    assert fo._move_for_check(state, check, engine=2)
    fo.director.write.assert_called_with(
        "TURB ENG CONDITION LEVER POSITION:2", 2.0, unit="Enum")


def test_low_idle_fuel_introduction_remains_procedure_owned():
    check = Check("eng2_condition_pct", "near", 50, 10, engine=2)
    fo = _Harness()
    fo.state = AutonomousState()
    fo.crew = SimpleNamespace(checklists=SimpleNamespace(
        running="engine_start", _expected=lambda c: c.value))
    fo.director = Mock()
    fo._checklist_sent = set()
    state = SimpleNamespace(on_ground=True, ground_speed_kt=0.0,
                            engine_count=2, eng2_condition_pct=0.0)
    assert not fo._move_for_check(state, check, engine=2)
    fo.director.write.assert_not_called()


def test_written_combined_thresholds_keep_their_textual_order():
    text = ("fuel flow and ignition at twenty percent n-two; "
            "cutout at fifty-one percent")
    assert ChecklistsMixin._percent_thresholds(text) == [20.0, 51.0]
    assert ChecklistsMixin._percent_threshold(text, completion=True) == 51.0


def test_control_suffix_engine_detection_and_combined_generators():
    item = SimpleNamespace(
        challenge_in=lambda lang: "Power Lever 2",
        response_in=lambda lang: "ground idle")
    assert ChecklistsMixin._item_engine(item) == 2
    item = SimpleNamespace(
        challenge_in=lambda lang: "Generator 1 & 2",
        response_in=lambda lang: "on")
    assert ChecklistsMixin._item_engine(item) is None
    item = SimpleNamespace(
        challenge_in=lambda lang: "Throttle",
        response_in=lambda lang: "open 1/4 inch")
    assert ChecklistsMixin._item_engine(item) is None


def test_manual_threshold_does_not_deadlock_after_the_procedure_is_done():
    runner = SimpleNamespace(running="engine_start")
    item = Item({"en": "Engine 2 Fuel Lever"}, {"en": "open at 15% n2"})
    fo = _Harness()
    assert not fo._engine_start_condition_pending(
        runner, item, SimpleNamespace(eng2_n2_pct=None))


def test_the_takeoff_autopilot_line_waits_for_the_climb_handover():
    """The card's AP line is not a 300-foot licence to capture a transient."""
    fo = _Harness()
    fo.state = AutonomousState()
    fo.state.phase = AutonomousPhase.TAKEOFF
    runner = SimpleNamespace(running="takeoff")
    item = Item({"en": "Autopilot 1"}, {"en": "on"},
                checks=(Check("autopilot", "eq", True),))
    state = SimpleNamespace(on_ground=False, altitude_agl_ft=500.0)

    assert fo._phase_condition_pending(runner, item, state)
    fo.state.phase = AutonomousPhase.CLIMB
    assert not fo._phase_condition_pending(runner, item, state)
