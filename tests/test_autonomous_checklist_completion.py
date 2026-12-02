"""Completion means the checklist runner finished, not that a phase asked."""


from types import SimpleNamespace

from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous.x_the_checklist_answered import (
    _The_checklist_answered,
)


class _Harness(_The_checklist_answered):
    pass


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
