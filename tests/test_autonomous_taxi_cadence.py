"""The taxi's steering cadence and the pedal's reversal.

The apron weave the SF50 showed was a cadence bug before it was anything
else: the fast hand the taxi was designed for never engaged, because the
gate waited on a sub-state word the phase transition itself wipes on the
way in -- and at one steering write a second, no law arrests a swing.
These pin the gate open and the reversal quick.
"""

from __future__ import annotations

from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState


def _flight():
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.ACTION_INTERVAL = 1.0
    return flight


def test_taxi_out_is_fast_with_the_empty_sub_the_transition_leaves():
    """``_transition`` wipes ``sub`` on the way into TAXI_OUT, and the
    taxi dispatch reads the blank as "taxi" without writing it back --
    so the whole taxi runs with ``sub == ""``. The fast hand must not
    depend on the word."""
    from meridianatc.atc.autonomous._shared import AutonomousPhase
    flight = _flight()
    flight.state.phase = AutonomousPhase.TAXI_OUT
    flight.state.sub = ""
    assert flight._action_interval() == 0.25


def test_taxi_in_is_fast_whatever_the_sub():
    from meridianatc.atc.autonomous._shared import AutonomousPhase
    flight = _flight()
    flight.state.phase = AutonomousPhase.TAXI_IN
    for sub in ("", "taxi", "hold_point", "park"):
        flight.state.sub = sub
        assert flight._action_interval() == 0.25


def test_the_named_hand_flown_subs_stay_fast():
    from meridianatc.atc.autonomous._shared import AutonomousPhase
    flight = _flight()
    for phase, sub in ((AutonomousPhase.TAKEOFF, "roll"),
                       (AutonomousPhase.TAKEOFF, "rotate"),
                       (AutonomousPhase.LANDING, "flare"),
                       (AutonomousPhase.LANDING, "rollout"),
                       (AutonomousPhase.LINE_UP, "align")):
        flight.state.phase = phase
        flight.state.sub = sub
        assert flight._action_interval() == 0.25, (phase, sub)


def test_the_quiet_phases_keep_the_one_second_cadence():
    from meridianatc.atc.autonomous._shared import AutonomousPhase
    flight = _flight()
    for phase, sub in ((AutonomousPhase.CRUISE, ""),
                       (AutonomousPhase.PREFLIGHT, ""),
                       (AutonomousPhase.DESCENT, ""),
                       (AutonomousPhase.TAKEOFF, ""),
                       (AutonomousPhase.HOLDING_SHORT, "")):
        flight.state.phase = phase
        flight.state.sub = sub
        assert flight._action_interval() == 1.0, (phase, sub)


def test_the_go_around_is_fast_from_the_approach():
    from meridianatc.atc.autonomous._shared import AutonomousPhase
    flight = _flight()
    flight.state.phase = AutonomousPhase.APPROACH
    flight.state.sub = "go_around"
    assert flight._action_interval() == 0.25


def test_the_transition_really_does_wipe_the_sub():
    """The premise the gate is pinned against: a transition into a new
    phase leaves ``sub`` empty, so a fast gate keyed on it never fires
    for the taxi the dispatch then runs on the blank."""
    flight = _flight()
    from meridianatc.atc.autonomous._shared import AutonomousPhase
    calls = []
    flight._emit = lambda *a, **k: calls.append(a)
    flight._transition(AutonomousPhase.TAXI_OUT)
    assert flight.state.sub == ""


def test_the_pedal_reverses_faster_than_it_feeds():
    """Backing off and counter-input are the swing's arrest: they cross
    the detent at three times the feed slew, because at the taxi's
    cadence the walk over was most of the overshoot."""
    import inspect

    import meridianatc.atc.autonomous as autonomous_mod
    src = inspect.getsource(autonomous_mod.AutonomousFlight._steer)
    assert "slew *= 3.0" in src
    assert "rudder * prev_pedal < 0.0" in src
