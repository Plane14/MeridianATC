"""The MSFS pushback state machine: guided, owned, and never double-toggled."""

from __future__ import annotations

from meridianatc.sim.msfs_pushback import MsfsPushback


def _unit(send=None, now=100.0):
    sent = []
    clock = [now]

    def default_send(event, value=0):
        sent.append((event, value))
        return True

    ctl = MsfsPushback(send or default_send, clock=lambda: clock[0])
    return ctl, sent, clock


def _encoded(heading):
    return MsfsPushback.tug_heading_value(heading)


def test_directional_start_toggles_once_and_steers_relative_to_the_aircraft():
    """The release heading is not itself the tug's instantaneous heading.

    Facing 090 and briefed to finish nose-right on 123, the tug begins
    33 degrees left of the nose -- at 057 -- because a backwards push from
    that side swings the nose right. The stock toggle supplies the motion;
    there is no dependence on MSFS's unreliable KEY_TUG_SPEED event.
    """
    ctl, sent, _clock = _unit()
    assert ctl.start("nose_right", 123.0, current_heading=90.0)
    assert sent == [
        (b"TOGGLE_PUSHBACK", 0),
        (b"KEY_TUG_HEADING", _encoded(57.0)),
    ]
    assert ctl.mode == "guided"

    assert ctl.start("nose_right", 123.0, current_heading=90.0)
    assert len(sent) == 2


def test_nose_left_steers_the_tug_to_the_other_side():
    ctl, sent, _clock = _unit()
    assert ctl.start("nose_left", 60.0, current_heading=90.0)
    assert sent[-1] == (b"KEY_TUG_HEADING", _encoded(120.0))


def test_guidance_washes_the_turn_out_as_the_release_heading_is_captured():
    ctl, sent, clock = _unit()
    assert ctl.start("nose_right", 120.0, current_heading=90.0)
    assert sent[-1] == (b"KEY_TUG_HEADING", _encoded(60.0))

    # No positive pushback evidence yet: another heading event is itself a
    # tug trigger, so it must not be repeated blindly.
    clock[0] += 1.0
    assert not ctl.guide(100.0, active=False)
    assert len(sent) == 2

    # With the push active, thirty degrees remaining became twenty; the tug
    # angle follows the aircraft round rather than staying fixed in the world.
    assert ctl.guide(100.0, active=True)
    assert sent[-1] == (b"KEY_TUG_HEADING", _encoded(80.0))

    clock[0] += 1.0
    assert ctl.guide(118.0, active=True)
    assert sent[-1] == (b"KEY_TUG_HEADING", _encoded(118.0))


def test_explicit_direction_is_honoured_even_when_it_is_the_long_way_round():
    ctl, _sent, _clock = _unit()
    ctl.direction = "nose_left"
    ctl.target_heading = 10.0
    # From 350 the shortest way to 010 is nose-right, but a nose-left brief
    # is explicit. The tug is therefore put 45 degrees right of the aircraft,
    # which pulls the nose left through the long turn.
    assert ctl.guided_tug_heading(350.0) == 35.0


def test_capture_overshoot_reverses_instead_of_winding_a_full_circle():
    """A small overshoot inside the capture is a signed error, not a fresh
    355-degree turn in the briefed direction."""
    ctl, _sent, _clock = _unit()
    ctl.direction = "nose_right"
    ctl.target_heading = 120.0
    # The initial 30-degree remaining turn is already inside the capture
    # cone. Five degrees past it, the tug must move to the other side of the
    # nose -- 130 rather than 080 -- to pull the nose back left onto 120.
    assert ctl.guided_tug_heading(90.0) == 60.0
    assert ctl.guided_tug_heading(125.0) == 130.0


def test_long_way_capture_still_reverses_after_it_is_reached():
    """The explicit-direction exemption ends once the commanded arc has
    actually brought the nose into the capture cone."""
    ctl, _sent, _clock = _unit()
    ctl.direction = "nose_left"
    ctl.target_heading = 10.0
    assert ctl.guided_tug_heading(350.0) == 35.0
    # Nose-left from 350 toward 010 passes through 030 with twenty degrees
    # still owed. Once it overshoots to 005, five degrees back right is the
    # correction -- not another 355 degrees left.
    assert ctl.guided_tug_heading(30.0) == 50.0
    assert ctl.guided_tug_heading(5.0) == 0.0


def test_heading_alias_fallback_does_not_use_tug_speed_events():
    def send(event, value=0):
        sent.append((event, value))
        return event != b"KEY_TUG_HEADING"

    sent = []
    ctl = MsfsPushback(send)
    assert ctl.start("nose_left", 45.0, current_heading=90.0)
    assert sent == [
        (b"TOGGLE_PUSHBACK", 0),
        (b"KEY_TUG_HEADING", _encoded(135.0)),
        (b"TUG_HEADING", _encoded(135.0)),
    ]
    assert ctl.mode == "guided"


def test_without_any_heading_event_the_legacy_selection_is_the_fallback():
    def send(event, value=0):
        sent.append((event, value))
        return event not in MsfsPushback.HEADING_EVENTS

    sent = []
    ctl = MsfsPushback(send)
    assert ctl.start("nose_right", 123.0, current_heading=90.0)
    assert sent == [
        (b"TOGGLE_PUSHBACK", 0),
        (b"KEY_TUG_HEADING", _encoded(57.0)),
        (b"TUG_HEADING", _encoded(57.0)),
        (b"SELECT_1", 0),
    ]
    assert ctl.mode == "toggle"


def test_stop_uses_the_same_single_toggle_and_never_repeats_it():
    ctl, sent, _clock = _unit()
    assert ctl.start("nose_left", 270.0, current_heading=90.0)
    sent.clear()
    assert ctl.stop()
    assert sent == [(b"TOGGLE_PUSHBACK", 0)]
    assert ctl.mode == ""
    assert not ctl.stop()
    assert sent == [(b"TOGGLE_PUSHBACK", 0)]


def test_stock_toggle_is_never_sent_for_an_unowned_gsx_push():
    ctl, sent, _clock = _unit()
    assert not ctl.stop(attached=True, wait=True)
    assert sent == []


def test_legacy_untracked_source_can_still_stop_physical_stock_push():
    ctl, sent, _clock = _unit()
    ctl.mode_tracked = False
    assert ctl.stop(attached=True)
    assert sent == [(b"TOGGLE_PUSHBACK", 0)]


def test_heading_refusal_keeps_the_active_push_owned_and_selects_once():
    ctl, sent, _clock = _unit()
    assert ctl.start("nose_right", 90.0, current_heading=45.0)
    sent.clear()
    ctl.note_refused(b"KEY_TUG_HEADING")
    # Unlike the old tug-event design, losing the steering event does not
    # mean the motion may never have started: the toggle already owns it.
    # Resetting the cooldown here is what invited the second, cancelling
    # toggle. The current correction is instead re-sent through the other
    # spelling immediately; waiting for the airframe to turn would leave a
    # straight push unsteered forever when the first write was the refused
    # one.
    assert ctl.sent_at != float("-inf")
    assert ctl.mode == "guided"
    assert sent == [(b"TUG_HEADING", _encoded(0.0))]

    ctl.note_refused(b"TUG_HEADING")
    assert sent == [(b"TUG_HEADING", _encoded(0.0)), (b"SELECT_1", 0)]
    ctl.note_refused(b"TUG_HEADING")
    assert sent == [(b"TUG_HEADING", _encoded(0.0)), (b"SELECT_1", 0)]


def test_toggle_start_refusal_tries_the_input_profile_alias_once():
    ctl, sent, _clock = _unit()
    assert ctl.start()
    assert ctl.mode == "toggle"
    sent.clear()
    ctl.note_refused(b"TOGGLE_PUSHBACK")
    assert sent == [(b"KEY_PUSHBACK_SET", 0)]
    assert ctl.mode == "toggle"


def test_toggle_stop_refusal_tries_the_alias_instead_of_losing_the_release():
    ctl, sent, _clock = _unit()
    assert ctl.start()
    assert ctl.stop()
    sent.clear()
    ctl.note_refused(b"TOGGLE_PUSHBACK")
    assert sent == [(b"KEY_PUSHBACK_SET", 0)]
    assert not ctl._stop_pending


def test_a_later_start_refusal_is_not_mistaken_for_the_finished_stop():
    """The stop's optimistic state is cleared as soon as its alias has been
    sent. Otherwise one stale latch makes a later start's refusal re-send
    the alias as though it were still releasing the old push."""
    ctl, sent, _clock = _unit()
    assert ctl.start()
    assert ctl.stop()
    ctl.note_refused(b"TOGGLE_PUSHBACK")
    assert not ctl._stop_pending

    # TOGGLE_PUSHBACK is already refused from the old stop, so the fresh
    # start goes out on the alias. When that alias is refused too, both
    # spellings are dead and the start must be reconciled as failed -- not
    # diverted through the finished stop's stale branch, which would leave
    # the failed start looking owned.
    sent.clear()
    assert ctl.start()
    assert sent == [(b"KEY_PUSHBACK_SET", 0)]
    sent.clear()
    ctl.note_refused(b"KEY_PUSHBACK_SET")
    assert sent == []
    assert ctl.mode == ""
    assert ctl.sent_at == float("-inf")


def test_positive_activity_disappearing_ends_guidance_without_retriggering():
    ctl, sent, clock = _unit()
    assert ctl.start("nose_right", 120.0, current_heading=90.0)
    clock[0] += 1.0
    assert ctl.guide(100.0, active=True)
    clock[0] += MsfsPushback.ACTIVITY_TIMEOUT_S + 0.1
    assert not ctl.guide(101.0, active=False)
    assert ctl.mode == ""
    event_count = len(sent)
    clock[0] += 10.0
    assert not ctl.guide(102.0, active=False)
    assert len(sent) == event_count


def test_straight_push_activity_is_tracked_even_without_guidance():
    """The unguided stock push needs the same external-end evidence: once a
    push that was alive has plainly ended, the release toggle must not be
    sent as a brand-new start."""
    ctl, sent, clock = _unit()
    assert ctl.start()
    assert ctl.mode == "toggle"
    clock[0] += 1.0
    assert not ctl.guide(90.0, active=True)   # straight, so nothing steers
    clock[0] += MsfsPushback.ACTIVITY_TIMEOUT_S + 0.1
    assert not ctl.guide(90.0, active=False)
    assert ctl.mode == ""
    sent.clear()
    assert not ctl.stop()
    assert sent == []


def test_source_pushback_activity_reads_state_and_only_backwards_motion():
    from types import SimpleNamespace

    from meridianatc.sim.source import SimConnectSource

    active = SimConnectSource._pushback_activity
    assert active(SimpleNamespace(pushback_wait=True, pushback_attached=False,
                                  pushback_state=3))
    assert active(SimpleNamespace(pushback_wait=False, pushback_attached=True,
                                  pushback_state=3))
    assert active(SimpleNamespace(pushback_wait=False, pushback_attached=False,
                                  pushback_state=0))
    assert not active(SimpleNamespace(pushback_wait=False, pushback_attached=False,
                                      pushback_state=3, on_ground=True,
                                      ground_speed_kt=0.0))
    moving = SimpleNamespace(
        pushback_wait=False, pushback_attached=False, pushback_state=3,
        on_ground=True, ground_speed_kt=1.0, heading_true=90.0,
        track_true=270.0)
    assert active(moving)
    moving.track_true = 90.0  # forward creep is not the pushback
    assert not active(moving)
