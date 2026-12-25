"""The airframe learning: trims, scales and polarities, kept per model."""

from __future__ import annotations

import pytest

from meridianatc.atc import adaptation
from meridianatc.atc.adaptation import Adaptation, AdaptivePid, for_aircraft
from meridianatc.atc.control import Pid, PidTerms


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def step(self, dt):
        self.t += dt


@pytest.fixture(autouse=True)
def clean_store():
    adaptation.reset()
    yield
    adaptation.reset()


def test_trim_learned_then_preloaded():
    # What a loop converges to is written down on reset, and the next
    # loop on the same channel opens there rather than at zero.
    adapt = Adaptation()
    pid = AdaptivePid("collective", adapt,
                      PidTerms(kp=0.1, ki=0.5, low=0.0, high=1.0),
                      clock=Clock())
    pid.reset(output=0.4)
    for _ in range(40):
        pid.update(0.0, dt=0.25)
    pid.reset()                      # converged output is learned
    assert adapt.trim("collective") > 0.0
    second = AdaptivePid("collective", adapt,
                         PidTerms(kp=0.1, ki=0.5, low=0.0, high=1.0),
                         clock=Clock())
    # The learned trim preloads the integrator, not the output: a
    # caller's bumpless transfer still wins, and the first update opens
    # near the trim rather than at zero.
    assert second.output is None
    assert second.update(0.0, dt=0.25) == pytest.approx(
        adapt.trim("collective"), abs=0.05)


def test_throttle_power_is_never_learned_as_a_trim():
    """LECO RNAV-A live: the King Air's 80 per cent level/intercept power
    was remembered as though it were rigging, then carried into the circling
    approach. Required throttle is contextual -- speed, height,
    configuration and vertical profile -- so only this pass's integrator may
    find it; nothing is written down or preloaded."""
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, ki=0.5, low=0.0, high=1.0),
                      clock=Clock())
    pid.reset(output=0.8)
    for _ in range(20):
        pid.update(0.0, dt=0.25)
    pid.reset()
    assert adapt.trim("throttle") == 0.0
    second = AdaptivePid("throttle", adapt,
                         PidTerms(kp=0.1, ki=0.5, low=0.0, high=1.0),
                         clock=Clock())
    assert second.update(0.0, dt=0.25) == pytest.approx(0.0)


def test_a_non_learning_pass_is_not_written_down_as_trim():
    """The rotorcraft cascade uses some PIDs as shaping elements and marks
    them non-learning. Their synthetic errors must not become the model's
    remembered trim at the next phase boundary."""
    adapt = Adaptation()
    pid = AdaptivePid("collective", adapt,
                      PidTerms(kp=0.1, ki=0.5, low=0.0, high=1.0),
                      clock=Clock())
    pid.reset(output=0.4)
    for _ in range(20):
        pid.update(0.0, dt=0.25, learn=False)
    pid.reset()
    assert adapt.trim("collective") == 0.0


def test_gain_grows_when_saturated_and_unanswered():
    adapt = Adaptation()
    pid = AdaptivePid("collective", adapt,
                      PidTerms(kp=1.0, deadband=1.0, low=0.0, high=1.0),
                      clock=Clock())
    # Pinned on the clamp with a big error for longer than the wait.
    for _ in range(40):
        pid.update(50.0, dt=0.25)
    assert adapt.scale("collective") > 1.0
    assert pid.terms.kp == pytest.approx(1.0 * adapt.scale("collective"))



def test_a_deadband_crossing_is_not_trim_until_the_loop_settles():
    """A hunting lever passes through the speed window twice a porpoise.
    Neither crossing is the resting power; only a output held inside the
    deadband, off the clamps, is allowed into the persistent trim."""
    adapt = Adaptation()
    pid = AdaptivePid("collective", adapt,
                      PidTerms(kp=0.1, ki=0.5, deadband=0.5,
                               low=0.0, high=1.0),
                      clock=Clock())
    pid.reset(output=0.8)
    for _ in range(4):                  # one second: a crossing, not trim
        pid.update(0.0, dt=0.25)
    pid.reset()
    assert adapt.trim("collective") == pytest.approx(0.0)
    pid.reset(output=0.8)
    for _ in range(16):                 # four settled seconds is trim
        pid.update(0.0, dt=0.25)
    pid.reset()
    assert adapt.trim("collective") > 0.0


def test_integral_gain_does_not_grow_against_a_hard_clamp():
    """The live SR22 store reached 2.5x throttle and taxi gains because a
    lever pinned at its physical stop was misread as under-gain. More gain
    cannot create authority past the clamp; it only makes recovery hunt."""
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=1.0, ki=0.2, deadband=1.0,
                               low=0.0, high=1.0),
                      clock=Clock())
    for _ in range(40):
        pid.update(50.0, dt=0.25)
    assert adapt.scale("throttle") == pytest.approx(1.0)


def test_saturation_while_the_error_closes_is_not_unanswered():
    """A clamped lever cannot press harder this instant. If the error is
    already shrinking, calling the loop under-gained merely teaches the
    next unsaturated second to overshoot -- the taxi lever's learned
    scale hitting its stop was that verdict repeated."""
    adapt = Adaptation()
    pid = AdaptivePid("collective", adapt,
                      PidTerms(kp=1.0, deadband=1.0, low=0.0, high=1.0),
                      clock=Clock())
    for i in range(40):
        pid.update(max(2.0, 50.0 - i), dt=0.25)
    assert adapt.scale("collective") == pytest.approx(1.0)


def test_gain_shrinks_when_the_loop_chases_itself():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, deadband=0.5, low=-1.0, high=1.0),
                      clock=Clock())
    # An error that flips sign under a working lever, four times a second,
    # without touching the clamps: the loop is chasing itself.
    for i in range(80):
        pid.update(8.0 if i % 2 else -8.0, dt=0.25)
    assert adapt.scale("throttle") < 1.0


def test_disabled_store_is_a_plain_pid():
    adapt = Adaptation(enabled=False)
    adapt.learn_trim("collective", 0.9)
    adapt.learn_scale("throttle", 2.0)
    assert adapt.trim("collective") == 0.0
    assert adapt.scale("throttle") == 1.0
    pid = AdaptivePid("collective", adapt,
                      PidTerms(kp=0.5, ki=0.4, low=0.0, high=1.0),
                      clock=Clock())
    plain = Pid(PidTerms(kp=0.5, ki=0.4, low=0.0, high=1.0), clock=Clock())
    assert pid.update(10.0, dt=0.5) == plain.update(10.0, dt=0.5)


def test_sign_votes_are_kept():
    adapt = Adaptation()
    assert adapt.sign("steer") == 0
    for _ in range(5):
        adapt.vote("steer", -1)
    assert adapt.sign("steer") == -1
    adapt.learn_votes("steer", 3)    # the flip's reseed
    assert adapt.sign("steer") == 1


def test_store_round_trip(tmp_path, monkeypatch):
    monkeypatch.setattr(adaptation, "_store_path",
                        lambda: tmp_path / "control_adaptations.json")
    found = for_aircraft("Add-on A320", "A320")
    found.learn_trim("collective", 0.33)
    found.learn("steer.authority", 42.0)
    adaptation.save(force=True)
    adaptation.reset()
    again = for_aircraft("Add-on A320", "A320")
    assert again.trim("collective") == pytest.approx(0.33)
    assert again.value("steer.authority") == pytest.approx(42.0)


def test_pre_fix_scale_and_authority_evidence_is_not_carried_forward():
    """Stores written before the measurement fixes can contain the exact
    maxed scales, weave-measured authorities and porpoise-crossing trims
    that made ground handling and speed control worse. The migration keeps
    safe memory -- control polarity and measured authorities not tainted by
    the weave -- but lets gains, trims and steering authority be measured
    cleanly again."""
    old = Adaptation.from_dict({
        "trims": {"throttle": 0.33},
        "scales": {"taxi": 2.5, "throttle": 2.5},
        "signs": {"steer": 4},
        "values": {"steer.flip": 0.0, "steer.authority": 14.0,
                   "steer.authority.3": 5.0, "taxi.breakaway": 0.3,
                   "rotate.pitch": 16.3},
    })
    assert old.trim("throttle") == pytest.approx(0.0)
    assert old.signs["steer"] == 4
    assert old.scales == {}
    assert old.value("steer.authority") == 0.0
    assert old.value("steer.authority.3") == 0.0
    assert old.value("steer.flip") == 0.0
    assert old.value("taxi.breakaway") == pytest.approx(0.3)
    assert old.value("rotate.pitch") == 0.0


def test_same_type_different_titles_learn_apart():
    one = for_aircraft("Add-on A320 X", "A320")
    two = for_aircraft("Add-on A320 Y", "A320")
    one.learn_trim("collective", 0.9)
    assert two.trim("collective") == 0.0
    # And a model with no title still learns, by its type.
    typed = for_aircraft("", "B738")
    typed.learn_trim("collective", 0.7)
    assert for_aircraft("", "B738").trim("collective") == pytest.approx(0.7)


def test_legacy_type_learning_seeds_each_title_without_sharing():
    legacy = for_aircraft("", "A320")
    legacy.learn_trim("collective", 0.9)
    one = for_aircraft("Add-on A320 X", "A320")
    two = for_aircraft("Add-on A320 Y", "A320")
    assert one.trim("collective") == pytest.approx(0.9)
    assert two.trim("collective") == pytest.approx(0.9)
    one.learn_trim("collective", 0.2)
    assert two.trim("collective") == pytest.approx(0.9)
    assert legacy.trim("collective") == pytest.approx(0.9)


def test_oscillation_verdict_beats_saturation():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=2.0, deadband=0.5, low=-1.0, high=1.0),
                      clock=Clock())
    # An error swinging fast enough to pin the lever on the rails both
    # ways is oscillating, not under-gained: it must not grow the gain.
    for i in range(80):
        pid.update(8.0 if i % 2 else -8.0, dt=0.25)
    assert adapt.scale("throttle") < 1.0


def test_bump_gap_leaves_the_loop_alone():
    adapt = Adaptation()
    pid = AdaptivePid("collective", adapt,
                      PidTerms(kp=1.0, deadband=1.0, low=0.0, high=1.0),
                      clock=Clock())
    clock = pid._clock
    pid._bump(adaptation.SCALE_UP, clock())
    pid._bump_t = clock()              # just bumped: the gap is open
    after = adapt.scale("collective")
    # Saturated evidence inside the gap does not bump again.
    for _ in range(20):
        clock.step(0.25)
        pid.update(50.0, dt=0.25)
    assert adapt.scale("collective") == pytest.approx(after)


def test_bump_rescales_the_integrator_not_the_lever():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, ki=0.5, low=0.0, high=1.0),
                      clock=Clock())
    for _ in range(40):
        pid.update(1.0, dt=0.25)
    ki_i = pid._i * pid.terms.ki
    pid._bump(adaptation.SCALE_DOWN, pid._clock())
    assert pid._i * pid.terms.ki == pytest.approx(ki_i)


def test_reset_clears_oscillation_evidence():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, deadband=0.5, low=-1.0, high=1.0),
                      clock=Clock())
    # Four flips: short of the oscillation verdict -- evidence on the
    # tally that has not yet acted.
    for i in range(5):
        pid.update(8.0 if i % 2 else -8.0, dt=0.25)
    assert pid._flips
    assert adapt.scale("throttle") == pytest.approx(1.0)
    pid.reset(output=0.5)
    assert not pid._flips
    assert pid._sat_t == 0.0
    # The old phase's flips cannot trigger a bump in the new one.
    for _ in range(6):
        pid.update(5.0, dt=0.25)
    assert adapt.scale("throttle") == pytest.approx(1.0)


def test_effort_firms_or_softens_a_pass():
    terms = PidTerms(kp=0.1, low=-2.0, high=2.0)
    firm = Pid(terms, clock=Clock())
    soft = Pid(terms, clock=Clock())
    assert firm.update(5.0, dt=0.25, effort=1.5) == pytest.approx(0.75)
    assert soft.update(5.0, dt=0.25, effort=0.5) == pytest.approx(0.25)
    # The ask is bounded: absurd effort is clamped, not trusted.
    assert firm.update(5.0, dt=0.25, effort=9.0) == pytest.approx(1.25)
    # The integrator never carries the press: the trim a firmer pass
    # winds is the same one a neutral pass would.
    integ = Pid(PidTerms(ki=0.5, low=-2.0, high=2.0), clock=Clock())
    assert integ.update(5.0, dt=0.25, effort=2.0) == pytest.approx(0.625)


def test_assist_does_not_press_on_its_first_error_sample():
    """The first error only establishes what the loop is looking at. Treating
    it as an error that has already refused to close makes every new phase
    open with a harder hand than the tuned loop asked for."""
    adapt = Adaptation()
    terms = PidTerms(kp=0.1, deadband=0.5, low=-2.0, high=2.0)
    pid = AdaptivePid("throttle", adapt, terms, clock=Clock())
    plain = Pid(terms, clock=Clock())
    assert pid.update(8.0, dt=0.25) == pytest.approx(
        plain.update(8.0, dt=0.25))
    assert pid._assist == pytest.approx(1.0)


def test_assist_presses_while_the_error_is_not_coming_in():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, deadband=0.5, low=-2.0, high=2.0),
                      clock=Clock())
    # An error holding its own for seconds: the pass presses harder
    # each tick, leaning in long before the saturation verdict could.
    first = pid.update(8.0, dt=0.25)
    last = first
    for _ in range(24):
        last = pid.update(8.0, dt=0.25)
    assert pid._assist > 1.0
    assert last > first


def test_assist_softens_as_the_error_collapses():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, deadband=0.5, low=-2.0, high=2.0),
                      clock=Clock())
    for _ in range(12):
        pid.update(8.0, dt=0.25)           # build the trailing reference
    outs = [pid.update(1.0, dt=0.25) for _ in range(6)]
    assert pid._assist < 1.0
    assert outs[0] > outs[-1]              # easing off, not stepping off
    assert outs[-1] < 0.1                  # softer than the plain pass


def test_assist_softens_on_an_error_reversal():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, deadband=0.5, low=-2.0, high=2.0),
                      clock=Clock())
    for _ in range(12):
        pid.update(8.0, dt=0.25)
    before = pid._assist
    for _ in range(4):
        pid.update(-8.0, dt=0.25)
    # The pass must not press harder into the overshoot merely because
    # the new error is as large as the one just corrected.
    assert pid._assist < before

def test_assist_comes_home_when_there_is_nothing_to_press():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, deadband=0.5, low=-2.0, high=2.0),
                      clock=Clock())
    for _ in range(12):
        pid.update(8.0, dt=0.25)
    for _ in range(40):
        pid.update(0.1, dt=0.25)           # inside the deadband: settled
    assert pid._assist == pytest.approx(1.0)


def test_assist_leaves_a_dead_tick_alone():
    adapt = Adaptation()
    pid = AdaptivePid("throttle", adapt,
                      PidTerms(kp=0.1, deadband=0.5, low=-2.0, high=2.0),
                      clock=Clock())
    pid.update(8.0, dt=0.25)
    before = pid._assist
    pid.update(8.0, dt=60.0)               # a resumed tick, not a held one
    assert pid._assist == before


def test_a_malformed_entry_does_not_discard_the_rest_of_the_store():
    got = adaptation.Adaptation.from_dict({
        "schema": adaptation.STORE_SCHEMA,
        "trims": {"collective": 0.42, "bad": "not-a-number"},
        "scales": {"steer": 1.4, "bad": None},
        "signs": {"steer": -3, "bad": "x"},
        "values": {"steer.authority": 2.0, "bad": float("nan")},
    })
    assert got.trim("collective") == pytest.approx(0.42)
    assert got.scale("steer") == pytest.approx(1.4)
    assert got.sign("steer") == -1
    assert got.value("steer.authority") == pytest.approx(2.0)
    assert "bad" not in got.trims
    assert "bad" not in got.scales
    assert "bad" not in got.signs
    assert "bad" not in got.values


def test_learned_trim_preload_never_pre_winds_past_the_output_clamp():
    store = adaptation.Adaptation()
    store.learn_trim("collective", 3.0)
    pid = adaptation.AdaptivePid(
        "collective", store,
        adaptation.PidTerms(kp=0.01, ki=0.02, low=0.0, high=1.0),
        clock=Clock())
    pid.reset()
    assert pid._i <= 1.0 / 0.02


def test_vertical_path_correction_is_never_learned_as_a_trim():
    """LOWI/C90 live: a vertical-path correction of +126 fpm learned on
    one flight was preloaded into the next and helped drive the final's
    porpoise. Unlike a lever, this correction is zero when the path error
    is zero, so it has no trim to remember."""
    adapt = Adaptation()
    terms = PidTerms(kp=0.7, ki=0.02, deadband=15.0,
                     low=-400.0, high=350.0)
    pid = AdaptivePid("vertical", adapt, terms, clock=Clock())
    pid.reset(output=120.0)
    for _ in range(20):
        pid.update(0.0, dt=0.25)
    pid.reset()
    assert adapt.trim("vertical") == 0.0
    second = AdaptivePid("vertical", adapt, terms, clock=Clock())
    assert second.update(0.0, dt=0.25) == pytest.approx(0.0)


def test_stored_trimless_channel_trims_are_discarded():
    got = adaptation.Adaptation.from_dict({
        "schema": adaptation.STORE_SCHEMA,
        "trims": {"vertical": 126.0, "throttle": 0.8,
                  "collective": 0.4},
    })
    assert got.trim("vertical") == 0.0
    assert got.trim("throttle") == 0.0
    assert got.trim("collective") == pytest.approx(0.4)
