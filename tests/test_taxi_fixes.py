"""Regression tests for live taxiing, braking, line_up, and tailwheel fixes."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc import tailwheel
from meridianatc.atc.autonomous import AutonomousPhase
from meridianatc.atc.autonomous.ground_control import GroundControlMixin
from meridianatc.atc.autonomous.loop import LoopMixin
from meridianatc.atc.autonomous.taxi import TaxiMixin
from meridianatc.sim.state import AircraftState


class _DummyGround(GroundControlMixin, TaxiMixin):
    pass


def _make_taxi_fo():
    fo = _DummyGround()
    fo.director = Mock()
    fo.state = SimpleNamespace(
        runway_width_ft=200.0,
        runway_heading=240.0,
        turn_commit=0,
        push_failed=False,
    )
    fo._bars_stop_m = lambda: 25.0
    fo._ground_brake = Mock()
    return fo


def test_stop_applies_strong_braking_and_resets_stuck_probe():
    fo = _make_taxi_fo()
    fo._ground_still_since = 100.0
    fo._stuck_probe_level = 3
    fo._unstick_roll_since = 50.0
    fo._rolling_stop_since = time.monotonic()

    state = AircraftState(on_ground=True, ground_speed_kt=8.0, surface_type=0)
    fo._stop(state)
    assert fo._ground_still_since == 0.0
    assert fo._stuck_probe_level == 0
    assert fo._unstick_roll_since == 0.0
    press = fo.director.brakes.call_args.args[0]
    assert press >= 0.65

    # After 3 s still rolling, escalate to full braking.
    fo._rolling_stop_since = time.monotonic() - 4.0
    fo._stop(state)
    assert fo.director.brakes.call_args.args[0] == 1.0


def test_stop_skips_wheel_brakes_on_water():
    fo = _make_taxi_fo()
    fo._stop(AircraftState(on_ground=True, ground_speed_kt=6.0, surface_type=2))
    fo.director.brakes.assert_not_called()
    fo._ground_brake.assert_not_called()


def test_lineup_steer_brakes_on_overspeed():
    fo = _make_taxi_fo()
    fo._prop_levers = Mock()
    fo._turn_rate = lambda _h: 0.0
    fo._stuck_probe = lambda *_a: 0
    fo._steer_lead = lambda err, _rate: err
    fo._yaw_authority_at = lambda _gs: 30.0
    fo._ground_steer_limit = lambda _s: 0.5
    fo._pedal_dir = lambda: 1.0
    fo._pedal_check = Mock()
    fo._slew_lever = lambda v, **_k: v
    fo._last_lever = 0.0
    fo._pedal_out = 0.0
    fo._use_pids = False
    fo.state.runway_heading = 240.0
    fo._aircraft_class = "turboprop_twin"

    fo._lineup_steer(AircraftState(
        on_ground=True, heading_true=240.0, ground_speed_kt=25.0, surface_type=0,
    ), correction_deg=0.0)
    assert fo.director.brakes.call_args.args[0] > 0.3


def test_lineup_runs_at_fast_cadence_even_with_empty_sub():
    class DummyLoop(LoopMixin):
        pass

    loop = DummyLoop()
    loop.ACTION_INTERVAL = 1.0
    loop.state = SimpleNamespace(phase=AutonomousPhase.LINE_UP, sub="")
    assert loop._action_interval() == 0.25
    loop.state.sub = "backtrack"
    assert loop._action_interval() == 0.25
    loop.state.sub = "turn_out"
    assert loop._action_interval() == 0.25


def test_clear_of_runway_accounts_for_wide_runway_and_bars():
    fo = _make_taxi_fo()
    # 200 ft runway -> 30.48 m half width + 25 m bars = 55.48 m (> 30 m).
    assert fo._clear_of_runway_m() > 50.0


def test_tigerair_a320_not_misclassified_as_castoring_nosewheel():
    assert tailwheel.is_castoring(SimpleNamespace(
        type_code="A320", title="Tigerair A320", engine_type=1,
    )) is False
    assert tailwheel.is_castoring(SimpleNamespace(
        type_code="AA5", title="Grumman Tiger", engine_type=0,
    )) is True


def test_a_fast_aircraft_crossing_the_bars_radius_is_not_at_the_hold():
    """The KMVY premature promotion: the session became HOLDING_SHORT
    while the aeroplane was still taxiing at 11 kt over a hundred metres
    from the connector, the autonomous layer transitioned on the spot,
    and the aeroplane stopped far short of the bars -- the paved entry
    the line-up was then owed never existed."""
    from meridianatc.engine.ground_service import GroundServiceMixin

    class Bare(GroundServiceMixin):
        pass

    svc = Bare()
    # KMVY runway 6 geometry, reproduced: the connector starts at the
    # taxiway end; the aeroplane is inside the 0.06 nm radius both times.
    lineup = [(41.38627, -70.61860), (41.38672, -70.61929),
              (41.38699, -70.61898)]
    session = SimpleNamespace(
        lineup_path=list(lineup), departure_runway="6",
        departure=None, runway_crossing_ahead=None,
    )
    svc._runway_crossing_ahead = lambda _s: False
    near = dict(latitude=41.38650, longitude=-70.61800, on_ground=True)
    fast = AircraftState(ground_speed_kt=11.0, **near)
    slow = AircraftState(ground_speed_kt=2.5, **near)
    parked = AircraftState(ground_speed_kt=0.0, **near)
    far = AircraftState(latitude=41.38750, longitude=-70.61650,
                        on_ground=True, ground_speed_kt=0.0)

    assert svc._reached_the_holding_point(fast, session) is False
    assert svc._reached_the_holding_point(slow, session) is True
    assert svc._reached_the_holding_point(parked, session) is True
    assert svc._reached_the_holding_point(far, session) is False
