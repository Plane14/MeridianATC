"""Runtime-lane threading: telemetry, control cadence and source exclusion."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.config import Config
from meridianatc.sim.source import ManualSource, ReplayFrame, ReplaySource
from meridianatc.sim.state import AircraftState


def _runtime_engine():
    pytest = __import__("pytest")
    pytest.importorskip("scipy")
    from meridianatc.engine import Engine

    engine = Engine.__new__(Engine)
    engine.config = Config()
    engine.config.sim.poll_interval_s = 0.02
    engine._stop = threading.Event()
    engine._telemetry_thread = None
    engine._autonomous_thread = None
    engine._situation_thread = None
    engine._state_publish_lock = threading.Lock()
    engine._state_publication = 0
    engine.state = AircraftState(connected=True, source="manual")
    engine.source = ManualSource(AircraftState(connected=True, source="manual"))
    engine.autonomous_flight = None
    return engine


def test_refresh_state_consumes_published_telemetry_without_reading_the_source():
    engine = _runtime_engine()
    engine.source = SimpleNamespace(
        read=Mock(side_effect=AssertionError("must not read")))
    engine._telemetry_thread = Mock()
    engine._telemetry_thread.is_alive.return_value = True
    engine._reconcile_aircraft = Mock()
    published = AircraftState(connected=True, source="simconnect", latitude=43.21)
    engine._publish_state(published)

    assert engine.refresh_state() is published
    engine.source.read.assert_not_called()
    engine._reconcile_aircraft.assert_not_called()


def test_telemetry_lane_publishes_while_control_lane_ticks_independently():
    engine = _runtime_engine()
    ticks = 0
    ticked = threading.Event()

    class Controls:
        def tick(self):
            nonlocal ticks
            ticks += 1
            ticked.set()

    engine.autonomous_flight = Controls()
    engine._start_runtime_threads()
    try:
        assert ticked.wait(0.5)
        deadline = time.monotonic() + 0.5
        while engine._state_publication < 2 and time.monotonic() < deadline:
            time.sleep(0.005)
        assert engine._state_publication >= 2
        assert engine.runtime_threads()["telemetry"]
        assert engine.runtime_threads()["controls"]
    finally:
        engine._stop.set()
        engine._stop_runtime_threads()
    assert ticks >= 1
    assert not engine.runtime_threads()["telemetry"]
    assert not engine.runtime_threads()["controls"]


def test_autonomous_flight_opens_telemetry_at_control_cadence():
    """A quarter-second telemetry stream is a sample-and-hold helicopter
    loop: the live R22's yaw and vertical corrections were acting on stale
    attitude and rate evidence. The FO's twenty-hertz control cadence must
    have twenty-hertz measurements."""
    engine = _runtime_engine()
    engine.autonomous_flight = SimpleNamespace(enabled=False)
    engine.config.sim.poll_interval_s = 0.25
    engine.config.immersion.autonomous_flight = False
    assert engine._simulator_options()["poll_interval"] == 0.25
    assert engine._telemetry_interval() == pytest.approx(0.25)

    engine.config.immersion.autonomous_flight = True
    assert engine._simulator_options()["poll_interval"] == 0.05
    assert engine._telemetry_interval() == pytest.approx(0.05)

    # A panel engagement after startup is the same closed loop even before
    # the saved setting object has caught up with it.
    engine.config.immersion.autonomous_flight = False
    engine.autonomous_flight.enabled = True
    assert engine._telemetry_interval() == pytest.approx(0.05)


def test_manual_source_updates_are_serialized_against_reads():
    source = ManualSource()
    entered = threading.Event()
    finished = threading.Event()

    def writer():
        entered.set()
        source.update(latitude=12.5, com1_active=121.5)
        finished.set()

    with source._io_lock:
        thread = threading.Thread(target=writer)
        thread.start()
        assert entered.wait(0.5)
        time.sleep(0.03)
        assert not finished.is_set()
    thread.join(timeout=1.0)
    assert finished.is_set()
    state = source.read()
    assert state.latitude == 12.5
    assert state.com1_active == 121.5


def test_radio_writes_publish_replacements_instead_of_mutating_telemetry():
    engine = _runtime_engine()
    engine._text_lock = threading.Lock()
    before = engine.state

    ok, reason = engine.set_radio(121.5)
    assert (ok, reason) == (True, "")
    assert before.com1_active != 121.5
    assert engine.state is not before
    assert engine.state.com1_active == 121.5

    engine.source.set_com(118.0, radio=1, standby=True)
    engine._update_published_state(com1_standby=118.0)
    before_swap = engine.state
    ok, _ = engine.swap_radio(1)
    assert ok
    assert before_swap.com1_active == 121.5
    assert engine.state is not before_swap
    assert engine.state.com1_active == 118.0
    assert engine.state.com1_standby == 121.5

    before_squawk = engine.state
    ok, _ = engine.set_squawk("7000")
    assert ok
    assert before_squawk.transponder_code != "7000"
    assert engine.state is not before_squawk
    assert engine.state.transponder_code == "7000"


def test_director_axis_slew_is_time_based_not_tick_count_based(monkeypatch):
    import meridianatc.atc.ap as ap
    from meridianatc.atc.ap import FlightDirector
    clock = [100.0]
    monkeypatch.setattr(ap.time, "monotonic", lambda: clock[0])
    director = FlightDirector(None)

    assert director._slewing(b"ELEVATOR", 1.0) == 1.0
    director._axis_pos[b"ELEVATOR"] = 0.0
    clock[0] += 0.05
    assert director._slewing(b"ELEVATOR", 1.0) == pytest.approx(0.04)
    clock[0] += 0.05
    assert director._slewing(b"ELEVATOR", 1.0) == pytest.approx(0.08)
    clock[0] += 0.25
    assert director._slewing(b"ELEVATOR", 1.0) == pytest.approx(0.28)

def test_nested_session_begin_defers_fo_start_until_text_lock_unwinds():
    from meridianatc.engine import Engine

    engine = Engine.__new__(Engine)
    engine._text_lock = threading.RLock()
    engine._deferred_begin_lock = threading.Lock()
    engine._deferred_begin_flight = None
    session = object()
    engine._begin_session = lambda: session
    engine.autonomous_flight = Mock()

    with engine._text_lock:
        assert engine.begin_session() is session
        engine.autonomous_flight.begin_flight.assert_not_called()

    assert engine._deferred_begin_flight is session
    engine._start_deferred_autonomous()
    engine.autonomous_flight.begin_flight.assert_called_once_with(session)
    assert engine._deferred_begin_flight is None


def test_direct_session_begin_starts_fo_without_deferring():
    from meridianatc.engine import Engine

    engine = Engine.__new__(Engine)
    engine._text_lock = threading.RLock()
    engine._deferred_begin_lock = threading.Lock()
    engine._deferred_begin_flight = None
    session = object()
    engine._begin_session = lambda: session
    engine.autonomous_flight = Mock()

    assert engine.begin_session() is session
    engine.autonomous_flight.begin_flight.assert_called_once_with(session)
    assert engine._deferred_begin_flight is None


def test_stale_deferred_session_does_not_start_after_a_newer_one():
    from meridianatc.engine import Engine

    engine = Engine.__new__(Engine)
    engine._text_lock = threading.RLock()
    engine._deferred_begin_lock = threading.Lock()
    engine._deferred_begin_flight = None
    first, second = object(), object()
    sessions = iter((first, second))
    engine._begin_session = lambda: next(sessions)
    engine.autonomous_flight = Mock()

    with engine._text_lock:
        assert engine.begin_session() is first
    assert engine.begin_session() is second
    engine.autonomous_flight.begin_flight.assert_called_once_with(second)
    engine._deferred_begin_flight = first
    engine._deferred_begin_gen = 1
    engine._start_deferred_autonomous()
    engine.autonomous_flight.begin_flight.assert_called_once_with(second)


def test_telemetry_publishes_under_the_source_io_lock():
    engine = _runtime_engine()
    engine._source_io_lock = threading.RLock()
    engine._telemetry_interval = lambda: 0.01
    owned = []
    done = threading.Event()
    publish = engine._publish_state

    def observing_publish(state):
        owned.append(engine._source_io_lock._is_owned())
        publish(state)
        engine._stop.set()
        done.set()

    engine._publish_state = observing_publish
    thread = threading.Thread(target=engine._telemetry_loop, daemon=True)
    thread.start()
    thread.join(timeout=2.0)
    assert done.is_set()
    assert owned == [True]


def test_adopted_simulator_swaps_source_and_first_officer_under_control_lock(
        monkeypatch):
    pytest.importorskip("scipy")
    import meridianatc.engine.sim_link as sim_link_module

    class LockSpy:
        def __init__(self):
            self.held = False

        def __enter__(self):
            self.held = True

        def __exit__(self, *exc):
            self.held = False

    engine = _runtime_engine()
    engine._source_io_lock = threading.RLock()
    engine.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_flight=False))
    control_lock = LockSpy()
    auto = SimpleNamespace(_control_lock=control_lock, sim=engine.source)
    engine.autonomous_flight = auto
    previous = engine.source
    closed_under_lock = []
    previous.close = lambda: closed_under_lock.append(control_lock.held)
    candidate = SimpleNamespace(
        read=lambda: AircraftState(connected=True, source="simconnect",
                                   latitude=12.0),
        close=Mock())
    engine._detach_simulator_integrations = Mock()
    engine.emit = Mock()
    engine.attach_lvar_bridge = Mock()
    engine.attach_simulator_traffic = Mock(return_value=False)
    engine.open_simulator_frequencies = Mock()
    engine._reset_caches_for_source = Mock()
    monkeypatch.setattr(sim_link_module.simspace, "attach", Mock())

    assert engine._adopt_simulator(candidate)
    assert engine.source is candidate
    assert auto.sim is candidate
    assert closed_under_lock == [True]
    assert engine.state.latitude == 12.0


def test_stopped_engine_prepares_a_fresh_pool_for_restart():
    from meridianatc.engine import Engine

    engine = Engine.__new__(Engine)
    engine._shutdown_lock = threading.Lock()
    engine._shutdown_done = True
    old_pool = engine._io_pool = Mock()
    engine._prepare_for_start()
    assert engine._shutdown_done is False
    old_pool.shutdown.assert_called_once_with(wait=False, cancel_futures=True)
    assert engine._io_pool is not old_pool
    engine._io_pool.shutdown(wait=False)


def test_replay_source_has_the_radio_writing_surface():
    source = ReplaySource([ReplayFrame(0.0, {"com1_active": 121.5})])
    assert source.connect()
    assert source.set_com(118.5, radio=2, standby=True)
    assert source.swap_com(2)
    assert source.read().com2_active == 118.5
    assert source.set_nav(110.5)
    assert source.set_adf(343.0)
    assert source.set_squawk("4271")
    state = source.read()
    assert state.nav1_freq == 110.5
    assert state.adf1_freq_khz == 343.0
    assert state.transponder_code == "4271"
    assert source.loaded_flight_plan() is None
    assert source.request_flight_plan() is False
    assert source.load_fms_plan(None) is False
    assert source.pushback() is False

