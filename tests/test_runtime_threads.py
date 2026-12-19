"""Runtime-lane threading: telemetry, control cadence and source exclusion."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.config import Config
from meridianatc.sim.source import ManualSource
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

