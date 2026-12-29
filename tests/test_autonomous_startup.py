"""The asynchronous simulator link must not condemn autonomous flight.

The engine's session begins before X-Plane or MSFS has answered its
first read: the state those first seconds is the manual placeholder the
position is held with. That placeholder is not a simulator and cannot
say what one can do -- a ``begin_flight`` or a tick that read it as
"this source cannot be flown" disabled the first officer permanently,
and worse, rewrote the user's own setting so the link's recovery path
never re-engaged either. The autonomous flight simply never started on
a cold boot. These tests pin the race shut.
"""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.config import Config
from meridianatc.sim.state import AircraftState


def _machine(sim_enabled=True, autonomous=True, sim=None):
    from meridianatc.atc.autonomous import create_autonomous_flight
    config = Config()
    config.sim.enabled = sim_enabled
    config.immersion.autonomous_flight = autonomous
    state = AircraftState(source="manual", connected=True, on_ground=True)
    fo = create_autonomous_flight(
        config, Mock(), sim, None, Mock(), Mock(),
        lambda: state, Mock(), use_route=None)
    return fo, config


def _session():
    return SimpleNamespace(
        departure=None, destination=None,
        aircraft=SimpleNamespace(type_code="BE58"),
        phase=None, cleared_takeoff=False, lined_up=False,
        ifr=False, callsign=None, profile=SimpleNamespace(airliner=False),
        cruise_altitude_ft=0, initial_altitude_ft=0,
        assigned_heading=None, assigned_altitude_ft=0, assigned_speed_kt=0)


def test_the_manual_placeholder_does_not_disable_the_first_officer():
    fo, config = _machine(sim_enabled=True, autonomous=True)
    fo.begin_flight(_session())
    assert fo.enabled
    assert config.immersion.autonomous_flight


def test_the_tick_waits_out_the_placeholder():
    fo, config = _machine(sim_enabled=True, autonomous=True)
    fo.begin_flight(_session())
    fo.tick()
    assert fo.enabled
    assert config.immersion.autonomous_flight


def test_no_sim_mode_still_says_autonomous_is_unavailable():
    # ``--no-sim`` is a manual aeroplane for good: nothing is coming,
    # and the pilot setting the machine up should hear why it will not
    # fly rather than have it wait silently for ever.
    fo, config = _machine(sim_enabled=False, autonomous=True)
    fo.begin_flight(_session())
    assert not fo.enabled


def test_a_new_begin_releases_overrides_a_dead_owner_left_latched():
    """X-Plane's override flags live in the simulator, not the backend
    process. A killed owner's last stick position must not become the
    next flight's hidden initial control state."""
    sim = Mock()
    fo, _config = _machine(sim=sim)

    fo.begin_flight(_session())

    sim.release_overrides.assert_called_once_with()


def test_a_capable_simulator_state_never_trips_the_guard():
    fo, config = _machine(sim_enabled=True, autonomous=True)
    capable = AircraftState(source="xplane", connected=True, on_ground=True)
    assert not fo._waiting_for_simulator(capable)
    manual = AircraftState(source="manual", connected=True)
    assert fo._waiting_for_simulator(manual)


def test_wrong_pavement_flags_another_strip_but_not_the_reciprocal():
    """The line-up guard: cleared for 24 but physically entering the
    15/33 strip is the incursion to stop short of; being on 06 -- the
    same strip as 24 -- is not."""
    fo, _config = _machine()
    airport = SimpleNamespace(ident="KMVY")
    session = _session()
    session.departure = airport
    session.departure_runway = "24"
    fo.session = session
    state = SimpleNamespace(has_position=True, latitude=41.39,
                            longitude=-70.61, heading_true=221.0)
    fo.navdb = Mock()
    fo.navdb.runway_at.return_value = "15"
    assert fo._wrong_pavement(state) == "15"
    # A granted crossing makes the crossed strip legal pavement even
    # when ``runway_at`` names its reciprocal end.
    session.cleared_runway = "33"
    assert fo._wrong_pavement(state) == ""
    session.cleared_runway = ""
    # The reciprocal end of the assigned strip is the same pavement.
    fo.navdb.runway_at.return_value = "06"
    assert fo._wrong_pavement(state) == ""
    # The assigned end itself, and no pavement at all, are both fine.
    fo.navdb.runway_at.return_value = "24"
    assert fo._wrong_pavement(state) == ""
    fo.navdb.runway_at.return_value = ""
    assert fo._wrong_pavement(state) == ""
