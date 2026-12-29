"""A bare frequency-change release must move COM1 somewhere useful."""

from __future__ import annotations

from types import SimpleNamespace

from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous.radios import RadiosMixin
from meridianatc.atc.session import Phase
from meridianatc.engine.handoff_cpdlc import HandoffCpdlcMixin


def _station(mhz, position, ident="LEGT", callsign="Getafe Approach"):
    return SimpleNamespace(
        mhz=mhz, position=position, ident=ident, callsign=callsign)


class _Navdb:
    def __init__(self, rows_by_ident, centre):
        self.rows_by_ident = rows_by_ident
        self.centre = centre

    def nearest_airports(self, lat, lon, limit=5, max_nm=60.0, **kw):
        return [(SimpleNamespace(ident=ident), 5.0)
                for ident in self.rows_by_ident][:limit]

    def stations(self, ident):
        return self.rows_by_ident.get(ident, ())

    def center_station(self, lat, lon, altitude_ft=0.0):
        return self.centre


class _Brain:
    def staffed(self, station):
        return True


def _fo(rows, centre, active=118.7, kind="frequency_change"):
    fo = RadiosMixin()
    fo.navdb = _Navdb(rows, centre)
    fo.brain = _Brain()
    fo.state = AutonomousState()
    session = SimpleNamespace(
        last_instruction=SimpleNamespace(kind=kind))
    state = SimpleNamespace(
        latitude=40.3, longitude=-3.8, altitude_ft=2500.0,
        com1_active=active)
    return fo, state, session


def test_frequency_change_release_prefers_nearby_terminal_radar():
    approach = _station(127.1, "APP")
    centre = _station(118.275, "CTR", "LECM", "Madrid Control")
    fo, state, session = _fo({"LEGT": [approach]}, centre)

    assert fo._frequency_change_claim(state, session) is approach


def test_frequency_change_release_uses_the_enroute_sector_without_terminal_radar():
    centre = _station(118.275, "CTR", "LECM", "Madrid Control")
    fo, state, session = _fo({}, centre)

    assert fo._frequency_change_claim(state, session) is centre


def test_frequency_change_release_never_reselects_the_active_channel():
    approach = _station(127.1, "APP")
    centre = _station(118.275, "CTR", "LECM", "Madrid Control")
    fo, state, session = _fo({"LEGT": [approach]}, centre, active=127.1)

    assert fo._frequency_change_claim(state, session) is centre


def test_frequency_change_release_choice_is_latched_after_retuning():
    approach = _station(127.1, "APP")
    centre = _station(118.275, "CTR", "LECM", "Madrid Control")
    fo, state, session = _fo({"LEGT": [approach]}, centre, active=127.1)

    assert fo._frequency_change_claim(state, session) is centre
    state.com1_active = centre.mhz

    assert fo._frequency_change_claim(state, session) is centre


def test_other_instructions_do_not_create_a_release_claim():
    approach = _station(127.1, "APP")
    centre = _station(118.275, "CTR", "LECM", "Madrid Control")
    fo, state, session = _fo({"LEGT": [approach]}, centre, kind="handoff")

    assert fo._frequency_change_claim(state, session) is None


def test_controlled_departure_falls_back_to_nearby_terminal_radar():
    approach = _station(127.1, "APP")
    current = _station(118.7, "TWR", "LECU", "Madrid Tower")
    engine = HandoffCpdlcMixin()
    engine.navdb = SimpleNamespace(
        nearest_airports=lambda lat, lon, limit=5, max_nm=60.0: [
            (SimpleNamespace(ident="LEGT", lat=lat, lon=lon), 5.0)],
        airport=lambda ident: SimpleNamespace(ident=ident, lat=40.3, lon=-3.8))
    engine.brain = SimpleNamespace(
        controller_at=lambda ident, position, runway="": approach
        if (ident, position) == ("LEGT", "APP") else None)
    state = SimpleNamespace(
        has_position=True, latitude=40.3, longitude=-3.8, altitude_ft=2500.0,
        distance_to=lambda lat, lon: 5.0)
    session = SimpleNamespace(phase=Phase.DEPARTURE, destination=None)

    assert engine._departure_fallback(state, session, current) is approach


def test_pass_to_uses_fallback_instead_of_a_bare_release():
    centre = _station(118.275, "CTR", "LECM", "Madrid Control")
    current = _station(118.7, "TWR", "LECU", "Madrid Tower")
    engine = HandoffCpdlcMixin()
    engine.brain = SimpleNamespace(controller_at=lambda *a, **kw: None)
    passed = []
    engine._pass_to_station = lambda session, station, nxt, **kw: passed.append(nxt)

    engine._pass_to(SimpleNamespace(), current, "DEP", "APP", fallback=centre)

    assert passed == [centre]
