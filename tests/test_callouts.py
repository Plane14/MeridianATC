"""First-officer stabilized-approach deviation callouts."""

from types import SimpleNamespace

from meridianatc.atc.callouts import Callouts, Situation
from meridianatc.atc.vspeeds import Speeds


def _state(ias):
    return SimpleNamespace(
        on_ground=False, altitude_agl_ft=700.0, vertical_speed_fpm=-700.0,
        bank_deg=5.0, indicated_airspeed_kt=ias, altitude_ft=5000.0,
        ap_airspeed_kt=0.0)


def _situation():
    return Situation(aircraft_class="airliner", rules="ifr",
                     speeds=Speeds(vr=140.0, vapp=140.0),
                     assigned_altitude_ft=0.0, leg="final")


def test_speed_call_is_fast_plus_ten_or_slow_minus_five():
    calls = Callouts()
    assert not calls._deviations(None, _state(149.0), _situation())
    calls = Callouts()
    assert calls._deviations(None, _state(151.0), _situation())[0].cue == "speed"
    calls = Callouts()
    assert not calls._deviations(None, _state(136.0), _situation())
    calls = Callouts()
    assert calls._deviations(None, _state(134.0), _situation())[0].cue == "speed"


def test_altitude_deviation_uses_the_three_hundred_foot_standard():
    calls = Callouts()
    s = _situation()
    s.assigned_altitude_ft = 5000.0
    state = _state(140.0)
    state.altitude_ft = 4950.0
    calls._deviations(None, state, s)  # capture the level first
    state.altitude_ft = 4800.0
    assert not calls._deviations(None, state, s)
    state.altitude_ft = 4699.0
    assert calls._deviations(None, state, s)[0].cue == "altitude"


def test_bank_limit_is_transport_seven_degrees_but_light_thirty():
    calls = Callouts()
    state = _state(140.0)
    state.bank_deg = 8.0
    assert calls._deviations(None, state, _situation())[0].cue == "bank"

    light = _situation()
    light.aircraft_class = "piston_single"
    state.bank_deg = 20.0
    assert not Callouts()._deviations(None, state, light)


def test_go_around_rearms_circuit_and_climb_cues():
    calls = Callouts()
    previous = _state(140.0)
    previous.altitude_ft = 6100.0
    state = _state(140.0)
    state.altitude_ft = 5900.0
    state.altitude_agl_ft = 2000.0
    state.vertical_speed_fpm = 500.0
    s = Situation(aircraft_class="piston_single", rules="ifr",
                  speeds=Speeds(vr=140.0, vapp=140.0),
                  assigned_altitude_ft=5000.0)
    assert [c.cue for c in calls._climb(previous, state, s)] == [
        "thousand_to_go"]

    circuit = Situation(aircraft_class="piston_single", rules="vfr",
                        leg="downwind", stage="late")
    assert {c.cue for c in calls._circuit(previous, state, circuit)} == {
        "downwind", "abeam"}

    assert [c.cue for c in calls.go_around()] == ["go_around"]
    assert [c.cue for c in calls._climb(previous, state, s)] == [
        "thousand_to_go"]
    assert {c.cue for c in calls._circuit(previous, state, circuit)} == {
        "downwind", "abeam"}
