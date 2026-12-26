"""Final-approach terrain-closure regressions.

The live LECO runway 21 final crosses terrain below the field elevation;
the closure gate must not mistake that normal rising ground for a ridge
closing on the aeroplane, while a real ridge above the field still trips
the go-around.
"""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

LECO_FIELD_ELEV_FT = 331.3845392575073
LECO_RWY21_LAT = 43.30977442268261
LECO_RWY21_LON = -8.370929595761027
LECO_RWY21_HEADING = 210.7


def _flight(field_elev_ft, lat, lon, heading):
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.session = SimpleNamespace(
        going_around=False, ifr=True, cleared_landing=True,
        arrival_runway="21", destination=SimpleNamespace(elev_ft=field_elev_ft),
        departure=None)
    flight._weather_reactions = False
    flight.state.sub = "final"
    flight.state.stabilized = True
    flight.state.runway_lat = lat
    flight.state.runway_lon = lon
    flight.state.runway_heading = heading
    return flight


def _terrain_state(lat, lon, alt_ft, agl_ft, radio_ft, vs_fpm, gs_kt,
                   distance_nm=1.5, heading=210.7):
    return SimpleNamespace(
        latitude=lat, longitude=lon, has_position=True, on_ground=False,
        altitude_agl_ft=agl_ft, radio_altitude_ft=radio_ft,
        altitude_ft=alt_ft, vertical_speed_fpm=vs_fpm,
        ground_speed_kt=gs_kt, indicated_airspeed_kt=92.0,
        bank_deg=-0.3, heading_true=heading, track_true=heading,
        gear_down=True, flaps_index=1, flaps_position=1.0,
        configured="", distance_to=lambda a, b: distance_nm)


def _project(lat, lon, bearing, distance_nm):
    from meridianatc.navdata.build import project
    return project(lat, lon, bearing, distance_nm)


def _tick_clock(monkeypatch):
    clock = [1000.0]

    def now():
        return clock[0]

    monkeypatch.setattr(
        "meridianatc.atc.autonomous.circling.time.monotonic", now)
    return clock


def test_leco_ridge_below_field_elevation_does_not_trigger_terrain_go_around(
        monkeypatch):
    from meridianatc.atc.autonomous._shared import auto_nav
    clock = _tick_clock(monkeypatch)
    flight = _flight(LECO_FIELD_ELEV_FT, LECO_RWY21_LAT,
                     LECO_RWY21_LON, LECO_RWY21_HEADING)
    # Live 20:58:22-27 LECO final: IAS 92 kt, ground speed 88 kt,
    # vertical speed -434 to -499 fpm, radio altitude tracking AGL.
    # The terrain under the final rises from ~176 ft MSL to ~270 ft MSL,
    # still below the 331 ft field elevation.
    lat, lon = 43.3347282409668, -8.350258827209473
    alt = 892.9463383996845
    agls = (716.4650764336551, 680.0, 640.0, 600.0, 565.0, 535.0)
    clock[0] = 1000.0
    for i, agl in enumerate(agls):
        if i:
            lat, lon = _project(lat, lon, LECO_RWY21_HEADING, 0.02445)
            alt -= 8.1
            clock[0] += 1.0
        where = auto_nav.align(lat, lon, LECO_RWY21_LAT, LECO_RWY21_LON,
                               LECO_RWY21_HEADING)
        remaining = max(0.0, -where["along_m"] / 1852.0)
        state = _terrain_state(
            lat, lon, alt, agl, agl + 0.3, -470.0, 88.1,
            distance_nm=remaining, heading=LECO_RWY21_HEADING)
        assert flight._should_go_around(state) is False
    assert flight.state.go_arounds == 0
    assert flight.state.go_around_reason == ""


def test_live_leco_stale_terrain_reference_below_field_does_not_trigger(
        monkeypatch):
    from meridianatc.atc.autonomous._shared import auto_nav
    clock = _tick_clock(monkeypatch)
    flight = _flight(LECO_FIELD_ELEV_FT, LECO_RWY21_LAT,
                     LECO_RWY21_LON, LECO_RWY21_HEADING)
    # Live 20:58:22.530 reference, five seconds stale at the 20:58:27.565
    # closure tick.  Terrain is below the field elevation even though the
    # closing AGL drop looks alarming.
    flight.state.terrain_last_ft = 717.5135
    flight.state.terrain_last_at = 91699.984
    flight.state.terrain_last_lat = 43.3366737
    flight.state.terrain_last_lon = -8.348646
    flight.state.terrain_low_since = 0.0
    lat, lon = 43.3366737, -8.348646
    alt = 882.0
    agls = (719.0, 673.0, 627.0, 581.0, 535.0, 489.0, 443.0)
    clock[0] = 91699.984
    for i, agl in enumerate(agls):
        if i:
            lat, lon = _project(lat, lon, LECO_RWY21_HEADING, 0.02445)
            alt -= 46.0
            clock[0] += 1.0
        where = auto_nav.align(lat, lon, LECO_RWY21_LAT, LECO_RWY21_LON,
                               LECO_RWY21_HEADING)
        remaining = max(0.0, -where["along_m"] / 1852.0)
        state = _terrain_state(
            lat, lon, alt, agl, agl + 0.3, -460.0, 88.0,
            distance_nm=remaining, heading=LECO_RWY21_HEADING)
        # IAS is raised only to isolate this terrain gate from the separate
        # low-speed go-around rule; the live closure uses 88 kt ground speed.
        state.indicated_airspeed_kt = 150.0
        assert flight._should_go_around(state) is False
    assert flight.state.go_arounds == 0
    assert flight.state.go_around_reason == ""


def test_real_ridge_above_field_elevation_still_triggers_terrain_go_around(
        monkeypatch):
    from meridianatc.navdata.build import project
    clock = _tick_clock(monkeypatch)
    flight = _flight(2000.0, 47.0, 11.0, 270.0)
    lat, lon = project(47.0, 11.0, 90.0, 3.0)
    alt = 5200.0
    agls = (1200.0, 1120.0, 1030.0, 930.0)
    clock[0] = 1000.0
    triggered = False
    for i, agl in enumerate(agls):
        if i:
            lat, lon = project(lat, lon, 270.0, 0.02445)
            alt -= 8.3
            clock[0] += 1.0
        state = _terrain_state(
            lat, lon, alt, agl, agl, -500.0, 88.0,
            distance_nm=3.0 - 0.02445 * i, heading=270.0)
        if flight._should_go_around(state):
            triggered = True
            break
    assert triggered is True
    assert flight.state.go_around_reason == "terrain closing on the final"


def test_stale_high_radio_altitude_falls_back_to_agl_for_terrain_closure(
        monkeypatch):
    from meridianatc.navdata.build import project
    clock = _tick_clock(monkeypatch)
    flight = _flight(2000.0, 47.0, 11.0, 270.0)
    lat, lon = project(47.0, 11.0, 90.0, 3.0)
    alt = 5200.0
    agls = (1200.0, 1050.0, 900.0, 760.0)
    clock[0] = 1000.0
    triggered = False
    for i, agl in enumerate(agls):
        if i:
            lat, lon = project(lat, lon, 270.0, 0.02445)
            alt -= 8.3
            clock[0] += 1.0
        state = _terrain_state(
            lat, lon, alt, agl, 1200.0, -500.0, 88.0,
            distance_nm=3.0 - 0.02445 * i, heading=270.0)
        if flight._should_go_around(state):
            triggered = True
            break
    assert triggered is True
    assert flight.state.go_around_reason == "terrain closing on the final"


def test_zero_radio_altitude_uses_agl_and_does_not_invent_closure(
        monkeypatch):
    from meridianatc.navdata.build import project
    clock = _tick_clock(monkeypatch)
    flight = _flight(2000.0, 47.0, 11.0, 270.0)
    lat, lon = project(47.0, 11.0, 90.0, 3.0)
    alt = 5000.0
    agl = 900.0
    clock[0] = 1000.0
    for i in range(3):
        if i:
            lat, lon = project(lat, lon, 270.0, 0.1)
            alt -= 45.0
            agl -= 45.0
            clock[0] += 1.0
        state = _terrain_state(
            lat, lon, alt, agl, 0.0, -900.0, 120.0,
            distance_nm=3.0 - 0.1 * i, heading=270.0)
        assert flight._should_go_around(state) is False
    assert flight.state.go_arounds == 0


def test_zero_radio_altitude_still_detects_a_real_ridge(monkeypatch):
    from meridianatc.navdata.build import project
    clock = _tick_clock(monkeypatch)
    flight = _flight(2000.0, 47.0, 11.0, 270.0)
    lat, lon = project(47.0, 11.0, 90.0, 3.0)
    alt = 5200.0
    agls = (1200.0, 1120.0, 1030.0, 930.0)
    clock[0] = 1000.0
    triggered = False
    for i, agl in enumerate(agls):
        if i:
            lat, lon = project(lat, lon, 270.0, 0.02445)
            alt -= 8.3
            clock[0] += 1.0
        state = _terrain_state(
            lat, lon, alt, agl, 0.0, -500.0, 88.0,
            distance_nm=3.0 - 0.02445 * i, heading=270.0)
        if flight._should_go_around(state):
            triggered = True
            break
    assert triggered is True


def test_stale_high_radio_altitude_does_not_invent_closure_on_flat_final(
        monkeypatch):
    from meridianatc.navdata.build import project
    clock = _tick_clock(monkeypatch)
    flight = _flight(2000.0, 47.0, 11.0, 270.0)
    lat, lon = project(47.0, 11.0, 90.0, 3.0)
    alt = 5000.0
    agl = 900.0
    clock[0] = 1000.0
    for i in range(3):
        if i:
            lat, lon = project(lat, lon, 270.0, 0.1)
            alt -= 45.0
            agl -= 45.0
            clock[0] += 1.0
        state = _terrain_state(
            lat, lon, alt, agl, 900.0, -900.0, 120.0,
            distance_nm=3.0 - 0.1 * i, heading=270.0)
        assert flight._should_go_around(state) is False
    assert flight.state.go_arounds == 0


def test_go_around_resets_stale_terrain_reference_for_the_next_approach():
    flight = _flight(LECO_FIELD_ELEV_FT, LECO_RWY21_LAT, LECO_RWY21_LON,
                     LECO_RWY21_HEADING)
    flight.state.terrain_last_ft = 756.33
    flight.state.terrain_last_at = 123.45
    flight.state.terrain_last_lat = 43.3339
    flight.state.terrain_last_lon = -8.3509
    flight.state.terrain_low_since = 120.0
    flight.state.missed_alt_ft = 1000.0
    flight.state.divert_after_missed = False
    flight.state.go_arounds = 0
    flight.state.go_around_reason = "no landing clearance"
    flight.sim = Mock()
    flight._dir = Mock()
    flight._dir.sim = flight.sim
    flight._published_missed_nav = Mock(return_value=None)
    flight._prop_levers = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._g_pull_cap = Mock(return_value=0.25)
    flight._go_around_pull = Mock(return_value=0.25)
    flight._vapp = Mock(return_value=90.0)
    flight._manage_radio = False
    flight._emit = Mock()
    flight._fo_say = Mock()
    flight.on_event = Mock()
    flight._goto_sub = Mock()
    flight.crew = SimpleNamespace(checklists=Mock(), transmit=Mock())
    state = SimpleNamespace(
        altitude_ft=900.0, altitude_agl_ft=600.0,
        indicated_airspeed_kt=90.0, pitch_deg=2.0, bank_deg=0.0,
        source="simconnect", flaps_index=1, gear_down=True,
        vertical_speed_fpm=-500.0, has_position=True,
        latitude=43.3333, longitude=-8.3514)

    flight._start_go_around(state)

    assert flight.state.terrain_last_ft == 0.0
    assert flight.state.terrain_last_at == 0.0
    assert flight.state.terrain_last_lat == 0.0
    assert flight.state.terrain_last_lon == 0.0
    assert flight.state.terrain_low_since == 0.0
    assert flight.state.go_arounds == 1


def test_missed_approach_without_altitude_uses_positive_fallback():
    flight = _flight(331.4, LECO_RWY21_LAT, LECO_RWY21_LON,
                     LECO_RWY21_HEADING)
    flight.state.sub = "go_around"
    flight.state.go_around_at = 900.0
    flight.state.missed_alt_ft = 0.0
    flight.state.missed_nav = None
    flight.session.assigned_altitude_ft = None
    flight.session.assigned_heading = None
    flight._apply_flight_director = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._magnetic = lambda hdg, st: hdg
    flight._emit = Mock()
    flight.on_event = Mock()
    flight._goto_sub = Mock()
    flight.state.divert_after_missed = False
    flight.state.weather_gas = 0
    state = SimpleNamespace(
        on_ground=False, gear_down=False, vertical_speed_fpm=900.0,
        pitch_deg=7.0, indicated_airspeed_kt=100.0, altitude_ft=900.0,
        has_position=True, latitude=43.3333, longitude=-8.3514)

    flight._fly_go_around(state, 930.0)

    kwargs = flight._apply_flight_director.call_args.kwargs
    assert kwargs["altitude"] > 900.0
    assert kwargs["altitude"] >= 1331.4


def test_lost_position_does_not_leave_go_around_stuck_on_missed_nav():
    flight = _flight(2000.0, 47.0, 11.0, 270.0)
    flight.state.sub = "go_around"
    flight.state.go_around_at = 900.0
    flight.state.missed_alt_ft = 3000.0
    flight.state.missed_nav = object()
    flight.session.assigned_altitude_ft = None
    flight.session.assigned_heading = None
    flight._apply_flight_director = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._magnetic = lambda hdg, st: hdg
    flight._emit = Mock()
    flight.on_event = Mock()
    flight._goto_sub = Mock()
    flight.state.divert_after_missed = False
    flight.state.weather_gas = 0
    state = SimpleNamespace(
        on_ground=False, gear_down=False, vertical_speed_fpm=0.0,
        pitch_deg=2.0, indicated_airspeed_kt=100.0, altitude_ft=3000.0,
        has_position=True, latitude=47.0, longitude=11.0)

    # First, with position present the coded missed still owns the track.
    flight._fly_go_around(state, 910.0)
    assert flight.state.missed_nav is not None
    flight._goto_sub.assert_not_called()

    state.has_position = False
    flight._fly_go_around(state, 935.0)

    assert flight.state.missed_nav is None
    flight._goto_sub.assert_called_once_with("intercept")
