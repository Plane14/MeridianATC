"""Intersecting-runway geometry and LAHSO phrase/readback."""

from types import SimpleNamespace

from meridianatc.atc import lahso
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.pilot import PilotSpeech
from meridianatc.atc.session import FlightSession, Instruction
from meridianatc.atc.speech import parse_callsign
from meridianatc.navdata.build import project
from meridianatc.navdata.db import Runway


def _runway(ident1, ident2, lat1, lon1, hdg1, length_ft):
    length_nm = length_ft / 6076.11549
    lat2, lon2 = project(lat1, lon1, hdg1, length_nm)
    return Runway(
        f"{ident1}/{ident2}", ident1, ident2, length_ft, 150.0,
        "ASPHALT", True, False,
        le_lat=lat1, le_lon=lon1, le_heading=hdg1,
        he_lat=lat2, he_lon=lon2, he_heading=(hdg1 + 180.0) % 360.0)


def _crossing_field():
    # 27 runs east from (40, -74). 18 runs south and crosses it exactly
    # half a mile from both thresholds.
    east = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    cx, cy = project(40.0, -74.0, 90.0, 0.5)
    nlat, nlon = project(cx, cy, 0.0, 0.5)
    south = _runway("18", "36", nlat, nlon, 180.0, 7000.0)
    rows = [

            ("27", 90.0, east), ("09", 270.0, east),
            ("18", 180.0, south), ("36", 0.0, south)]
    return SimpleNamespace(
        runways=lambda ident: [east, south],
        runway_ends=lambda ident: rows)


def test_crossing_geometry_measures_both_distances():
    hit = lahso.crossing(_crossing_field(), "TEST", "27", "18")
    assert hit is not None
    assert hit.runway == "18"
    assert abs(hit.along_nm - 0.5) < 0.01
    assert abs(hit.other_along_nm - 0.5) < 0.01
    assert hit.ald_ft > lahso.MIN_ALD_FT


def test_parallel_and_reciprocal_runways_do_not_cross():
    navdb = _crossing_field()
    assert lahso.crossing(navdb, "TEST", "27", "09") is None
    assert lahso.crossing(navdb, "TEST", "27", "27") is None
    hits = lahso.crossings(navdb, "TEST", "27")
    assert [one.runway for one in hits] == ["18"]


def test_acceptance_needs_enough_height_and_landing_distance():
    navdb = _crossing_field()
    hit = lahso.crossing(navdb, "TEST", "27", "18")
    assert lahso.acceptable(hit, "C172", light=True, agl_ft=1500.0)
    assert not lahso.acceptable(hit, "C172", light=True, agl_ft=900.0)
    short = lahso.Crossing("18", 0.35, 0.5, 40.0, -74.0)
    assert not lahso.acceptable(short, "C172", light=True, agl_ft=1500.0)


def test_landing_clearance_and_readback_carry_the_hold_short():
    p = Phraseology("faa")
    aircraft = Aircraft(parse_callsign("N123AB"), type_code="C172")
    weather = Weather(wind_dir=270.0, wind_kt=8.0)
    text = p.cleared_to_land(aircraft, "27", weather, hold_short="18",
                             traffic="traffic, a Cessna departing runway one eight")
    low = text.lower()
    assert "runway two seven" in low
    assert "cleared to land" in low
    assert "hold short of runway one eight" in low
    assert "traffic" in low
    readback = PilotSpeech("en", p).land(aircraft, "27", hold_short="18")
    assert "hold short of runway one eight" in readback.lower()
    from meridianatc.atc.intents import extract_hold_short
    assert extract_hold_short(readback) == "18"


def test_grass_and_water_suffixes_survive_runway_readback_extraction():
    from meridianatc.atc.intents import extract_hold_short, extract_runway

    readback = ("taxi via Tango, Hotel runway 08, hold short of runway "
                "08 grass, QNH 1013, Beeline eight Kilo Alpha")
    assert extract_hold_short(readback) == "08G"
    assert extract_runway(readback) == "08"
    assert extract_hold_short("hold short of runway one four water") == "14W"


def test_lahso_is_recorded_only_when_the_clearance_is_read_back():
    session = FlightSession(Aircraft(parse_callsign("N123AB")))
    instruction = Instruction(
        "landing_clearance", "TEST_TWR", "cleared to land", {
            "runway": "27", "lahso_runway": "18", "lahso_lat": 40.0,
            "lahso_lon": -74.0, "lahso_distance_nm": 0.5})
    assert session.lahso_runway == ""
    session.apply(instruction.values, instruction.kind)
    assert session.lahso_runway == "18"
    assert session.lahso_lat == 40.0
    assert session.lahso_distance_nm == 0.5
    session.clear_lahso()
    assert session.lahso_runway == ""


def test_traffic_sees_the_user_before_but_not_past_a_crossing_intersection():
    from meridianatc.atc.traffic.live_safety import LiveSafetyMixin as _The_live_ones

    navdb = _crossing_field()
    hit = lahso.crossing(navdb, "TEST", "27", "18")
    obj = _The_live_ones.__new__(_The_live_ones)
    obj.navdb = navdb
    obj.field = SimpleNamespace(ident="TEST")
    obj.ON_RUNWAY_NM = 30.0 / 1852.0

    before = project(hit.lat, hit.lon, 0.0, 0.1)
    obj.user = SimpleNamespace(latitude=before[0], longitude=before[1],
                               heading=180.0, on_ground=True,
                               has_position=True)
    assert obj._user_on_crossing_conflict("27")

    beyond = project(hit.lat, hit.lon, 180.0, 0.1)
    obj.user.latitude, obj.user.longitude = beyond
    assert not obj._user_on_crossing_conflict("27")


def test_crossing_arrival_acknowledgment_separates_that_final():
    from meridianatc.atc.controller.separation import (
        SeparationMixin as _Working_the_user,
    )

    accepted = SimpleNamespace(contact=SimpleNamespace(lahso_runway="27"))
    reciprocal = SimpleNamespace(contact=SimpleNamespace(lahso_runway="09"))
    none = SimpleNamespace(contact=SimpleNamespace(lahso_runway=""))
    assert _Working_the_user._lahso_acknowledged(accepted, "27")
    assert _Working_the_user._lahso_acknowledged(reciprocal, "27")
    assert not _Working_the_user._lahso_acknowledged(none, "27")


def test_invented_arrival_accepts_lahso_only_for_the_users_crossing_strip(monkeypatch):
    from meridianatc.atc.lahso_data import PUBLISHED_POINTS
    from meridianatc.atc.traffic.arrivals import ArrivalsMixin as _Arrivals

    monkeypatch.setitem(PUBLISHED_POINTS, "TEST",
                        (("18", "09-27", 3000),))
    navdb = _crossing_field()
    east = navdb.runways("TEST")[0]
    south = navdb.runways("TEST")[1]
    obj = _Arrivals.__new__(_Arrivals)
    obj.navdb = navdb
    obj.field = SimpleNamespace(
        ident="TEST", elevation_ft=0.0,
        weather=Weather(wind_dir=180.0, wind_kt=5.0, visibility_sm=10.0))
    obj._phrase = lambda language: SimpleNamespace(dialect="faa")
    thresholds = {
        "27": (east.le_lat, east.le_lon, east.le_heading),
        "09": (east.he_lat, east.he_lon, east.he_heading),
        "18": (south.le_lat, south.le_lon, south.le_heading),
    }
    obj._threshold = lambda runway: thresholds.get(runway)

    final_lat, final_lon = project(east.le_lat, east.le_lon, 270.0, 3.0)
    obj.user = SimpleNamespace(latitude=final_lat, longitude=final_lon,
                               heading=90.0, on_ground=False,
                               has_position=True)
    flight = SimpleNamespace(runway="18", type_code="C172", operator=None,
                             altitude_ft=2000.0, pattern_work=False,
                             language="en")
    assert obj._arrival_lahso(flight) == "27"

    obj.user.heading = 270.0  # not aligned with the crossing final
    assert obj._arrival_lahso(flight) == ""

    final_lat, final_lon = project(east.he_lat, east.he_lon, 90.0, 3.0)
    obj.user.latitude, obj.user.longitude = final_lat, final_lon
    assert obj._arrival_lahso(flight) == "09"


def test_lahso_rollout_is_capped_before_the_intersection():
    from meridianatc.atc.traffic.arrivals import ArrivalsMixin as _Arrivals

    navdb = _crossing_field()
    obj = _Arrivals.__new__(_Arrivals)
    obj.navdb = navdb
    obj.field = SimpleNamespace(ident="TEST")
    obj.RUNWAY_LENGTH_M = 2400.0
    flight = SimpleNamespace(runway="18", lahso_runway="27")
    limit = obj._arrival_rollout_limit_m(flight)
    assert 880.0 < limit < 900.0
    flight.lahso_runway = ""
    assert obj._arrival_rollout_limit_m(flight) == 2400.0


def test_contact_picture_carries_the_arrivals_lahso_acknowledgment():
    from meridianatc.atc.trafficinfo import from_flight

    contact = from_flight(SimpleNamespace(
        written="N1", type_code="C172", latitude=0.0, longitude=0.0,
        altitude_ft=0.0, heading=0.0, ground_speed_kt=0.0,
        vertical_rate_fpm=0.0, on_ground=False, observed=False,
        runway="18", phase="final", arriving=True, lahso_runway="27"))
    assert contact.lahso_runway == "27"


def test_ai_lahso_acknowledgment_takes_effect_on_readback():
    from meridianatc.atc.traffic.instructions import (
        InstructionsMixin as _Instructions_and_being,
    )

    flight = SimpleNamespace(lahso_runway="")
    obj = _Instructions_and_being.__new__(_Instructions_and_being)
    obj._carry_out(flight, SimpleNamespace(
        kind="land", values={"runway": "18", "lahso_runway": "27"}), 0.0)
    assert flight.lahso_runway == "27"


def test_user_landing_clearance_reports_acknowledged_crossing_lahso_traffic():
    from meridianatc.atc.controller.separation import (
        SeparationMixin as _Working_the_user,
    )

    navdb = _crossing_field()
    obj = _Working_the_user.__new__(_Working_the_user)
    obj.navdb = navdb
    arrival = SimpleNamespace(
        lahso_runway="27",
        indefinite=lambda language: "a Cessna",
        describe=lambda language: "the Cessna")
    # The helper reads the contact half of an OnFinal row.
    arrival = SimpleNamespace(contact=arrival)
    obj.arrivals_on_final = lambda airport, runway, within: (
        [arrival] if runway == "18" else [])
    p = Phraseology("faa")
    text = obj.acknowledged_lahso_traffic(
        SimpleNamespace(ident="TEST"), "27", p)
    assert text == ("traffic, a Cessna landing runway one eight, "
                    "holding short of runway two seven")

    aircraft = Aircraft(parse_callsign("N123AB"), type_code="C172")
    clearance = p.cleared_to_land(aircraft, "27", traffic=text)
    assert "cleared to land" in clearance.lower()
    assert "traffic, a cessna landing runway one eight" in clearance.lower()


def test_ai_lahso_release_waits_for_the_user_then_crosses_on_readback():
    from meridianatc.atc.traffic.arrivals import ArrivalsMixin as _Arrivals
    from meridianatc.atc.traffic.instructions import (
        InstructionsMixin as _Instructions_and_being,
    )

    navdb = _crossing_field()
    east = navdb.runways("TEST")[0]
    obj = _Arrivals.__new__(_Arrivals)
    obj._threshold = lambda runway: (
        (east.le_lat, east.le_lon, east.le_heading) if runway == "27" else None)
    obj.user = SimpleNamespace(latitude=east.le_lat, longitude=east.le_lon,
                               heading=90.0, on_ground=True, has_position=True)
    obj._already_told = lambda flight, kind: False
    sent = []
    obj._exchange = lambda *args, **kwargs: sent.append(kwargs)
    flight = SimpleNamespace(phase="landed", ground_speed_kt=0.0,
                             lahso_runway="27", next_at=0.0)
    obj._advance_arrival(flight, 10.0)
    assert not sent

    obj.user.latitude += 0.02  # clear of the strip
    obj._advance_arrival(flight, 12.0)
    assert sent and sent[0]["command"][0] == "continue"

    obj2 = _Instructions_and_being.__new__(_Instructions_and_being)
    flight.extending = True
    obj2._carry_out(flight, SimpleNamespace(
        kind="continue", values={"lahso_release": "27"}), 12.0)
    assert flight.lahso_runway == ""
    assert flight.extending is False


def test_user_lahso_braking_releases_once_the_intersection_is_behind():
    from meridianatc.atc.autonomous.taxi import TaxiMixin as _Taxi

    navdb = _crossing_field()
    hit = lahso.crossing(navdb, "TEST", "27", "18")
    obj = _Taxi.__new__(_Taxi)
    obj.navdb = navdb
    obj.session = SimpleNamespace(
        lahso_runway="18", lahso_lat=hit.lat, lahso_lon=hit.lon,
        lahso_distance_nm=hit.along_nm, arrival_runway="27",
        destination=SimpleNamespace(ident="TEST"))

    before = project(hit.lat, hit.lon, 270.0, 0.1)
    state = SimpleNamespace(latitude=before[0], longitude=before[1],
                            has_position=True)
    stop_m = obj._lahso_stop_distance_m(state)
    assert 145.0 < stop_m < 155.0

    beyond = project(hit.lat, hit.lon, 90.0, 0.1)
    state.latitude, state.longitude = beyond
    assert obj._lahso_stop_distance_m(state) is None


def test_go_around_cancels_an_ai_lahso_acknowledgment():
    from meridianatc.atc.traffic.instructions import (
        InstructionsMixin as _Instructions_and_being,
    )

    flight = SimpleNamespace(
        lahso_runway="27", phase="final", arriving=False, extending=False,
        go_arounds=0, assigned_heading=1.0, assigned_altitude_ft=1.0,
        assigned_speed_kt=1.0, ifr=False)
    obj = _Instructions_and_being.__new__(_Instructions_and_being)
    obj.random = SimpleNamespace(uniform=lambda a, b: a)
    obj._carry_out(flight, SimpleNamespace(kind="go_around", values={}), 0.0)
    assert flight.lahso_runway == ""
    assert flight.phase == "go_around"


def test_ai_lahso_may_vacate_before_the_intersection_without_release():
    from meridianatc.atc.traffic.arrivals import ArrivalsMixin as _Arrivals

    navdb = _crossing_field()
    east = navdb.runways("TEST")[0]
    obj = _Arrivals.__new__(_Arrivals)
    obj.ground = object()
    obj._threshold = lambda runway: (
        (east.le_lat, east.le_lon, east.le_heading) if runway == "27" else None)
    obj.user = SimpleNamespace(latitude=east.le_lat, longitude=east.le_lon,
                               heading=90.0, on_ground=True, has_position=True)
    obj._plan_arrival = lambda flight: setattr(flight, "on_layout", True)
    obj._stop_flying = lambda flight: None
    obj._next_station = lambda position, language: ("", 0.0)
    obj.random = SimpleNamespace(uniform=lambda a, b: a)
    sent = []
    obj._exchange = lambda *args, **kwargs: sent.append(kwargs)
    flight = SimpleNamespace(phase="landed", ground_speed_kt=0.0,
                             lahso_runway="27", next_at=0.0,
                             on_layout=False, language="en")
    obj._advance_arrival(flight, 10.0)
    assert flight.lahso_runway == ""
    assert flight.phase == "taxi_in"
    assert not sent


def test_crossing_occupancy_is_measured_in_the_direction_of_travel():
    from meridianatc.atc.controller.separation import (
        SeparationMixin as _Working_the_user,
    )

    hit = lahso.Crossing("18", 0.5, 0.5, 40.0, -74.0)
    def at(along, heading):
        return SimpleNamespace(
            along_nm=along, contact=SimpleNamespace(heading=heading))
    before_forward = at(0.4, 180.0)
    past_forward = at(0.6, 180.0)
    before_reciprocal = at(0.8, 0.0)
    past_reciprocal = at(0.2, 0.0)
    crossing_it = at(0.5, 90.0)
    away_crossing = at(0.8, 90.0)
    check = _Working_the_user._before_intersection
    assert check(before_forward, hit, 1.0, 180.0)
    assert not check(past_forward, hit, 1.0, 180.0)
    assert check(before_reciprocal, hit, 1.0, 180.0)
    assert not check(past_reciprocal, hit, 1.0, 180.0)
    assert check(crossing_it, hit, 1.0, 180.0)
    assert not check(away_crossing, hit, 1.0, 180.0)


def test_intersecting_operations_watch_both_directions_of_the_crossing_strip():
    from meridianatc.atc.controller.separation import (
        SeparationMixin as _Working_the_user,
    )

    navdb = _crossing_field()
    south = navdb.runways("TEST")[1]
    lat, lon = project(south.he_lat, south.he_lon, 180.0, 3.0)
    contact = SimpleNamespace(
        written="N36", type_code="C172", latitude=lat, longitude=lon,
        altitude_ft=1000.0, heading=0.0, ground_speed_kt=90.0,
        vertical_rate_fpm=-500.0, on_ground=False, observed=False,
        runway="36", phase="final", arriving=True, lahso_runway="")
    obj = _Working_the_user.__new__(_Working_the_user)
    obj.navdb = navdb
    obj.contacts = lambda: [contact]
    obj.realism = SimpleNamespace(conditional_clearances=True)
    rows = obj._intersecting_operations(
        SimpleNamespace(ident="TEST", elev_ft=0.0), "27")
    assert rows and rows[0][2] and rows[0][2][0].written == "N36"


def test_ai_lahso_can_be_amended_after_the_original_landing_clearance():
    from meridianatc.atc.traffic.arrivals import ArrivalsMixin as _Arrivals

    obj = _Arrivals.__new__(_Arrivals)
    obj._arrival_lahso = lambda flight: "27"
    obj._user_lahso_traffic = lambda phrase, runway: "traffic, a Cessna"
    obj.field = SimpleNamespace(weather=None)
    sent = []
    obj._exchange = lambda *args, **kwargs: sent.append(kwargs)
    command = SimpleNamespace(kind="land", applied=True, values={})
    flight = SimpleNamespace(
        step=1, distance_nm=4.0, on_ground=False, lahso_runway="",
        doing=SimpleNamespace(kind="land"), commands=[command], runway="18",
        next_at=0.0)
    obj._work_the_arrival(flight, 10.0)
    assert sent and sent[0]["command"][1]["lahso_runway"] == "27"

    sent.clear()
    pending = SimpleNamespace(kind="land", applied=False,
                              values={"lahso_runway": "27"})
    flight.commands.append(pending)
    obj._work_the_arrival(flight, 12.0)
    assert not sent


def test_user_crossing_final_blocks_a_departure_until_lahso_is_read_back():
    from meridianatc.atc.traffic import TrafficInjector

    navdb = _crossing_field()
    east = navdb.runways("TEST")[0]
    south = navdb.runways("TEST")[1]
    traffic = TrafficInjector(navdb, seed=1)
    traffic.field = SimpleNamespace(
        ident="TEST", departure_runway="18", arrival_runway="27",
        thresholds={
            "27": (east.le_lat, east.le_lon, east.le_heading),
            "09": (east.he_lat, east.he_lon, east.he_heading),
            "18": (south.le_lat, south.le_lon, south.le_heading),
            "36": (south.he_lat, south.he_lon, south.he_heading),
        })
    lat, lon = project(east.le_lat, east.le_lon, 270.0, 0.5)
    traffic.user = SimpleNamespace(
        latitude=lat, longitude=lon, heading=90.0, on_ground=False,
        ground_speed_kt=90.0, has_position=True, arrival_runway="27",
        lahso_runway="", type_code="C172", callsign="N123AB",
        altitude_ft=500.0)
    flight = SimpleNamespace(runway="18")

    crossing = traffic._user_crossing_final("18")
    assert crossing is not None and crossing[0] == "27"
    assert not traffic._room_to_depart(flight, 100.0)

    traffic.user.lahso_runway = "18"
    assert traffic._room_to_depart(flight, 100.0)
    advisory = traffic._user_lahso_takeoff_traffic(flight, Phraseology("faa"))
    assert "landing runway two seven" in advisory
    assert "holding short of runway one eight" in advisory


def test_user_lahso_is_spent_by_an_exit_before_the_intersection():
    from meridianatc.atc.departure import DepartureWatch

    navdb = _crossing_field()
    east = navdb.runways("TEST")[0]
    watch = DepartureWatch(navdb, SimpleNamespace())
    field = SimpleNamespace(ident="TEST", elev_ft=0.0)
    session = SimpleNamespace(arrival_runway="27", lahso_runway="18",
                              lahso_distance_nm=0.5)

    def state_at(along, across):
        lat, lon = project(east.le_lat, east.le_lon, east.le_heading, along)
        lat, lon = project(lat, lon, 180.0, across)
        return SimpleNamespace(latitude=lat, longitude=lon, altitude_ft=0.0,
                               heading_true=90.0, on_ground=True,
                               has_position=True)

    assert watch._exited_before_lahso(
        field, "27", session, state_at(0.30, 0.04))
    assert not watch._exited_before_lahso(
        field, "27", session, state_at(0.60, 0.04))
    assert not watch._exited_before_lahso(
        field, "27", session, state_at(0.30, 0.0))


def test_lahso_landing_distance_uses_the_types_own_braking():
    light = lahso.required_landing_ft("C172", light=True)
    airliner = lahso.required_landing_ft("A320")
    generic_speed = 70.0 * lahso.KT_TO_FPS
    light_braking = generic_speed * generic_speed / (2.0 * 3.5 * lahso.KT_TO_FPS)
    expected = (lahso.TOUCHDOWN_DISPERSION_FT + light_braking) * lahso.SAFETY_MARGIN
    assert abs(light - expected) < 1.0
    assert airliner > light


def test_lahso_weather_minima_tailwind_contamination_and_windshear():
    good = Weather(wind_dir=180.0, wind_kt=5.0, visibility_sm=4.0,
                   clouds=[("BKN", 1200)])
    assert lahso.weather_acceptable(good, 180.0)
    assert not lahso.weather_acceptable(None, 180.0)

    low_ceiling = Weather(wind_dir=180.0, wind_kt=0.0, visibility_sm=4.0,
                          clouds=[("BKN", 800)])
    assert not lahso.weather_acceptable(low_ceiling, 180.0)
    low_visibility = Weather(wind_dir=180.0, wind_kt=0.0, visibility_sm=2.0)
    assert not lahso.weather_acceptable(low_visibility, 180.0)

    tailwind = Weather(wind_dir=0.0, wind_kt=3.0, visibility_sm=10.0)
    assert lahso.tailwind_kt(tailwind, 180.0) == 3.0
    assert not lahso.weather_acceptable(tailwind, 180.0)

    rain = Weather(wind_dir=180.0, wind_kt=0.0, visibility_sm=10.0,
                   present="-RA")
    assert not lahso.weather_acceptable(rain, 180.0)
    shear = Weather(wind_dir=180.0, wind_kt=0.0, visibility_sm=10.0,
                    remarks="LLWS ADDS")
    assert not lahso.weather_acceptable(shear, 180.0)

    marginal_carrier = Weather(wind_dir=180.0, wind_kt=0.0,
                               visibility_sm=4.0, clouds=[("BKN", 1200)])
    assert not lahso.weather_acceptable(
        marginal_carrier, 180.0, air_carrier=True)
    assert lahso.weather_acceptable(
        marginal_carrier, 180.0, air_carrier=True, vgsi=True)


def test_air_carrier_lahso_needs_daytime_glidepath_reference():
    from dataclasses import replace
    from datetime import UTC, datetime

    navdb = _crossing_field()
    airport = SimpleNamespace(ident="TEST", lat=40.0, lon=-74.0)
    noon = datetime(2026, 6, 1, 16, 0, tzinfo=UTC)
    night = datetime(2026, 6, 1, 4, 0, tzinfo=UTC)
    approaches = SimpleNamespace(types=lambda runway: {"ILS"})

    assert lahso.visual_reference_acceptable(
        navdb, airport, "27", air_carrier=True, approaches=approaches,
        when=noon)
    assert not lahso.visual_reference_acceptable(
        navdb, airport, "27", air_carrier=True, approaches=approaches,
        when=night)
    assert not lahso.visual_reference_acceptable(
        navdb, airport, "27", air_carrier=True,
        approaches=SimpleNamespace(types=lambda runway: {"LOC"}), when=noon)
    assert lahso.visual_reference_acceptable(
        navdb, airport, "27", air_carrier=False, when=night)

    east = replace(navdb.runways("TEST")[0], le_ils_kind="ILS")
    navdb.runways = lambda ident: [east]
    # The runway cache's "ILS" label covers a localizer-only approach too;
    # without exact approach data it cannot prove the required glideslope.
    assert not lahso.visual_reference_acceptable(
        navdb, airport, "27", air_carrier=True, when=noon)


def test_air_carrier_lahso_accepts_a_simulator_papi_day_or_night():
    from dataclasses import replace
    from datetime import UTC, datetime

    navdb = _crossing_field()
    airport = SimpleNamespace(ident="TEST", lat=40.0, lon=-74.0)
    noon = datetime(2026, 6, 1, 16, 0, tzinfo=UTC)
    night = datetime(2026, 6, 1, 4, 0, tzinfo=UTC)
    east = replace(navdb.runways("TEST")[0], le_vgsi=True)
    navdb.runways = lambda ident: [east]

    assert lahso.runway_vgsi(navdb, "TEST", "27")
    assert not lahso.runway_vgsi(navdb, "TEST", "09")
    # Even without an ILS, the visual glidepath is enough by day; at night
    # it is the specific reference the rule requires.
    assert lahso.visual_reference_acceptable(
        navdb, airport, "27", air_carrier=True, when=noon)
    assert lahso.visual_reference_acceptable(
        navdb, airport, "27", air_carrier=True, when=night)


def test_converging_runways_inside_the_departure_end_window():
    blat, blon = project(40.0, -74.0, 180.0, 0.5)
    east = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    angled = _runway("33", "15", blat, blon, 70.0, 8000.0)
    rows = [("27", 90.0, east), ("09", 270.0, east),
            ("33", 70.0, angled), ("15", 250.0, angled)]
    navdb = SimpleNamespace(runways=lambda ident: [east, angled],
                            runway_ends=lambda ident: rows)
    # The strips never meet, but the climb-out paths cross just beyond the
    # departure end: JO 7110.65 3-9-9 separates them like a crossing.
    hit = lahso.converging(navdb, "TEST", "27", "33")
    assert hit is not None
    assert hit.along_nm > 8000.0 / 6076.11549
    assert hit.along_nm < 8000.0 / 6076.11549 + 1.0
    assert not lahso.crossings(navdb, "TEST", "27")
    assert [one.runway for one in lahso.converging_crossings(
        navdb, "TEST", "27")] == ["33"]


def test_distant_or_diverging_runways_are_not_converging():
    east = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    far_lat, far_lon = project(40.0, -74.0, 180.0, 2.0)
    far = _runway("33", "15", far_lat, far_lon, 70.0, 8000.0)
    navdb = SimpleNamespace(runways=lambda ident: [east, far])
    assert lahso.converging(navdb, "TEST", "27", "33") is None
    near_lat, near_lon = project(40.0, -74.0, 180.0, 0.5)
    away = _runway("33", "15", near_lat, near_lon, 110.0, 8000.0)
    navdb = SimpleNamespace(runways=lambda ident: [east, away])
    assert lahso.converging(navdb, "TEST", "27", "33") is None


def test_published_lahso_table_controls_the_approved_combination():
    hit = lahso.Crossing("30", 0.5, 0.5, 40.0, -74.0)
    assert lahso.published_ald_ft("KPWK", "16", hit) == 3600.0
    # The table's runway pair is physical, not directional.
    reciprocal = lahso.Crossing("12", 0.5, 0.5, 40.0, -74.0)
    assert lahso.published_ald_ft("KPWK", "16", reciprocal) == 3600.0
    # Merely intersecting geometry is not approval, and a taxiway LAHSO row
    # does not approve the crossing runway.
    assert lahso.published_ald_ft("KPWK", "16", lahso.Crossing(
        "18", 0.5, 0.5, 40.0, -74.0)) == 0.0
    assert lahso.published_ald_ft("KORD", "09C", hit) == 0.0
    assert lahso.published_ald_ft("TEST", "27", hit) == 0.0


def test_faa_aircraft_group_minima_follow_type_and_elevation():
    assert lahso.aircraft_group("C172") == 1
    assert lahso.aircraft_group("A320") == 7
    assert lahso.aircraft_group("B738") == 8
    assert lahso.aircraft_group("NOTATYPE") == 0
    assert lahso.group_minimum_ft("C172", 0.0) == 2500.0
    assert lahso.group_minimum_ft("C172", 2500.0) == 2600.0
    assert lahso.group_minimum_ft("A320", 0.0) == 6000.0
    assert lahso.group_minimum_ft("A320", 7500.0) == 6700.0
    assert lahso.group_minimum_ft("A320", 8000.0) == 0.0

    hit = lahso.Crossing("18", 0.9, 0.5, 40.0, -74.0)  # about 5,469 ft
    assert lahso.acceptable(hit, "C172", agl_ft=1500.0)
    assert not lahso.acceptable(hit, "A320", agl_ft=1500.0)
    assert not lahso.acceptable(hit, "NOTATYPE", agl_ft=1500.0)


def test_final_geometry_uses_a_displaced_threshold():
    from meridianatc.atc.final import final_for

    base = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    displaced = type(base)(**{**base.__dict__, "le_displaced_ft": 1000.0})
    navdb = SimpleNamespace(runways=lambda ident: [displaced])
    plain = final_for(SimpleNamespace(runways=lambda ident: [base]), "TEST", "27")
    moved = final_for(navdb, "TEST", "27")
    assert moved is not None and plain is not None
    assert moved.lat != plain.lat or moved.lon != plain.lon
    from meridianatc.navdata.build import haversine_nm
    separation = haversine_nm(plain.lat, plain.lon, moved.lat, moved.lon)
    assert 0.15 < separation < 0.18  # 1,000 ft east along the runway
    # The reciprocal threshold is unchanged.
    reciprocal = final_for(navdb, "TEST", "09")
    assert reciprocal.lat == base.he_lat and reciprocal.lon == base.he_lon


def test_landing_direction_length_starts_at_the_displaced_threshold():
    from meridianatc.atc.circuit import runway_length_nm

    base = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    displaced = type(base)(**{**base.__dict__, "le_displaced_ft": 1000.0})
    navdb = SimpleNamespace(runways=lambda ident: [displaced])
    available = runway_length_nm(navdb, "TEST", "27")
    reciprocal = runway_length_nm(navdb, "TEST", "09")
    full = 8000.0 / 6076.11549
    assert abs(available - (full - 1000.0 / 6076.11549)) < 0.01
    assert abs(reciprocal - full) < 0.01


def test_circuit_height_is_above_the_landing_threshold_not_the_field():
    from dataclasses import replace

    from meridianatc.atc.circuit import circuit_for

    base = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    rising = replace(base, le_elev_ft=700.0, he_elev_ft=500.0)
    airport = SimpleNamespace(elev_ft=500.0)
    navdb = SimpleNamespace(runways=lambda ident: [rising],
                            airport=lambda ident: airport)
    circuit = circuit_for(navdb, "TEST", "27")
    reciprocal = circuit_for(navdb, "TEST", "09")
    assert circuit is not None and reciprocal is not None
    assert circuit.elevation_ft == 700.0
    assert reciprocal.elevation_ft == 500.0


def test_group_ten_needs_more_than_eight_thousand_feet():
    hit = lahso.Crossing("18", 8000.0 / 6076.11549, 0.5, 40.0, -74.0)
    assert lahso.group_minimum_ft("B744", 0.0) == 8001.0
    assert not lahso.acceptable(hit, "B744", agl_ft=1500.0)
    longer = lahso.Crossing("18", 8001.0 / 6076.11549, 0.5, 40.0, -74.0)
    assert lahso.acceptable(longer, "B744", agl_ft=1500.0)


def test_published_taxiway_lahso_rows_are_exact():
    rows = lahso.published_taxiway_ald("KATL", "08L")
    assert rows == [("B13", 8490.0)]
    assert lahso.published_taxiway_ald("ATL", "27L") == [("P", 8600.0)]
    # No row, no taxiway LAHSO: nothing is invented for other fields.
    assert lahso.published_taxiway_ald("KJFK", "04L") == []
    assert lahso.published_taxiway_ald("KATL", "09R") == [("J", 8627.0)]


def test_taxiway_lahso_readback_names_the_taxiway():
    p = Phraseology("faa")
    aircraft = Aircraft(parse_callsign("N123AB"), type_code="C172")
    readback = PilotSpeech("en", p).land(aircraft, "27",
                                         hold_short="taxiway B13")
    low = readback.lower()
    assert "holding short of taxiway b13" in low
    from meridianatc.atc.intents import extract_hold_short
    # The taxiway identifier itself is carried, not merely "hold short" --
    # a readback naming the wrong taxiway must be caught.
    assert extract_hold_short(readback) == "B13"
    # A runway hold-short still parses to the runway, so the two are never
    # confused in the readback checker.
    runway = PilotSpeech("en", p).land(aircraft, "27", hold_short="18")
    assert extract_hold_short(runway) == "18"


def test_observed_contact_headings_arrive_true():
    # Observed simulator headings (PLANE HEADING DEGREES TRUE, ADS-B track,
    # TCAS psi) already arrive true; default ingestion must not double-convert.
    from meridianatc.atc.trafficinfo import from_seen
    from meridianatc.navdata.magvar import to_true, variation
    one = SimpleNamespace(callsign="N1", registration="", type_code="C172",
                          latitude=47.6, longitude=-122.3, altitude_ft=2000.0,
                          heading=90.0, ground_speed_kt=100.0,
                          vertical_speed_fpm=0.0, on_ground=False)
    contact = from_seen(one)
    assert contact.heading == 90.0
    # Callers with magnetic input opt in explicitly via heading_is_true=False.
    one.heading_is_true = False
    mag_contact = from_seen(one)
    expected = to_true(90.0, variation(47.6, -122.3))
    assert abs(mag_contact.heading - expected) < 0.01
    # Seattle variation is ~15 degrees: the conversion is not a no-op.
    assert abs(mag_contact.heading - 90.0) > 5.0
