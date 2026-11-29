"""Raw METAR present-weather parsing, incl. groups the scanner used to miss
or invent (station idents are legal weather tokens by shape alone)."""

from __future__ import annotations

import pytest

from meridianatc.atc.trafficinfo import runway_wet
from meridianatc.weather.metar import parse_metar, weather_tokens


@pytest.mark.parametrize("group", [
    "-SHRA", "+TSRA", "FZFG", "BR", "RA", "SHSN", "BLSN", "MIFG", "-DZ",
    "VCSH", "VCTS", "VCFG", "VCBLSN", "VCSHRA", "RESHRA", "RETS", "REFZRA",
    "-RASN", "+RAGR", "DZRA", "UP", "TS",
])
def test_present_weather_group_kept(group):
    assert parse_metar(f"KJFK 121851Z 18005KT 10SM {group} "
                       "SCT020 12/08 A2992").present == group


def test_station_ident_is_not_weather():
    for ident in ("SABE", "RABW", "DURA", "FURA", "SADF"):
        wx = parse_metar(f"{ident} 121851Z 18005KT 10SM SCT020 12/08 A2992")
        assert wx.present == "", ident


def test_compound_phenomena_not_truncated():
    wx = parse_metar("KJFK 121851Z 18005KT 10SM -RASN SCT020 12/08 A2992")
    assert wx.present == "-RASN"


def test_several_groups_in_order():
    wx = parse_metar("SADF 121850Z 23015G25KT 3000 -RA BR BKN010 17/16 Q1013")
    assert wx.present == "-RA BR"


def test_nsw_and_non_weather_tokens_ignored():
    wx = parse_metar("KJFK 121851Z 18005KT 10SM NSW SKC 12/08 A2992")
    assert wx.present == ""


def test_weather_only_after_wind():
    # A weather-shaped word ahead of the wind group is not observed weather.
    assert weather_tokens("FURA 121851Z 18005KT CAVOK") == []
    assert weather_tokens("121851Z 18005KT CAVOK") == []


def test_runway_wet():
    def wet(metar):
        return runway_wet(parse_metar(metar))
    assert wet("KJFK 121851Z 18005KT 10SM -SHRA SCT020 12/08 A2992")
    assert wet("KJFK 121851Z 18005KT 10SM FZRA SCT020 12/08 A2992")
    # Recent or vicinity-only precipitation does not make the runway wet.
    assert not wet("KJFK 121851Z 18005KT 10SM RESHRA SCT020 12/08 A2992")
    assert not wet("KJFK 121851Z 18005KT 10SM VCSHRA SCT020 12/08 A2992")
    # A precipitation-shaped station ident is not falling weather.
    assert not wet("RAGR 121851Z 18005KT 10SM SCT020 12/08 A2992")


@pytest.mark.parametrize("values,expected", [
    ({"source": "simconnect", "ambient_precip_state": 2}, 6),
    ({"source": "simconnect", "ambient_precip_state": 4}, 5),
    ({"source": "simconnect", "ambient_precip_state": 8, "ambient_temperature_c": -2}, 3),
    ({"source": "simconnect", "ambient_precip_state": 8, "ambient_temperature_c": 3}, 5),
    ({"source": "simconnect", "on_ground": True, "on_any_runway": True,
      "surface_info_valid": True, "surface_condition": 2}, 1),
    ({"source": "simconnect", "on_ground": True, "surface_info_valid": True,
      "surface_condition": 2}, 6),
    ({"source": "xplane", "runway_friction": 3}, 5),
    ({"source": "xplane", "runway_friction": 4}, 2),
    ({"source": "xplane", "runway_friction": 9}, 3),
    ({"source": "xplane", "runway_friction": 10}, 1),
    ({"source": "xplane", "ambient_precip_state": 2, "ambient_temperature_c": -2}, 3),
    ({"source": "xplane", "stalled": True, "runway_friction": 10}, 6),
    ({}, 6),
])
def test_simulator_runway_condition_assessment(values, expected):
    from meridianatc.sim.state import AircraftState
    from meridianatc.weather.runway import condition_code

    assert condition_code(AircraftState(**values)) == expected


@pytest.mark.parametrize("language,ident,spoken", [
    ("en", "KJFK", "estimated braking action medium"),
    ("en", "EGLL", "runway condition code three three three"),
    ("fr", "LFPG", "code d'état de piste"),
    ("es", "LEMD", "código de condición de pista"),
    ("de", "EDDF", "Bahnzustandscode"),
    ("it", "LIRF", "codice di condizione della pista"),
    ("pt", "LPPT", "código de condição da pista"),
])
def test_runway_condition_revises_atis_and_is_in_tower_clearances(language, ident, spoken):
    from types import SimpleNamespace

    from meridianatc.atc.atis import AtisGenerator
    from meridianatc.atc.language import phraseology_for
    from meridianatc.atc.phraseology import Aircraft, Weather
    from meridianatc.atc.speech import parse_callsign

    phrase = phraseology_for(language, ident)
    aircraft = Aircraft(parse_callsign("N123"))
    airport = SimpleNamespace(ident=ident, spoken="Test")
    generator = AtisGenerator(None, airport, phrase, start_letter="A")
    generator._runway_choice = lambda *_args, **_kwargs: ["27"]
    default = generator.update(Weather())
    assert spoken not in default.text
    contaminated = Weather(runway_condition_code=3)
    changed = generator.update(contaminated)
    assert changed.letter != default.letter
    assert spoken in changed.text
    assert generator.update(contaminated) is changed
    assert runway_wet(contaminated)
    for clearance in (phrase.cleared_to_land, phrase.cleared_for_takeoff,
                      phrase.closed_traffic_approved, phrase.cleared_touch_and_go):
        assert spoken in clearance(aircraft, "27", weather=contaminated)
        assert spoken not in clearance(aircraft, "27", weather=Weather())


def test_wind_units_and_variable():
    wx = parse_metar("KJFK 121851Z VRB03MPS 9999 FEW020 12/08 Q1013")
    assert wx.wind_kt == pytest.approx(3 * 1.94384)
    assert wx.variable
    wx = parse_metar("KJFK 121851Z 18010G22KMH 9999 FEW020 12/08 Q1013")
    assert wx.wind_kt == pytest.approx(10 * 0.539957)
    assert wx.gust_kt == pytest.approx(22 * 0.539957)


def test_merges_keep_present():
    from meridianatc.weather.metar import WeatherSample, merge_weather

    real = WeatherSample(parse_metar(
        "KJFK 121851Z 18005KT 10SM -SHRA BKN020 12/08 A2992"), "metar")
    merged = merge_weather(None, real)
    assert merged.weather.present == "-SHRA"
