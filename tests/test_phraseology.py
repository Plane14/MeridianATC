

def test_icao_wind_carries_its_units_and_faa_keeps_at():
    from meridianatc.atc.phraseology import Phraseology, Weather

    wx = Weather(wind_dir=270, wind_kt=12, gust_kt=22)
    assert Phraseology("icao").wind(wx) == (
        "wind two seven zero degrees one two knots gusting two two")
    assert Phraseology("faa").wind(wx) == (
        "wind two seven zero at one two gusting two two")
    assert Phraseology("icao").wind(Weather(wind_kt=0)) == "wind calm"


def _aircraft(language: str = "en"):
    from meridianatc.atc.callsigns import parse_callsign
    from meridianatc.atc.phraseology import Aircraft

    aircraft = Aircraft(parse_callsign("N123AB"), type_code="C172")
    aircraft.language = language
    return aircraft


def test_icao_cancel_takeoff_holds_position_and_repeats():
    from meridianatc.atc.phraseology import Phraseology

    icao = Phraseology("icao").cancel_takeoff(
        _aircraft(), "vehicle on the runway")
    low = icao.lower()
    assert "hold position, cancel takeoff" in low
    assert "i say again cancel takeoff" in low
    faa = Phraseology("faa").cancel_takeoff(_aircraft())
    assert "hold position" not in faa.lower()
    assert "cancel takeoff clearance" in faa.lower()


def test_localiser_spelling_is_a_localizer_everywhere():
    from meridianatc.atc.phrasebook import LocalisedPhraseology
    from meridianatc.atc.phrasebooks import SPANISH
    from meridianatc.atc.phraseology import Phraseology
    from meridianatc.atc.phraseology_fr import FrenchPhraseology

    aircraft = _aircraft()
    english = Phraseology("faa").cleared_approach(
        aircraft, "LOCALISER", "27", maintain_ft=3000)
    assert "localizer" in english.lower()
    assert "localizer" in FrenchPhraseology().cleared_approach(
        _aircraft("fr"), "LOCALISER", "27", maintain_ft=3000).lower()
    assert "localiz" in LocalisedPhraseology(SPANISH).cleared_approach(
        _aircraft("es"), "LOCALISER", "27", maintain_ft=3000).lower()


def test_localized_and_french_name_the_altimeter_in_a_readback_request():
    from meridianatc.atc.language import phraseology_for

    expected = {"es": "altímetro", "de": "Altimeter", "it": "altimetro",
                "pt": "altímetro", "fr": "altimètre"}
    for language, word in expected.items():
        phraseology = phraseology_for(language)
        said = phraseology.read_back_instruction(
            _aircraft(language), ["altimeter"])
        assert word in said, (language, said)


def test_relative_height_in_traffic_call_is_feet_not_a_flight_level():
    from meridianatc.atc.language import phraseology_for

    flight_level = {"es": "nivel de vuelo", "de": "flugfläche",
                    "it": "livello di volo", "pt": "nível de voo",
                    "fr": "niveau de vol"}
    for language, label in flight_level.items():
        phraseology = phraseology_for(language)
        said = phraseology.traffic_call(
            _aircraft(language), oclock=3, distance_nm=5, motion="same",
            heading=90, traffic="a Cessna", relative_ft=10000)
        assert label not in said.lower(), (language, said)


def test_pilot_takeoff_readback_without_runway_is_localized():
    from meridianatc.atc.language import phraseology_for
    from meridianatc.atc.pilot import PilotSpeech

    expected = {"fr": "autorisé décollage", "es": "autorizado a despegar",
                "de": "start frei", "it": "autorizzati al decollo",
                "pt": "autorizados a descolar"}
    for language, phrase in expected.items():
        aircraft = _aircraft(language)
        said = PilotSpeech(language, phraseology_for(language)).takeoff(
            aircraft, "")
        assert phrase in said.lower(), (language, said)
        assert "cleared for takeoff" not in said.lower(), (language, said)
