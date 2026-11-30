"""Localized circuit and runway terminology verified against national usage."""

from meridianatc.atc import speech_fr
from meridianatc.atc.phrasebooks import GERMAN


def test_german_upwind_is_the_departure_leg_not_reversed_downwind():
    assert GERMAN.legs["upwind"] == "Abflug"
    assert GERMAN.legs["downwind"] == "Gegenanflug"
    assert GERMAN.legs["crosswind"] == "Querabflug"


def test_french_grass_suffix_cannot_be_confused_with_left():
    assert speech_fr.runway("04G") != speech_fr.runway("04L")
    assert speech_fr.runway("04G").endswith("herbe")
    assert speech_fr.runway("04L").endswith("gauche")
