"""Jetways for the traffic (MSFS 2024, experimental).

What a running 2024 establishes (LocalTC's windows sessions, read for the
mechanism and the numbers; the code here is MeridianATC's own):

* Only an aircraft the sim's own ATC parked gets its jetway docked --
  ``AICreateParkedATCAircraft``, which takes no position because picking
  the stand is the sim's half of the deal. ``TOGGLE_JETWAY`` does nothing
  to an AI aircraft, so there is no other way.
* The sim parks about six metres off the stand's own point, and picks by
  its own aircraft alone: it will put one on top of a non-ATC aeroplane
  it cannot see. The position therefore has to be read back after it
  answers, and a bad pick is worth removing and asking again.
* A departure pushed back with the jetway on leaves it attached thirty
  metres away, so the jetway static's ATC object is removed and an
  ordinary drivable one created in its place before the push; the jetway
  goes home within about fifteen seconds of the object going.
* Turboprops, the CRJs and the freighters take no jetway even at a jetway
  gate -- their models have no dockable door at its height -- so they are
  parked the ordinary way whatever the setting says.

The flow lives in :mod:`meridianatc.integrations.aitraffic`
(``create_parked_atc``); this module is the decision of who qualifies.
"""

from __future__ import annotations

# Types whose models take no jetway: the turboprops and regional types
# whose doors sit at the wrong height, and the freighters (LocalTC's
# NO_JETWAY_TYPES, the same list, AGPLv3 as this is).
NO_JETWAY_TYPES = frozenset((
    "AT43", "AT45", "AT46", "AT72", "AT75", "AT76", "DH8A", "DH8B", "DH8C",
    "DH8D", "DHC6", "DHC7", "CRJ1", "CRJ2", "CRJ7", "SF34", "SB20", "JS31",
    "JS32", "JS41", "E110", "E120", "E135", "E145", "B190", "D228", "D328",
    "J328", "F50", "BE1900", "MD11F", "A306F", "B733F", "B734F", "B737F",
    "B738F", "B744F", "B748F", "B763F", "B77LF", "A321F", "A333F", "A332F",
))

_LIGHT_WORDS = (
    "C152", "C172", "C182", "DA20", "DA40", "DA42", "DA62", "DIAMOND",
    "PIPER", "PA28", "PA-28", "CUB", "SR22", "CIRRUS",
)


def takes_jetway(type_code: str, title: str = "", operator: str = "") -> bool:
    """Whether this aeroplane should be parked by the sim's ATC for the
    jetway: an airliner whose model takes one. Light aircraft and business
    types never; the turboprops, CRJs and freighters never; a cargo title
    never, whatever the type code says."""
    if not operator:
        return False
    code = (type_code or "").strip().upper()
    if code in NO_JETWAY_TYPES:
        return False
    text = (title or "").upper()
    if "CARGO" in text or "FREIGHT" in text:
        return False
    if any(word in text for word in _LIGHT_WORDS):
        return False
    return bool(code)
