"""Which kind of aeroplane the pilot is flying, for the first officer.

A checklist and a callout belong to a class of aeroplane, not to a type: a
C172 and a DA40 run the same before-takeoff run-up, an A320 and a 737 call
"eighty knots" and "V one" alike, and nobody calls V1 in a Cessna. Seven
classes: piston single, piston twin, turboprop single, turboprop twin,
business jet, airliner and helicopter. Every class has checklists now;
a helicopter's are thinner, because its systems are.

Nothing in the program classified the pilot's own aeroplane before this.
``fleet.py`` chooses aeroplanes for a field's invented traffic from short
lists, and its "business" list has two turboprops in it (PC12, TBM9);
``handling.is_light`` asks only whether the ground crew bring stairs. So the
class is decided here, from the best evidence there is, in this order:

1. What the simulator says about the model it is flying: ``CATEGORY``
   ("Helicopter"), ``ENGINE TYPE`` and ``NUMBER OF ENGINES``. That is the
   aeroplane itself, whatever its ``ATC MODEL`` claims -- an add-on that
   files itself as "C172" with a turbine conversion is a turboprop.
2. The type's ICAO Doc 8643 description (``L1P`` is a landplane with one
   piston engine), for the types a simulator pilot flies.
3. For a jet, whether it is a business jet: the business jets
   ``turnaround.json`` already lists, else an airline callsign (an airliner)
   or none (a private jet).

With none of it -- a type nobody knows, before the simulator has answered
-- the class is a piston single, the commonest aeroplane in the hobby.
UNVERIFIED: that default is a guess about who flies, not a measurement.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

PISTON_SINGLE = "piston_single"
PISTON_TWIN = "piston_twin"
TURBOPROP_SINGLE = "turboprop_single"
TURBOPROP_TWIN = "turboprop_twin"
BUSINESS_JET = "business_jet"
AIRLINER = "airliner"
HELICOPTER = "helicopter"
# A powered-lift aircraft is not a helicopter and not an ordinary
# aeroplane: it can hover like the first and cruise on the wing like the
# second. FAA JO 7110.65 3-11 treats helicopter and powered-lift surface
# and vertical operations together.
POWERED_LIFT = "powered_lift"

CLASSES: tuple[str, ...] = (PISTON_SINGLE, PISTON_TWIN, TURBOPROP_SINGLE,
                            TURBOPROP_TWIN, BUSINESS_JET, AIRLINER, HELICOPTER,
                            POWERED_LIFT)

# ``ENGINE TYPE`` as the simulator enumerates it: 0 piston, 1 jet, 2 none,
# 3 helicopter turbine, 4 unsupported, 5 turboprop -- the SimConnect
# reference, as the wrapper's own request table (SimConnect/RequestList.py)
# copies it. UNVERIFIED on a running 2024: the SDK's files only show the
# variable's name.
SIM_PISTON, SIM_JET, SIM_NONE, SIM_HELO_TURBINE, SIM_UNSUPPORTED, SIM_TURBOPROP = range(6)

# ICAO Doc 8643 (Aircraft Type Designators) descriptions: the kind of
# aircraft (L landplane, A amphibian, H helicopter), the number of engines,
# and their kind (P piston, T turboprop/turboshaft, J jet). The types are
# the ones the simulator's own fleet, ``fleet.py`` and the title table in
# ``sim/source.py`` name; anything else reaches the simulator's answer or
# the airliner prefixes below.
DOC_8643: dict[str, str] = {
    # piston singles
    "C150": "L1P", "C152": "L1P", "C170": "L1P", "C172": "L1P",
    "C177": "L1P", "C182": "L1P", "C206": "L1P", "C210": "L1P",
    "P28A": "L1P", "PA28": "L1P", "P28R": "L1P", "PA18": "L1P",
    "J3": "L1P", "PA24": "L1P", "PA46": "L1P", "SR20": "L1P", "SR22": "L1P",
    "DA40": "L1P", "DR40": "L1P", "BE36": "L1P", "BE35": "L1P",
    "M20P": "L1P", "M20T": "L1P", "TB20": "L1P", "TB10": "L1P",
    "BL8": "L1P", "A5": "A1P", "CUB": "L1P", "SAVG": "L1P", "VL3": "L1P",
    "C42": "L1P", "DV20": "L1P", "PTS2": "L1P", "EXTR": "L1P", "AT3": "L1P",
    "RV7": "L1P", "RV8": "L1P", "RV10": "L1P", "CRUZ": "L1P",
    # X-Plane 12's light natives the type table otherwise guesses at.
    "A103": "L1P", "L5": "L1P", "CC19": "L1P", "C400": "L1P",
    "PTS1": "L1P", "DHC2": "L1P", "P51": "L1P", "T6": "L1P",
    "ASK21": "L0-", "AS21": "L0-", "GLID": "L0-", "LS8": "L0-", "DG1T": "L0-", "DG10": "L0-",
    "S12G": "L1P", "TAUR": "L0-", "ES30": "L4E",
    "BALL": "B0-", "SHIP": "A0P", "M24": "G1P", "ORNI": "L0-",
    # additional GA / vintage / twin pistons
    "C185": "L1P", "C188": "L1P", "C337": "L2P", "C404": "L2P", "BE60": "L2P",
    "BE95": "L2P", "BE17": "L1P", "BE18": "L2P", "OPCA": "L1P", "P28T": "L1P",
    "PA38": "L1P", "M893": "L1P", "AC50": "L2P", "AC5S": "L2P", "YK18": "L1P",
    "P38": "L2P", "B29": "L4P", "L14": "L2P", "L749": "L4P", "L104": "L4P",
    "B307": "L4P", "AN2": "L1P", "C46": "L2P", "JU52": "L3P", "F5AT": "L3P",
    "TRI": "L3P", "FVII": "L3P", "JN4": "L1P", "NYP": "L1P", "FI15": "L1P",
    "WACO": "L1P", "YMF5": "L1P", "DH82": "L1P", "SPIT": "L1P", "XC99": "L6P",
    # piston twins
    "DA42": "L2P", "DA62": "L2P", "PA34": "L2P", "PA44": "L2P",
    "BE58": "L2P", "BE55": "L2P", "C310": "L2P", "C340": "L2P",
    "P68": "L2P", "DC3": "L2P",
    # turboprop singles
    "TBM9": "L1T", "TBM8": "L1T", "TBM7": "L1T", "PC12": "L1T",
    "PC6T": "L1T", "C208": "L1T", "KODI": "L1T", "AT8T": "L1T",
    "PC21": "L1T", "PC9": "L1T", "M600": "L1T", "EVOT": "L1T",
    "P750": "L1T", "DRCO": "L1T", "DHC2T": "L1T",
    # turboprop twins / quads
    "B350": "L2T", "BE20": "L2T", "BE9L": "L2T", "BE99": "L2T", "B190": "L2T",
    "C441": "L2T", "C408": "L2T", "DHC6": "L2T", "DHC7": "L4T", "D228": "L2T",
    "D328": "L2T", "AT42": "L2T", "AT43": "L2T", "AT45": "L2T", "AT72": "L2T",
    "AT76": "L2T", "DH8A": "L2T", "DH8B": "L2T", "DH8C": "L2T", "DH8D": "L2T",
    "SF34": "L2T", "JS31": "L2T", "JS32": "L2T", "JS41": "L2T", "P31T": "L2T",
    "F27": "L2T", "F50": "L2T", "SH36": "L2T", "SC7": "L2T", "TRIS": "L3P",
    "C130": "L4T", "A400": "L4T", "L188": "L4T", "AN12": "L4T", "AN8": "L2T",
    "C27J": "L2T", "BT67": "L2T", "P180": "L2T",
    # airliners / cargo / business jets
    "A310": "L2J", "A313": "L2J", "A320": "L2J", "A20N": "L2J", "A21N": "L2J",
    "A332": "L2J", "A333": "L2J", "A337": "L2J", "A339": "L2J", "A342": "L4J",
    "A343": "L4J", "A388": "L4J", "B38M": "L2J", "B720": "L4J", "B722": "L3J",
    "B741": "L4J", "B748": "L4J", "BLCF": "L4J", "B772": "L2J", "B78X": "L2J",
    "CV99": "L4J", "DC10": "L3J", "KC10": "L3J", "C17": "L4J", "A225": "L6J",
    "GLF4": "L2J", "F2TH": "L2J", "LJ23": "L2J", "PC24": "L2J",
    # jets the business list below does not have
    "SF50": "L1J",
    # supersonic / experimental / military jets
    "U2": "L1J", "B57": "L2J", "CONC": "L4J", "B2707": "L4J", "B273": "L4J",
    "XB1": "L3J", "OVRT": "L4J", "DKST": "L4J", "SR71": "L2J", "SR72": "L2J",
    "X15": "L1R", "X30": "L4J", "X59": "L1J", "STS": "L0-", "SHU": "L0-",
    "B1": "L4J", "B1B": "L4J", "B2": "L4J", "B47": "L6J", "B52": "L8J",
    "TU60": "L4J", "VULC": "L4J", "F117": "L2J", "F104": "L1J", "F106": "L1J",
    "F15": "L2J", "F16": "L1J", "F22": "L2J", "MG23": "L1J", "MG29": "L2J",
    "SU30": "L2J", "SU37": "L2J", "MIRA": "L1J", "MRF1": "L1J", "LTNG": "L2J",
    "EUFI": "L2J", "JS35": "L1J", "JS37": "L1J", "C101": "L1J", "CM17": "L2J",
    "M311": "L1J",
    # Amphibians and seaplanes -- the 'A' and 'S' kinds -- are the only
    # aeroplanes a water runway serves. The Shin Meiwa pair are
    # four-turboprop flying boats; the Albatross, Catalina, Mallard and
    # Lake are piston amphibians (the Mallard has a turboprop refit).
    "US1": "A4T", "US2": "A4T", "CL41": "A2T", "CL2T": "A2T",
    "U16": "A2P",            # Grumman HU-16/SA-16 Albatross
    "PBY": "A2P", "PBYA": "A2P",  # Consolidated PBY Catalina, both spellings
    "G73": "A2P", "G73T": "A2T",  # Grumman G-73 Mallard, piston and turbo
    "LAKE": "A1P",           # Lake LA-4 family; the Icon A5 is above
    "G21": "A2P", "G21T": "A2T", "SSEA": "A2T", "H4": "S8P",
    "FN33": "A1P", "RC3": "A1P", "SEAB": "A1P",
    # the F-14 is a fighter, which the class table has no word for; a
    # twin-jet with no airline lands as a business jet, the closest fit
    "F14": "L2J", "F4": "L2J", "F18S": "L2J", "A10": "L2J",
    "L39": "L1J", "F35": "L1J",
    # Powered lift. ICAO Doc 8643 uses the T aircraft kind for a
    # tiltrotor; the STOVL jets keep their landplane descriptions, so
    # they are marked explicitly below rather than discovered from the
    # description alone.
    "V22": "T2T", "A609": "T2T", "AW69": "T2T",
    "HAR": "L1J", "AV8B": "L1J",
    "ALIA": "T5E", "A250": "T5E", "JBY4": "T6E", "AMID": "T6E",
    "JAS4": "T6E", "MDNT": "T6E", "PELI": "T4J",
    # helicopters
    "R22": "H1P", "R44": "H1P", "R66": "H1T",
    # Guimbal Cabri G2: ICAO Doc 8643 designator CBRI, while MSFS/X-Plane
    # model metadata also uses G2CA. Accept both as the same rotorcraft.
    "CBRI": "H1P", "G2CA": "H1P",
    "B47J": "H1P", "SCOU": "H1T", "WASP": "H1T", "UH1": "H1T",
    "AS50": "H1T", "AS55": "H2T", "EC30": "H1T", "B06": "H1T", "B407": "H1T",
    "EC35": "H2T", "EC45": "H2T", "H145": "H2T", "H160": "H2T",
    "S76": "H2T", "S64": "H2T", "EC25": "H2T", "H47": "H2T", "AS32": "H2T",
    "A109": "H2T", "A139": "H2T", "B412": "H2T",
    "H125": "H1T", "H225": "H2T", "B47G": "H1P",
    "CH53": "H3T", "H53": "H3T", "H53S": "H3T",
    "EH10": "H3T", "AW10": "H3T", "S61": "H2T",
    "ROTO": "H2T", "S97": "H1T",
}

#: Model/file type aliases that are the same airframe in Doc 8643. The
#: canonical spelling is the value, so every profile, limit and checklist
#: lookup sees one key.
TYPE_ALIASES: dict[str, str] = {
    "G2CA": "CBRI",       # Guimbal Cabri G2
    # ICAO Doc 8643 / FAA JO 7360.1 assign BE58 to the Baron 58; some
    # connectors and model titles spell it B58.
    "B58": "BE58",
}


def canonical_type(type_code: str) -> str:
    """The canonical upper-case ICAO designator, folding known aliases."""
    code = (type_code or "").strip().upper()
    return TYPE_ALIASES.get(code, code)


# The airliners' designators begin like this; all of them are jets.
_AIRLINER_PREFIXES = ("A3", "A2", "B7", "B3", "BCS", "A19", "A20", "A21",
                      "E17", "E19", "E29", "E75", "CRJ", "MD8", "MD9", "MD1",
                      "B46", "RJ", "F70", "F100", "SU9", "C919", "A22")

TURNAROUND = Path(__file__).with_name("turnaround.json")


@lru_cache(maxsize=1)
def business_jets() -> frozenset[str]:
    """The business jets the ground handling already knows, plus a few."""
    try:
        table = json.loads(TURNAROUND.read_text(encoding="utf-8"))
        listed = {code for code, profile in table.get("types", {}).items()
                  if profile == "business"}
    except (OSError, ValueError):
        listed = set()
    return frozenset(listed | {"SF50", "HA4T", "C25M"})


@dataclass(frozen=True)
class AircraftClass:
    name: str
    #: What decided it, for ``logs crew``.
    why: str
    #: Nothing was known: the commonest class for want of anything better,
    #: which is no evidence against what the pilot said
    #: (``profile.FlightProfile.questioned``).
    guessed: bool = False

    @property
    def checklists(self) -> bool:
        return True


def _from_description(description: str) -> str:
    kind, engines, power = description[0], int(description[1]), description[2]
    if kind == "H":
        return HELICOPTER
    if kind == "T":
        return POWERED_LIFT
    if power in ("P", "-", "E"):
        return PISTON_SINGLE if engines <= 1 else PISTON_TWIN
    if power == "T":
        return TURBOPROP_SINGLE if engines <= 1 else TURBOPROP_TWIN
    return ""                      # a jet: business or airliner, decided below


def _jet(code: str, engines: int, airline: bool, said: str) -> AircraftClass:
    if code in business_jets():
        return AircraftClass(BUSINESS_JET, f"{said}, {code} is a business jet")
    if code.startswith(_AIRLINER_PREFIXES):
        return AircraftClass(AIRLINER, f"{said}, {code} is an airliner")
    if engines >= 3:
        return AircraftClass(AIRLINER, f"{said}, {engines} engines")
    if airline:
        return AircraftClass(AIRLINER, f"{said}, an airline callsign")
    return AircraftClass(BUSINESS_JET, f"{said}, no airline")


_POWERED_LIFT_CODES = frozenset({
    "HAR", "AV8B", "ALIA", "A250", "MDNT", "JAS4", "JBY4", "AMID",
    "ROTO", "PELI", "VOLO", "D031", "DO31", "ES30",
})

# Title fragments for powered-lift aircraft that may carry no Doc 8643
# designator. "archer" alone is deliberately absent: it is also a Piper
# Archer (P28A), an ordinary piston single. Only the eVTOL Archer
# Midnight/A250 and the other named VTOL types match.
_POWERED_LIFT_TITLE_FRAGMENTS = (
    "beta alia", "alia 250", "archer midnight", "archer aviation midnight",
    "archer a250", "joby s4", "joby",
    "volocity", "volocopter", "jetson one", "osprey", "harrier",
    "rotodyne", "pelican",
)


_HELI_WORDS = (
    "helicopter", "rotorcraft", "cabri", "guimbal", "robinson", "sikorsky",
    "huey", "alouette", "agusta", "chinook",
)
_HELI_MODEL_RE = re.compile(
    r"\b(?:r\s?22|r\s?44|r\s?66|s\s?61|s\s?64|s\s?76|h\s?125|h\s?135|"
    r"h\s?145|h\s?160|h\s?225|as\s?350|ec\s?135|ec\s?145|uh\s?1h?|"
    r"bell\s?(?:47\w*|206\w*|407\w*|412\w*)|ch\s?47|ch\s?53|ah\s?64|ka\s?32|"
    r"mi\s?(?:8|17)|aw\s?109|aw\s?139)\b")


def _helicopter_said(title: str) -> bool:
    """Whether the model title itself names a rotorcraft."""
    said = (title or "").lower().replace("-", " ").replace("_", " ")
    return any(word in said for word in _HELI_WORDS) \
        or bool(_HELI_MODEL_RE.search(said))


def powered_lift_type(type_code: str = "", title: str = "") -> bool:
    """Whether the evidence names a VTOL/STOVL powered-lift aircraft.

    ICAO Doc 8643 marks tiltrotors with the T aircraft kind, but the
    STOVL jets keep the landplane descriptions they share with their
    conventional kin. HAR/AV8B are inherently STOVL; F35 is shared by
    the A, B and C, so only the B in the model title is evidence.

    A known Doc 8643 landplane or helicopter designator outranks a loose
    title fragment, so an add-on title containing "Osprey" or similar
    cannot turn a known fixed-wing type into powered lift. Explicit T
    kinds and known powered-lift designators are checked first.
    """
    code = canonical_type(type_code)
    description = DOC_8643.get(code, "")
    if description[:1] == "T" or code in _POWERED_LIFT_CODES:
        return True
    said = (title or "").lower().replace("-", " ").replace("_", " ")
    if code == "F35":
        return bool("f35b" in said.replace(" ", "") or "stovl" in said)
    if description:
        # A conventional type already named by Doc 8643: broad title words
        # do not override the designator.
        return False
    return any(fragment in said
               for fragment in _POWERED_LIFT_TITLE_FRAGMENTS)


def classify(type_code: str = "", *, engine_type: int | None = None,
             engines: int = 0, category: str = "", title: str = "",
             airline: bool = False) -> AircraftClass:
    """The class of the pilot's aeroplane.

    ``engine_type``, ``engines`` and ``category`` are the simulator's
    ``ENGINE TYPE``, ``NUMBER OF ENGINES`` and ``CATEGORY``, None/0/"" when
    it has not said; ``airline`` is whether the flight has an airline
    callsign.
    """
    code = canonical_type(type_code)
    if powered_lift_type(code, title):
        return AircraftClass(POWERED_LIFT,
                             f"the type is powered lift/STOVL: {code}")
    if (category or "").strip().lower() == "helicopter" \
            or engine_type == SIM_HELO_TURBINE:
        return AircraftClass(HELICOPTER, "the simulator: a helicopter")
    description = DOC_8643.get(code)
    if description and description[:1] == "H":
        return AircraftClass(HELICOPTER,
                             f"ICAO Doc 8643: {code} is {description}")
    if _helicopter_said(title):
        return AircraftClass(HELICOPTER, "the model title: a helicopter")
    if engine_type in (SIM_PISTON, SIM_TURBOPROP) and engines > 0:
        piston = engine_type == SIM_PISTON
        name = ((PISTON_SINGLE if engines == 1 else PISTON_TWIN) if piston
                else (TURBOPROP_SINGLE if engines == 1 else TURBOPROP_TWIN))
        kind = "piston" if piston else "turboprop"
        return AircraftClass(name, f"the simulator: {engines} {kind}")
    if engine_type == SIM_JET:
        return _jet(code, engines, airline, "the simulator: a jet")

    if description:
        if code in ("HAR", "AV8B"):
            return AircraftClass(POWERED_LIFT,
                                 f"ICAO Doc 8643 plus the STOVL type: {code}")
        name = _from_description(description)
        if name:
            return AircraftClass(name, f"ICAO Doc 8643: {code} is {description}")
        return _jet(code, int(description[1]), airline,
                    f"ICAO Doc 8643: {code} is {description}")
    if code in business_jets() or code.startswith(_AIRLINER_PREFIXES):
        return _jet(code, 0, airline, "the type")
    return AircraftClass(PISTON_SINGLE,
                         f"nothing known about {code or 'the type'}: "
                         "the commonest class", guessed=True)


def of_state(state) -> AircraftClass:
    """The class from an :class:`~meridianatc.sim.state.AircraftState`."""
    engine_type = getattr(state, "engine_type", -1)
    if engine_type is None:
        engine_type = -1
    return classify(getattr(state, "type_code", "") or "",
                    engine_type=None if engine_type < 0 else engine_type,
                    engines=getattr(state, "engine_count", 0) or 0,
                    category=getattr(state, "category", "") or "",
                    title=getattr(state, "title", "") or "",
                    airline=bool(getattr(state, "airline", "")))


# The parking-space radius each class needs, in metres -- about half the
# wingspan of the bigger types in it. A stand's ``radius`` is the same
# measure (``meridianatc.atc.ground``); these feed the stand picker's
# minimum, so a mid-size aeroplane fits a mid-size stand without being
# parked under an airliner's wing.
STAND_RADIUS_M: dict[str, float] = {
    PISTON_SINGLE: 5.0,
    PISTON_TWIN: 6.5,
    TURBOPROP_SINGLE: 5.0,
    TURBOPROP_TWIN: 12.0,
    BUSINESS_JET: 9.0,
    AIRLINER: 15.0,
    HELICOPTER: 5.0,
    # V-22/AW609 span and rotating diameter need much more room than a
    # light helicopter; the jets are smaller but still not light-plane stands.
    POWERED_LIFT: 13.0,
}


def stand_radius_m(class_name: str) -> float:
    """The stand radius the class needs, or the light figure if unknown."""
    return STAND_RADIUS_M.get(class_name, STAND_RADIUS_M[PISTON_SINGLE])


# Light conventional-gear types operate from short grass strips. These
# figures are planning minima, not POH takeoff distances; the families
# line up with tailwheel.TAILWHEEL_TYPES (C180/C185/C170/C120/C140 and
# the Piper Cub family), plus the Air Tractor AT-8T which the ground
# handling helper does not yet list. Heavier taildraggers (DC-3,
# Trimotor, warbirds) keep the longer default below.
_LIGHT_TAILWHEEL_MIN_RUNWAY_FT: dict[str, int] = {
    "C120": 1800, "C140": 1800, "C170": 1800,
    "C180": 2000, "C185": 2000, "C188": 2000, "C195": 2500,
    "PA11": 1600, "PA12": 1700, "PA14": 1700, "PA15": 1700,
    "PA16": 1700, "PA18": 1800, "PA20": 1700, "PA25": 1800,
    "J3": 1700, "CUB": 1700, "SAVG": 1800, "CC19": 1800,
    "BL8": 2000, "AT8T": 2000, "DHC2": 2000, "DHC3": 2200,
    "AN2": 2200, "L5": 1700, "STIL": 1800, "L6": 2200, "L19": 1800,
    "JN4": 1800, "DH82": 1900, "NYP": 1800, "FI15": 2000,
    "RV7": 1800, "RV8": 1800, "RV14": 2000,
    "CH7A": 1600, "CH7B": 1700, "PTS1": 1800, "PTS2": 2000,
    "EXTR": 1800, "EDGE": 1800, "MX2": 1800,
    "SU26": 1800, "SU29": 1800, "SU31": 1800,
    "YAK52": 1900, "YAK55": 1900, "ST75": 1800,
    "WACO": 1800, "YMF5": 1800, "DRCO": 1800,
}


def min_runway_ft(type_code: str) -> int:
    """Feet of runway the type is planned to want.

    The figure a crew uses to say a field can take the aeroplane, shared
    by everything that picks a destination for it -- the autonomous
    chain flights, the mission planner and the emergency divert. A
    planning number rather than the performance manual's bare minimum:
    it is the shortest strip the aeroplane is ever aimed at on its own.
    """
    code = canonical_type(type_code)
    if code in _LIGHT_TAILWHEEL_MIN_RUNWAY_FT:
        return _LIGHT_TAILWHEEL_MIN_RUNWAY_FT[code]
    if code in ("C152", "C172", "C182", "PA28", "DA40", "SR22", "BE36",
                "TB20", "RV10", "BE58"):
        return 2500
    # A water strip for an amphibian is marked by the same gate; the
    # figures are the type's own water-run or runway figures.
    if code in ("LAKE", "SEAB", "A5"):
        return 2000
    if code in ("US1", "US2"):
        # ShinMaywa's published STOL figure is about a quarter of an
        # airliner's field; a little more is the planning number.
        return 3000
    if code in ("U16", "PBY", "PBYA", "G73", "G73T"):
        return 3500
    if code == "V22":
        # Rolling takeoff is normal when weight or density altitude makes
        # the hover expensive; the published planning figure is a short
        # strip rather than the zero roll a light vertical lift can make.
        return 1500
    if code in ("HAR", "AV8B"):
        return 1200
    if code in ("ALIA", "A250", "JAS4", "MDNT", "A609", "AW69",
                "VOLO", "JBY4", "AMID", "ES30") \
            or DOC_8643.get(code, "")[:1] == "T":
        # Vertical takeoff / landing capable powered-lift (ALIA-250 / eVTOL / AW609).
        return 500
    if code == "F35":
        # The designator covers the CTOL A and carrier C as well as the
        # STOVL B, so the conservative conventional figure remains the plan.
        return 5000
    if code == "U2":
        # A fragile sailplane that cannot slip; it is only ever aimed at
        # a long strip.
        return 6000
    if code == "B57":
        return 7000
    if code == "CONC":
        return 9000
    if code == "B2707":
        return 10000
    if code in ("TBM9", "PC12", "C25A", "C25C", "C525", "E55P", "E50P",
                "AT76", "DH8D", "C208", "BE9L", "EVOT", "SF50"):
        return 4000
    if code in ("CRJ7", "CRJ9", "E170", "E175", "E190", "E195",
                "F2TH", "H25B", "LJ45", "LJ60", "C680", "C750", "G280"):
        return 5500
    # Widebodies MUST precede the generic A3*/B7* narrowbody prefix check.
    if code in ("A310", "A313", "A332", "A333", "A337", "A339", "A342", "A343",
                "A346", "A359", "A35K", "A388", "A3ST", "A225", "B741", "B742",
                "B743", "B744", "B748", "BLCF", "B763", "B764", "B772", "B77W",
                "B77L", "B77X", "B788", "B789", "B78X", "C17", "C5", "B52",
                "MD11", "DC10"):
        return 9000
    if code.startswith(("A3", "B73", "B38", "B39", "B75", "MD8")):
        return 7000
    return 6000


def amphibious(type_code: str, on_floats: bool = False) -> bool:
    """Whether the type can take the water: an amphibian ('A' kind) or a
    seaplane ('S' kind) in its Doc 8643 entry.

    ``on_floats`` is the simulator's own word that the airframe carries
    floats -- a landplane's float variant still reports the landplane's
    code, so a C172 on floats needs the flag where a US-2 does not."""
    return bool(on_floats) or \
        DOC_8643.get(canonical_type(type_code), "L")[0] in "AS"


def runway_usable(runway, type_code: str = "",
                  on_floats: bool = False) -> bool:
    """Whether a runway can take the type: long enough, on a surface it
    can use.

    Water serves the amphibians only; a strip the database knows is
    soft serves only the aeroplanes small enough to want one. A surface
    the data does not name gets the benefit of the doubt, or every
    field with missing rows would be refused.
    """
    if (getattr(runway, "length_ft", 0.0) or 0.0) \
            < min_runway_ft(type_code):
        return False
    surface = (getattr(runway, "surface", "") or "").upper()
    if "WAT" in surface:
        return amphibious(type_code, on_floats)
    if surface and not getattr(runway, "is_hard", True):
        return min_runway_ft(type_code) <= 2500
    return True


def airport_usable(airport, runways, type_code: str = "",
                   helicopter: bool = False, on_floats: bool = False,
                   title: str = "") -> bool:
    """Whether the field can take the aircraft: a kind of airport it can
    land at, with at least one runway it can use.

    ``runways`` is the nav database's list for the field -- anything
    carrying ``length_ft`` and ``surface``. A helicopter wants a pad,
    not a strip; an amphibian is the only aeroplane a seaplane base
    serves; the heavies want a second runway to take a failure on, or
    a single one with room to spare.
    """
    kind = (getattr(airport, "type", "") or "")
    classified = classify(type_code, title=title)
    if helicopter or classified.name == HELICOPTER:
        return kind in ("heliport", "small_airport", "medium_airport",
                        "large_airport")
    if classified.name == POWERED_LIFT:
        # A powered-lift aircraft may use a runway conventionally or a pad
        # vertically. The F-35 is only classified POWERED_LIFT when the
        # title identifies the STOVL B variant (``powered_lift_type``), so
        # the shared CTOL/CV F35 code alone never opens a heliport.
        return kind in ("heliport", "small_airport", "medium_airport",
                        "large_airport")
    allowed = ["large_airport", "medium_airport", "small_airport"]
    if amphibious(type_code, on_floats):
        allowed.append("seaplane_base")
    if kind not in allowed:
        return False
    usable = [rw for rw in runways
              if runway_usable(rw, type_code, on_floats)]
    if not usable:
        return False
    heavies = ("A388", "B744", "B748", "B77W", "B77L", "B77X", "A35K",
               "CONC", "B2707")
    return not (canonical_type(type_code) in heavies
                and len(usable) < 2
                and not any((rw.length_ft or 0.0) >= 10000
                            for rw in usable))


__all__ = ["AIRLINER", "AircraftClass", "BUSINESS_JET", "CLASSES", "DOC_8643",
           "HELICOPTER", "PISTON_SINGLE", "PISTON_TWIN", "POWERED_LIFT",
           "STAND_RADIUS_M", "TURBOPROP_SINGLE", "TURBOPROP_TWIN",
           "TYPE_ALIASES", "airport_usable", "amphibious", "canonical_type",
           "classify", "min_runway_ft", "of_state", "runway_usable",
           "stand_radius_m"]
