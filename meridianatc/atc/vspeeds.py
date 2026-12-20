"""The speeds a takeoff and an approach are flown at, with where each comes
from.

The first officer calls "rotate" and, on a jet, "V one" and "V two"; the
"speed" deviation call needs an approach speed; and the invented traffic
rotates at a speed too. None of it may be made up. So a speed is taken, in
this order, from:

1. what the pilot said this flight ("speeds one four five, one four seven,
   one five two", "approach speed sixty five");
2. what the model itself declares to the simulator (``DESIGN SPEED MIN
   ROTATION``, then ``DESIGN TAKEOFF SPEED``) -- the rotation speed only;
3. the table below, each entry with its source;
4. the class's figure, marked unverified -- the rotation speed only, so
   the first officer can say "rotate" and never a V1 nobody gave.

The jets are the hard case. Their speeds depend on the day's weight,
temperature, runway and flap, and come from the operator's performance
tool; no single figure is published. The table gives a jet a V1 only where
a document states a set at a stated weight (the 737-800 below), flagged
unverified because that weight is not today's, and otherwise a rotation
speed alone. A pilot who says their speeds gets them called.

This replaces ``flying.ROTATE_KT``, which had a figure per type and no
source for any of them.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

from .aircraft_class import (
    AIRLINER,
    BUSINESS_JET,
    HELICOPTER,
    PISTON_SINGLE,
    PISTON_TWIN,
    POWERED_LIFT,
    TURBOPROP_SINGLE,
    TURBOPROP_TWIN,
)


@dataclass(frozen=True)
class Speeds:
    """Indicated knots; None where nothing gives one."""

    vr: float
    v1: float | None = None
    v2: float | None = None
    # The speed the final approach is flown at (VREF plus the type's
    # additive, or the handbook's "final approach" figure).
    vapp: float | None = None
    source: str = ""
    unverified: bool = False


@dataclass(frozen=True)
class Stated:
    """What the pilot said this flight. None for what they did not."""

    v1: float | None = None
    vr: float | None = None
    v2: float | None = None
    vapp: float | None = None


def _u(vr, source, **more) -> Speeds:
    return Speeds(vr=vr, source=f"UNVERIFIED: {source}", unverified=True,
                  **more)


# The sourced entries first. Where the handbook gives a range the middle of
# it, where it gives a figure by weight the one near a typical training
# weight -- and the source says which.
TABLE: dict[str, Speeds] = {
    "C172": Speeds(
        vr=55, vapp=65,
        source="Cessna 172S Information Manual, normal procedures: rotate at "
               "55 KIAS; normal landing approach 60-70 KIAS with 30 degrees of "
               "flap (65 used), as the C172 maneuver guides of Thrust Flight "
               "and Southeastern Oklahoma State University repeat it"),
    "PA28": Speeds(
        vr=60, vapp=66,
        source="Piper PA-28-181 Archer III checklist (Middle Georgia State "
               "University, 2024): normal rotation 60 KIAS; Thrust Flight's "
               "Archer guide the same. The approach figure is UNVERIFIED",
        unverified=True),
    "DA40": Speeds(
        vr=59, vapp=70,
        source="Diamond Flight Training DA40 normal procedures card, ed. 1.3: "
               "rotation 56-67 KIAS by weight (59 at about 1,050 kg), VREF 70 "
               "KIAS at 1,000 kg; it does not replace the AFM"),
    "SR22": Speeds(
        vr=70, vapp=80,
        source="Cirrus SR22 POH as quoted by its pilots: rotate smoothly at "
               "70-73 KIAS; 80 KIAS on final"),
    "TBM9": Speeds(
        vr=90, vapp=85,
        source="TBM 930: rotate at 90 KIAS with takeoff flap (a pilot quoting "
               "the PIM, flightsim.com); VREF 83 KIAS at maximum landing "
               "weight, flown as 85 (AOPA Turbine Pilot, January 2021)"),
    "C25A": _u(105, "Citation CJ2: the AFM's speeds are by weight and none "
                    "is published; a typical rotation figure"),
    "A320": _u(140, "A320: the speeds come from the day's performance "
                    "calculation and no single figure is published; a "
                    "mid-weight rotation figure"),
    "B738": Speeds(
        v1=128, vr=132, v2=141, vapp=140,
        source="UNVERIFIED: 737-800 at 60.7 t, flaps 5 and landing flaps 30, "
               "from PMFlight's 737 Technical training aid -- not Boeing's "
               "data, and not today's weight",
        unverified=True),
    # The X-Plane 12 native fleet, from its own manuals (x-plane.com/support/
    # manuals/). The jets' speeds are by weight; where the manual prints an
    # example set at a stated weight the entry is unverified, as the 738's.
    # The ICAO type designator is B58, not BE58: keyed wrong the lookup
    # missed entirely and the class fallback rotated the Baron at 140
    # knots -- the 08:45 roll that held the centreline beautifully to
    # 89 and never rotated, because it never could.
    "B58": Speeds(
        vr=85, vapp=95,
        source="X-Plane 12 Beechcraft Baron 58 manual: rotate at 85 KIAS; "
               "normal approach ~95 KIAS, Vso 74"),
    "BE58": Speeds(
        vr=85, vapp=95,
        source="Alias of B58 for connectors that report the long form"),
    "PA18": Speeds(
        vr=40, vapp=50,
        source="X-Plane 12 Piper PA-18 Super Cub manual: rotate at 40 KIAS; "
               "final approach ~50 KIAS, Vso 33"),
    "RV10": Speeds(
        vr=65, vapp=75,
        source="X-Plane 12 Van's RV-10 manual: rotate at 65 KIAS; final "
               "approach ~75 KIAS, Vso 56"),
    "EVOT": Speeds(
        vr=77, vapp=90,
        source="X-Plane 12 Lancair Evolution manual: rotate at 77 KIAS; "
               "final approach ~90 KIAS, Vso 61"),
    "BE9L": Speeds(
        vr=90, vapp=100,
        source="X-Plane 12 Beechcraft King Air C90B manual: rotate at ~90 "
               "KIAS; final approach ~100 KIAS"),
    "SF50": Speeds(
        vr=90, vapp=95,
        source="X-Plane 12 Cirrus Vision SF50 manual: rotate at 90 KIAS; "
               "full-flap landing 87 KIAS, Vso 67"),
    "F14": Speeds(
        vr=150, vapp=130,
        source="X-Plane 12 Grumman F-14 manual: rotate at 150 KIAS; "
               "on-speed approach ~130 KIAS"),
    "C750": Speeds(
        vr=145, vapp=132,
        source="X-Plane 12 Citation X manual: rotate at 145 KIAS; landing "
               "reference 132 KIAS (Vso 115, Vx 270, Vy 300)"),
    "ALIA": _u(75, "BETA ALIA-250 / electric lift-cruise eVTOL: vertical "
                   "takeoff or 75 kt wingborne transition", vapp=75),
    "A250": _u(75, "BETA ALIA-250 / electric lift-cruise eVTOL: vertical "
                   "takeoff or 75 kt wingborne transition", vapp=75),
    "ASK21": Speeds(vr=38, vapp=50,
                    source="Schleicher ASK 21 Flight Manual: aerotow/winch "
                           "unstick ~38 KIAS, approach 49-54 KIAS"),
    "AS21": Speeds(vr=38, vapp=50,
                   source="Schleicher ASK 21 (XP12 ICAO AS21)"),
    "DA62": _u(75, "Diamond DA62 twin", vapp=82),
    "C208": _u(70, "Cessna 208B Grand Caravan", vapp=78),
    "DHC2": _u(55, "de Havilland DHC-2 Beaver", vapp=62),
    "DHC6": _u(65, "de Havilland DHC-6 Twin Otter", vapp=74),
    "DC3": _u(75, "Douglas DC-3", vapp=84),
    "B350": _u(104, "Beechcraft King Air 350", vapp=106),
    "C25C": _u(110, "Cessna Citation CJ4", vapp=112),
    "C700": _u(122, "Cessna Citation Longitude", vapp=120),
    "X15": _u(180, "North American X-15 unpowered landing", vapp=195),
    "X30": _u(190, "X-30 NASP concept", vapp=180),
    "STS": _u(195, "Space Shuttle orbiter unpowered landing", vapp=200),
    "SHU": _u(195, "Space Shuttle orbiter unpowered landing", vapp=200),
    "X59": _u(170, "X-59 experimental jet", vapp=165),
    "DKST": _u(175, "Darkstar hypersonic concept", vapp=180),
    "MD82": Speeds(
        v1=125, vr=130, v2=139, vapp=137,
        source="UNVERIFIED: X-Plane 12 MD-82 manual's example speeds at a "
               "stated weight; final approach 133-140 KIAS",
        unverified=True),
    "B744": _u(170, "747-400: the manual's speeds are by weight and none "
                    "is published; a mid-range rotation figure; final "
                    "approach 130-140 KIAS",
               vapp=135),
    # The unusual add-ons pilots fly, all UNVERIFIED -- none publishes a
    # single set of speeds the table could quote. The figures are each
    # type's commonly quoted takeoff/approach numbers, not a handbook's.
    "V22": _u(60, "MV-22 powered-lift white paper/NATOPS-derived figures: "
                  "rolling takeoff rotation about 60 KIAS; running landing "
                  "final is weight/nacelle dependent, 50-80 KIAS",
              vapp=70),
    "A609": _u(60, "AW609 tiltrotor: no public handbook figures; planned "
                   "as the V-22 class of powered lift",
               vapp=70),
    "HAR": _u(100, "AV-8B NATOPS-derived figures: nozzle rotation around "
                   "100 KIAS at a representative short-takeoff weight; "
                   "conventional threshold about 135 KIAS",
              vapp=135),
    "AV8B": _u(100, "AV-8B NATOPS-derived figures: nozzle rotation around "
                    "100 KIAS at a representative short-takeoff weight; "
                    "conventional threshold about 135 KIAS",
               vapp=135),
    "F35": _u(150, "F-35: no public handbook figures; a conventional "
                   "fighter rotation/approach figure rather than the B "
                   "variant's STOVL modes",
              vapp=160),
    "U2": _u(80, "U-2 Dragonlady: a jet sailplane's takeoff and "
                 "near-stall approach figures"),
    "B57": _u(115, "WB-57 Canberra: a mid-weight rotation figure",
              vapp=135),
    "CONC": Speeds(
        v1=175, vr=197, v2=215, vapp=170,
        source="UNVERIFIED: Concorde's published figures are by weight; "
               "a heavy takeoff (rotate ~197 KIAS, V2 ~215) and a "
               "landing-weight VREF around 170 KIAS",
        unverified=True),
    "B2707": _u(190, "Boeing 2707-300 (Devinci for X-Plane 12): no handbook "
                     "figures published; as the era's other SST",
                v2=210, vapp=165),
    "B273": _u(190, "Boeing 2707-300 (XP12 ICAO B273)", v2=210, vapp=165),
    "US1": _u(95, "Shin Meiwa US-1: a STOL flying boat's water run",
              vapp=90),
    "US2": _u(95, "Shin Meiwa US-2: a STOL flying boat's water run",
              vapp=90),
    "U16": _u(95, "HU-16 Albatross", vapp=105),
    "PBY": _u(70, "PBY Catalina", vapp=80),
    "PBYA": _u(70, "PBY Catalina", vapp=80),
    "G73": _u(85, "Grumman Mallard", vapp=95),
    "G73T": _u(90, "Grumman Turbo Mallard", vapp=95),
    "LAKE": _u(57, "Lake LA-4 amphibian", vapp=65),
    "SEAB": _u(50, "Republic RC-3 Seabee", vapp=62),
}
# The rotary entries: no rotation speed -- vr stays 0 -- but an approach
# speed, for the "speed" deviation call on the circuit. All UNVERIFIED:
# each type's POH figure at a typical weight, and the light singles'
# "normal approach" ranges.
for _code, _vapp in {
        "R22": 55, "CBRI": 60, "R44": 65, "R66": 70, "AS50": 65, "AS55": 65,
        "EC30": 60, "B06": 55, "B407": 70, "EC35": 65, "EC45": 75,
        "H125": 65, "H145": 75, "H160": 80, "S76": 80, "A109": 70,
        "A139": 75, "B412": 75, "UH1": 65, "S64": 70, "H47": 80,
        "EC25": 75, "H225": 80, "AS32": 75, "B47J": 55, "B47G": 55,
        "CH53": 85, "H53": 85, "H53S": 85, "EH10": 80, "AW10": 80,
        "S61": 75, "S97": 80, "ROTO": 75, "SCOU": 55, "WASP": 60}.items():
    TABLE[_code] = _u(0, f"a helicopter's approach speed (~{_vapp} kt)",
                      vapp=float(_vapp))
del _code, _vapp

TABLE["P28A"] = TABLE["PA28"]
TABLE["TBM8"] = TABLE["TBM7"] = replace(TABLE["TBM9"], unverified=True,
                                        source="UNVERIFIED: as the TBM 930")

# The traffic's other types, kept from the table this one replaced so a 777
# is still on the runway when an A320 has gone. None is sourced: a
# mid-range weight's rotation speed.
for _code, _vr in {
        "A319": 135, "A20N": 140, "A321": 150, "A21N": 148, "A306": 150,
        "A333": 155, "A359": 155, "A388": 160, "B38M": 148, "B37M": 145,
        "B752": 145, "B753": 150, "B763": 150, "B77W": 170, "B77L": 165,
        "B788": 155, "B789": 160, "B78X": 162, "E190": 135, "E195": 138,
        "E75L": 130, "CRJ9": 140, "AT76": 110, "AT3": 105, "DH8D": 115,
        "PC12": 80, "C152": 50, "C182": 60, "PA34": 75, "DA42": 70,
        "BE36": 70, "TB20": 70}.items():
    TABLE.setdefault(_code, _u(_vr, "a mid-range weight's rotation speed"))
del _code, _vr

# The class's figures, for a type the table does not have.
CLASS_FIGURES: dict[str, Speeds] = {
    PISTON_SINGLE: _u(55, "a light single's rotation speed", vapp=65),
    PISTON_TWIN: _u(75, "a light twin's rotation speed", vapp=85),
    TURBOPROP_SINGLE: _u(85, "a single turboprop's rotation speed", vapp=85),
    TURBOPROP_TWIN: _u(105, "a twin turboprop's rotation speed"),
    BUSINESS_JET: _u(110, "a business jet's rotation speed"),
    AIRLINER: _u(140, "an airliner's rotation speed"),
    HELICOPTER: _u(0, "a helicopter does not rotate", vapp=65),
    POWERED_LIFT: _u(65, "a powered-lift aircraft's conversion/short-takeoff speed", vapp=70),
}


def table_speeds(type_code: str, aircraft_class: str = AIRLINER) -> Speeds:
    """The table's entry, or the class's figure."""
    code = (type_code or "").strip().upper()
    if code in TABLE:
        return TABLE[code]
    return CLASS_FIGURES.get(aircraft_class, CLASS_FIGURES[AIRLINER])


def speeds_for(type_code: str, aircraft_class: str, *,
               stated: Stated | None = None, min_rotation_kt: float = 0.0,
               design_takeoff_kt: float = 0.0) -> Speeds:
    """The speeds to call this flight, best evidence first."""
    found = table_speeds(type_code, aircraft_class)
    # The model's own rotation figure stands where it says one --
    # a simulator that publishes none answers a negative sentinel,
    # and DESIGN TAKEOFF SPEED is the climb-away, not the unstick:
    # rotating at it flies the ground run on, so it is pulled back
    # to the rotate speed the way ``_perf``'s declared block does.
    if min_rotation_kt and min_rotation_kt > 0.0:
        sim_vr = float(min_rotation_kt)
    elif design_takeoff_kt and design_takeoff_kt > 0.0:
        sim_vr = float(design_takeoff_kt) * 0.9
    else:
        sim_vr = 0.0
    if sim_vr:
        which = ("DESIGN SPEED MIN ROTATION"
                 if min_rotation_kt and min_rotation_kt > 0.0
                 else "DESIGN TAKEOFF SPEED")
        found = replace(found, vr=float(sim_vr), unverified=False,
                        source=f"the simulator: the model's {which}; "
                               f"the rest from {found.source}")
        # The table's other speeds were built for its own VR: swapped
        # under a faster model VR they can order wrongly -- V1 above VR
        # calls rotate before the decision, V2 below it calls safety
        # speed before the wheels leave. Keep the order.
        v1 = min(found.v1, found.vr) if found.v1 else found.v1
        v2 = max(found.v2, found.vr + 10.0) if found.v2 else found.v2
        if v1 != found.v1 or v2 != found.v2:
            found = replace(found, v1=v1, v2=v2)
    if stated is not None and any(v is not None for v in (
            stated.v1, stated.vr, stated.v2, stated.vapp)):
        found = replace(
            found,
            v1=stated.v1 if stated.v1 is not None else found.v1,
            vr=stated.vr if stated.vr is not None else found.vr,
            v2=stated.v2 if stated.v2 is not None else found.v2,
            vapp=stated.vapp if stated.vapp is not None else found.vapp,
            source=f"the pilot, this flight; the rest from {found.source}")
    return found


# Where the traffic rotates at another figure than the table's: the table
# gives a type's speeds at the weight its source states, and an airliner
# rotating at that light weight after a thousand metres looks wrong from
# the tower.
TRAFFIC_VR: dict[str, float] = {
    # UNVERIFIED: a 737-800 at about 70 t, rotating at about 145 kt.
    "B738": 145.0,
}


def rotate_kt(type_code: str) -> float | None:
    """The traffic's rotation speed, or None for a type the table does
    not have."""
    code = (type_code or "").strip().upper()
    if code in TRAFFIC_VR:
        return TRAFFIC_VR[code]
    entry = TABLE.get(code)
    return float(entry.vr) if entry is not None else None


__all__ = ["CLASS_FIGURES", "Speeds", "Stated", "TABLE", "TRAFFIC_VR", "rotate_kt",
           "speeds_for", "table_speeds"]
