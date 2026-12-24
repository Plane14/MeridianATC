"""Per-type performance for the *invented* traffic, from the EUROCONTROL
Aircraft Performance Database (ATCPFDB).

The traffic on the frequency used to be three aeroplanes: an airliner, a
turboprop and a light single, each a class average (:mod:`.flying`). An A320
and an A380 climbed at the same rate, a CRJ9 descended like a 737 and every
airliner rotated within a few knots of every other. The database states the
figures per type -- takeoff distance and V2, initial-climb rate and speed,
cruise speed, ceiling, still-air range, descent rate, approach and landing
speeds -- for 398 types, and nearly every code MeridianATC's fleets carry is in
it.

Two rules keep it honest:

*It is indicative.* The database itself says "all data presented is only
indicative and should not be used operationally", and its copyright belongs
to EUROCONTROL. What is stored here is the small set of figures the traffic
model actually uses, for the types the injector can spawn -- not the
database. Each row names the code it was read from, because several MeridianATC
codes are aliases of one entry (``AT76`` is read from ``AT72``, ``E75L`` from
``E170``, ``TBM9`` from ``TBM8``).

*It is for invented traffic only.* The first officer flying the pilot's own
aeroplane does not read this table: the model's own declared speeds and the
simulator's variables are better evidence there (``vspeeds``,
``sim.source``). This file exists so the aeroplane somebody else is flying
behaves like the type it says it is.

What is not in the database stays the class's: turn rate, pattern altitude,
taxi and braking figures, and the takeoff-roll shape. ``performance_for``
starts from :func:`~meridianatc.atc.flying.performance_for` and replaces only
the fields a row actually states.
"""

from __future__ import annotations

from dataclasses import dataclass, fields

from . import flying as fly
from .flying import Performance


@dataclass(frozen=True)
class TypePerf:
    """One type's figures, as ATCPFDB states them.

    ``db`` is the database's own ICAO code -- different from the MeridianATC
    code where the two disagree. Speeds are knots, rates feet a minute,
    distances metres and nautical miles, ceiling feet. Zeros are "no data".
    """

    db: str
    v2_kt: float = 0.0
    takeoff_m: float = 0.0
    climb_ias_kt: float = 0.0       # initial climb to 5,000 ft
    climb_roc_fpm: float = 0.0
    climb150_ias_kt: float = 0.0    # the enroute climb speed at FL150
    cruise_tas_kt: float = 0.0
    ceiling_ft: float = 0.0
    # The level crews actually file on a mid-length leg --
    # not the ceiling, which nothing but a ferry rides at.
    cruise_ft: float = 0.0
    range_nm: float = 0.0           # still-air range at long-range cruise
    descent_rod_fpm: float = 0.0    # descent to FL100
    approach_ias_kt: float = 0.0
    vat_kt: float = 0.0             # landing threshold speed
    wtc: str = ""                   # wake turbulence category
    recat: str = ""                 # RECAT-EU


# The rotorcraft codes: their "landing Vat" is a hover-ish figure, not a
# threshold speed, so the approach speed is read from the approach IAS.
HELI_TYPES: frozenset[str] = frozenset({
    "R22", "R44", "R66", "CBRI", "B47J", "B47G", "H125", "AS50", "AS55", "EC30",
    "B06", "B407", "EC35", "EC45", "H145", "H160", "AS32", "EC25", "H225", "S76",
    "S64", "S61", "H47", "CH53", "H53", "H53S", "EH10", "AW10", "S97", "ROTO",
    "A109", "A139", "B412", "UH1", "SCOU", "WASP",
})

# The figures, keyed by the type code the traffic flies. ``db`` names the
# ATCPFDB entry each row was read from; where it differs from the key the
# row is an alias and the difference is the database's, not ours.
TABLE: dict[str, TypePerf] = {
    "A320": TypePerf(db="A320", v2_kt=145, takeoff_m=2190, climb_ias_kt=175, climb_roc_fpm=2500, climb150_ias_kt=290, cruise_tas_kt=450, cruise_ft=36000, ceiling_ft=39000, range_nm=2700, descent_rod_fpm=3500, approach_ias_kt=250, vat_kt=137, wtc="M", recat="Upper Medium"),
    "A321": TypePerf(db="A321", v2_kt=152, takeoff_m=2210, climb_ias_kt=175, climb_roc_fpm=2500, climb150_ias_kt=290, cruise_tas_kt=450, cruise_ft=35000, ceiling_ft=41000, range_nm=2350, descent_rod_fpm=2500, approach_ias_kt=225, vat_kt=141, wtc="M", recat="Upper Medium"),
    "A319": TypePerf(db="A319", v2_kt=135, takeoff_m=1750, climb_ias_kt=165, climb_roc_fpm=2500, climb150_ias_kt=290, cruise_tas_kt=450, cruise_ft=37000, ceiling_ft=39000, range_nm=1800, descent_rod_fpm=3500, approach_ias_kt=230, vat_kt=130, wtc="M", recat="Upper Medium"),
    "B738": TypePerf(db="B738", v2_kt=145, takeoff_m=2300, climb_ias_kt=165, climb_roc_fpm=3000, climb150_ias_kt=290, cruise_tas_kt=460, cruise_ft=37000, ceiling_ft=41000, range_nm=2935, descent_rod_fpm=3500, approach_ias_kt=250, vat_kt=147, wtc="M", recat="Upper Medium"),
    "B38M": TypePerf(db="B38M", v2_kt=150, takeoff_m=2500, climb_ias_kt=165, climb_roc_fpm=2500, climb150_ias_kt=290, cruise_tas_kt=453, cruise_ft=37000, ceiling_ft=41000, range_nm=3550, descent_rod_fpm=3500, approach_ias_kt=250, vat_kt=145, wtc="M", recat="Upper Medium"),
    "B37M": TypePerf(db="B37M", v2_kt=145, takeoff_m=2100, climb_ias_kt=165, climb_roc_fpm=2800, climb150_ias_kt=290, cruise_tas_kt=453, cruise_ft=37000, ceiling_ft=41000, range_nm=3850, descent_rod_fpm=3500, approach_ias_kt=250, vat_kt=145, wtc="M", recat="Upper Medium"),
    "A20N": TypePerf(db="A20N", v2_kt=145, takeoff_m=1951, climb_ias_kt=175, climb_roc_fpm=2200, climb150_ias_kt=290, cruise_tas_kt=450, cruise_ft=37000, ceiling_ft=39000, range_nm=3500, descent_rod_fpm=3000, approach_ias_kt=250, vat_kt=135, wtc="M", recat="Upper Medium"),
    "A21N": TypePerf(db="A21N", v2_kt=150, takeoff_m=2150, climb_ias_kt=175, climb_roc_fpm=2000, climb150_ias_kt=290, cruise_tas_kt=450, cruise_ft=35000, ceiling_ft=39000, range_nm=4000, descent_rod_fpm=2500, approach_ias_kt=250, vat_kt=140, wtc="M", recat="Upper Medium"),
    "E190": TypePerf(db="E190", v2_kt=138, takeoff_m=2056, climb_ias_kt=190, climb_roc_fpm=3400, climb150_ias_kt=300, cruise_tas_kt=460, cruise_ft=35000, ceiling_ft=41000, range_nm=2400, descent_rod_fpm=2200, approach_ias_kt=230, vat_kt=131, wtc="M", recat="Lower Medium"),
    "E195": TypePerf(db="E195", v2_kt=140, takeoff_m=2280, climb_ias_kt=190, climb_roc_fpm=3000, climb150_ias_kt=300, cruise_tas_kt=447, cruise_ft=35000, ceiling_ft=41000, range_nm=2300, descent_rod_fpm=2500, approach_ias_kt=230, vat_kt=135, wtc="M", recat="Lower Medium"),
    "E75L": TypePerf(db="E170", v2_kt=138, takeoff_m=1644, climb_ias_kt=190, climb_roc_fpm=3400, climb150_ias_kt=300, cruise_tas_kt=460, cruise_ft=36000, ceiling_ft=41000, range_nm=2100, descent_rod_fpm=2600, approach_ias_kt=250, vat_kt=130, wtc="M", recat="Lower Medium"),
    "CRJ9": TypePerf(db="CRJ9", v2_kt=140, takeoff_m=1770, climb_ias_kt=165, climb_roc_fpm=2500, climb150_ias_kt=290, cruise_tas_kt=450, cruise_ft=34000, ceiling_ft=41000, range_nm=1550, descent_rod_fpm=3500, approach_ias_kt=250, vat_kt=135, wtc="M", recat="Lower Medium"),
    "AT76": TypePerf(db="AT72", v2_kt=110, takeoff_m=1500, climb_ias_kt=140, climb_roc_fpm=1500, climb150_ias_kt=210, cruise_tas_kt=275, cruise_ft=21000, ceiling_ft=25000, range_nm=1500, descent_rod_fpm=1500, approach_ias_kt=200, vat_kt=120, wtc="M", recat="Lower Medium"),
    "DH8D": TypePerf(db="DH8D", v2_kt=115, takeoff_m=1300, climb_ias_kt=150, climb_roc_fpm=3500, climb150_ias_kt=210, cruise_tas_kt=360, cruise_ft=23000, ceiling_ft=25000, range_nm=1300, descent_rod_fpm=1500, approach_ias_kt=245, vat_kt=121, wtc="M", recat="Lower Medium"),
    "B77W": TypePerf(db="B77W", v2_kt=172, takeoff_m=3000, climb_ias_kt=200, climb_roc_fpm=3000, climb150_ias_kt=300, cruise_tas_kt=490, cruise_ft=35000, ceiling_ft=43000, range_nm=7930, descent_rod_fpm=3000, approach_ias_kt=240, vat_kt=149, wtc="H", recat="Upper Heavy"),
    "A359": TypePerf(db="A359", v2_kt=158, takeoff_m=2600, climb_ias_kt=220, climb_roc_fpm=3000, climb150_ias_kt=300, cruise_tas_kt=490, cruise_ft=35000, ceiling_ft=43000, range_nm=8100, descent_rod_fpm=3000, approach_ias_kt=240, vat_kt=140, wtc="H", recat="Upper Heavy"),
    "B789": TypePerf(db="B789", v2_kt=165, takeoff_m=2800, climb_ias_kt=190, climb_roc_fpm=2700, climb150_ias_kt=290, cruise_tas_kt=490, cruise_ft=35000, ceiling_ft=43000, range_nm=7565, descent_rod_fpm=2500, approach_ias_kt=240, vat_kt=150, wtc="H", recat="Upper Heavy"),
    "A333": TypePerf(db="A333", v2_kt=158, takeoff_m=2300, climb_ias_kt=175, climb_roc_fpm=2000, climb150_ias_kt=290, cruise_tas_kt=475, cruise_ft=33000, ceiling_ft=41000, range_nm=5650, descent_rod_fpm=3000, approach_ias_kt=220, vat_kt=140, wtc="H", recat="Upper Heavy"),
    "B78X": TypePerf(db="B78X", v2_kt=180, takeoff_m=2800, climb_ias_kt=190, climb_roc_fpm=2700, climb150_ias_kt=290, cruise_tas_kt=488, cruise_ft=35000, ceiling_ft=41000, range_nm=6430, descent_rod_fpm=2500, approach_ias_kt=240, vat_kt=150, wtc="H", recat="Upper Heavy"),
    "A388": TypePerf(db="A388", v2_kt=162, takeoff_m=2970, climb_ias_kt=190, climb_roc_fpm=1500, climb150_ias_kt=320, cruise_tas_kt=488, cruise_ft=35000, ceiling_ft=43000, range_nm=8000, descent_rod_fpm=2000, approach_ias_kt=250, vat_kt=140, wtc="J", recat="Super Heavy"),
    "B763": TypePerf(db="B763", v2_kt=160, takeoff_m=2900, climb_ias_kt=190, climb_roc_fpm=3000, climb150_ias_kt=290, cruise_tas_kt=460, cruise_ft=33000, ceiling_ft=45000, range_nm=6105, descent_rod_fpm=3000, approach_ias_kt=230, vat_kt=140, wtc="H", recat="Lower Heavy"),
    "B77L": TypePerf(db="B77L", v2_kt=168, takeoff_m=2970, climb_ias_kt=175, climb_roc_fpm=2500, climb150_ias_kt=280, cruise_tas_kt=490, cruise_ft=35000, ceiling_ft=43100, range_nm=9380, descent_rod_fpm=3000, approach_ias_kt=210, vat_kt=140, wtc="H", recat="Upper Heavy"),
    "A306": TypePerf(db="A306", v2_kt=160, takeoff_m=2240, climb_ias_kt=190, climb_roc_fpm=3000, climb150_ias_kt=290, cruise_tas_kt=470, cruise_ft=31000, ceiling_ft=37000, range_nm=4150, descent_rod_fpm=2000, approach_ias_kt=240, vat_kt=139, wtc="H", recat="Lower Heavy"),
    "B752": TypePerf(db="B752", v2_kt=145, takeoff_m=1900, climb_ias_kt=175, climb_roc_fpm=3500, climb150_ias_kt=300, cruise_tas_kt=470, cruise_ft=35000, ceiling_ft=42000, range_nm=3900, descent_rod_fpm=3500, approach_ias_kt=220, vat_kt=130, wtc="M", recat="Lower Heavy"),
    # The stretched 757: a longer roll and a heavier Vat, the same wing.
    "B753": TypePerf(db="B753", v2_kt=150, takeoff_m=2400, climb_ias_kt=175, climb_roc_fpm=3000, climb150_ias_kt=300, cruise_tas_kt=470, cruise_ft=35000, ceiling_ft=42000, range_nm=3400, descent_rod_fpm=3000, approach_ias_kt=230, vat_kt=137, wtc="M", recat="Lower Heavy"),
    "B788": TypePerf(db="B788", v2_kt=160, takeoff_m=2600, climb_ias_kt=190, climb_roc_fpm=2600, climb150_ias_kt=290, cruise_tas_kt=490, cruise_ft=35000, ceiling_ft=43000, range_nm=7300, descent_rod_fpm=2500, approach_ias_kt=240, vat_kt=145, wtc="H", recat="Upper Heavy"),
    "C172": TypePerf(db="C172", v2_kt=60, takeoff_m=300, climb_ias_kt=74, climb_roc_fpm=700, climb150_ias_kt=0, cruise_tas_kt=115, cruise_ft=6000, ceiling_ft=13000, range_nm=430, descent_rod_fpm=500, approach_ias_kt=110, vat_kt=65, wtc="L", recat="Light"),
    "C152": TypePerf(db="C152", v2_kt=60, takeoff_m=220, climb_ias_kt=85, climb_roc_fpm=500, climb150_ias_kt=0, cruise_tas_kt=100, cruise_ft=4500, ceiling_ft=14700, range_nm=315, descent_rod_fpm=500, approach_ias_kt=80, vat_kt=55, wtc="L", recat="Light"),
    "C182": TypePerf(db="C182", v2_kt=65, takeoff_m=200, climb_ias_kt=80, climb_roc_fpm=500, climb150_ias_kt=85, cruise_tas_kt=140, cruise_ft=8000, ceiling_ft=18000, range_nm=550, descent_rod_fpm=500, approach_ias_kt=110, vat_kt=65, wtc="L", recat="Light"),
    "P28A": TypePerf(db="P28A", v2_kt=65, takeoff_m=300, climb_ias_kt=80, climb_roc_fpm=700, climb150_ias_kt=0, cruise_tas_kt=110, cruise_ft=6000, ceiling_ft=12000, range_nm=500, descent_rod_fpm=500, approach_ias_kt=110, vat_kt=65, wtc="L", recat="Light"),
    "PA28": TypePerf(db="P28A", v2_kt=65, takeoff_m=300, climb_ias_kt=80, climb_roc_fpm=700, climb150_ias_kt=0, cruise_tas_kt=110, cruise_ft=6000, ceiling_ft=12000, range_nm=500, descent_rod_fpm=500, approach_ias_kt=110, vat_kt=65, wtc="L", recat="Light"),
    "DA40": TypePerf(db="DA40", v2_kt=73, takeoff_m=305, climb_ias_kt=75, climb_roc_fpm=700, climb150_ias_kt=90, cruise_tas_kt=130, cruise_ft=8000, ceiling_ft=16000, range_nm=830, descent_rod_fpm=800, approach_ias_kt=120, vat_kt=70, wtc="L", recat="Light"),
    "SR22": TypePerf(db="SR22", v2_kt=0, takeoff_m=462, climb_ias_kt=75, climb_roc_fpm=1260, climb150_ias_kt=110, cruise_tas_kt=180, cruise_ft=10000, ceiling_ft=17500, range_nm=1049, descent_rod_fpm=1000, approach_ias_kt=120, vat_kt=80, wtc="L", recat="Light"),
    "BE36": TypePerf(db="BE36", v2_kt=75, takeoff_m=350, climb_ias_kt=95, climb_roc_fpm=500, climb150_ias_kt=95, cruise_tas_kt=160, cruise_ft=8000, ceiling_ft=18000, range_nm=850, descent_rod_fpm=500, approach_ias_kt=120, vat_kt=70, wtc="L", recat="Light"),
    "TB20": TypePerf(db="TB20", v2_kt=80, takeoff_m=450, climb_ias_kt=95, climb_roc_fpm=1200, climb150_ias_kt=110, cruise_tas_kt=160, cruise_ft=10000, ceiling_ft=20000, range_nm=850, descent_rod_fpm=800, approach_ias_kt=120, vat_kt=75, wtc="L", recat="Light"),
    "DR40": TypePerf(db="DR40", v2_kt=0, takeoff_m=350, climb_ias_kt=100, climb_roc_fpm=800, climb150_ias_kt=110, cruise_tas_kt=140, cruise_ft=6000, ceiling_ft=15000, range_nm=450, descent_rod_fpm=500, approach_ias_kt=140, vat_kt=65, wtc="L", recat="Light"),
    "DA42": TypePerf(db="DA42", v2_kt=85, takeoff_m=733, climb_ias_kt=140, climb_roc_fpm=1700, climb150_ias_kt=160, cruise_tas_kt=180, cruise_ft=10000, ceiling_ft=18000, range_nm=1061, descent_rod_fpm=1500, approach_ias_kt=120, vat_kt=75, wtc="L", recat="Light"),
    "PA34": TypePerf(db="PA34", v2_kt=80, takeoff_m=300, climb_ias_kt=110, climb_roc_fpm=1300, climb150_ias_kt=140, cruise_tas_kt=160, cruise_ft=9000, ceiling_ft=19000, range_nm=980, descent_rod_fpm=800, approach_ias_kt=140, vat_kt=80, wtc="L", recat="Light"),
    "B58": TypePerf(db="BE58", v2_kt=100, takeoff_m=700, climb_ias_kt=130, climb_roc_fpm=1500, climb150_ias_kt=130, cruise_tas_kt=175, cruise_ft=9000, ceiling_ft=20000, range_nm=1000, descent_rod_fpm=800, approach_ias_kt=140, vat_kt=95, wtc="L", recat="Light"),
    "BE58": TypePerf(db="BE58", v2_kt=100, takeoff_m=700, climb_ias_kt=130, climb_roc_fpm=1500, climb150_ias_kt=130, cruise_tas_kt=175, cruise_ft=9000, ceiling_ft=20000, range_nm=1000, descent_rod_fpm=800, approach_ias_kt=140, vat_kt=95, wtc="L", recat="Light"),
    "C25A": TypePerf(db="C25A", v2_kt=120, takeoff_m=1024, climb_ias_kt=145, climb_roc_fpm=3500, climb150_ias_kt=230, cruise_tas_kt=418, cruise_ft=37000, ceiling_ft=41000, range_nm=1781, descent_rod_fpm=2000, approach_ias_kt=220, vat_kt=110, wtc="L", recat="Light"),
    "C56X": TypePerf(db="C56X", v2_kt=115, takeoff_m=1055, climb_ias_kt=145, climb_roc_fpm=2500, climb150_ias_kt=270, cruise_tas_kt=430, cruise_ft=41000, ceiling_ft=45000, range_nm=2000, descent_rod_fpm=3000, approach_ias_kt=210, vat_kt=117, wtc="M", recat="Light"),
    "PC12": TypePerf(db="PC12", v2_kt=110, takeoff_m=600, climb_ias_kt=130, climb_roc_fpm=1700, climb150_ias_kt=130, cruise_tas_kt=270, cruise_ft=26000, ceiling_ft=30000, range_nm=2000, descent_rod_fpm=1500, approach_ias_kt=180, vat_kt=85, wtc="L", recat="Light"),
    "CONC": TypePerf(db="CONC", v2_kt=215, takeoff_m=2900, climb_ias_kt=400, climb_roc_fpm=5000, climb150_ias_kt=400, cruise_tas_kt=1170, cruise_ft=51000, ceiling_ft=60000, range_nm=3900, descent_rod_fpm=4000, approach_ias_kt=190, vat_kt=162, wtc="H", recat="Upper Heavy"),
    "B2707": TypePerf(db="B2707", v2_kt=210, takeoff_m=3000, climb_ias_kt=420, climb_roc_fpm=4500, climb150_ias_kt=420, cruise_tas_kt=1560, cruise_ft=64000, ceiling_ft=73000, range_nm=3900, descent_rod_fpm=4000, approach_ias_kt=190, vat_kt=170, wtc="H", recat="Upper Heavy"),
    "B273": TypePerf(db="B2707", v2_kt=210, takeoff_m=3000, climb_ias_kt=420, climb_roc_fpm=4500, climb150_ias_kt=420, cruise_tas_kt=1560, cruise_ft=64000, ceiling_ft=73000, range_nm=3900, descent_rod_fpm=4000, approach_ias_kt=190, vat_kt=170, wtc="H", recat="Upper Heavy"),
    "TBM9": TypePerf(db="TBM8", v2_kt=110, takeoff_m=870, climb_ias_kt=160, climb_roc_fpm=2400, climb150_ias_kt=180, cruise_tas_kt=300, cruise_ft=28000, ceiling_ft=31000, range_nm=1520, descent_rod_fpm=1500, approach_ias_kt=160, vat_kt=85, wtc="L", recat="Light"),
    "BE9L": TypePerf(db="BE9L", v2_kt=101, takeoff_m=785, climb_ias_kt=140, climb_roc_fpm=1950, climb150_ias_kt=160, cruise_tas_kt=246, cruise_ft=24000, ceiling_ft=30000, range_nm=1000, descent_rod_fpm=1500, approach_ias_kt=150, vat_kt=100, wtc="L", recat="Light"),
    "B350": TypePerf(db="B350", v2_kt=112, takeoff_m=1005, climb_ias_kt=160, climb_roc_fpm=2700, climb150_ias_kt=170, cruise_tas_kt=312, cruise_ft=28000, ceiling_ft=35000, range_nm=1800, descent_rod_fpm=1500, approach_ias_kt=160, vat_kt=104, wtc="L", recat="Light"),
    "C208": TypePerf(db="C208", v2_kt=78, takeoff_m=625, climb_ias_kt=104, climb_roc_fpm=1050, climb150_ias_kt=0, cruise_tas_kt=186, cruise_ft=12000, ceiling_ft=25000, range_nm=1070, descent_rod_fpm=1000, approach_ias_kt=120, vat_kt=75, wtc="L", recat="Light"),
    "DHC2": TypePerf(db="DHC2", v2_kt=62, takeoff_m=310, climb_ias_kt=75, climb_roc_fpm=1020, climb150_ias_kt=0, cruise_tas_kt=125, cruise_ft=6000, ceiling_ft=18000, range_nm=455, descent_rod_fpm=600, approach_ias_kt=90, vat_kt=60, wtc="L", recat="Light"),
    "DHC6": TypePerf(db="DHC6", v2_kt=78, takeoff_m=366, climb_ias_kt=100, climb_roc_fpm=1600, climb150_ias_kt=0, cruise_tas_kt=182, cruise_ft=10000, ceiling_ft=25000, range_nm=775, descent_rod_fpm=1000, approach_ias_kt=120, vat_kt=74, wtc="L", recat="Light"),
    "DC3": TypePerf(db="DC3", v2_kt=84, takeoff_m=760, climb_ias_kt=105, climb_roc_fpm=1100, climb150_ias_kt=0, cruise_tas_kt=160, cruise_ft=10000, ceiling_ft=23000, range_nm=1300, descent_rod_fpm=800, approach_ias_kt=110, vat_kt=80, wtc="M", recat="Lower Medium"),
    "SF50": TypePerf(db="SF50", v2_kt=96, takeoff_m=972, climb_ias_kt=150, climb_roc_fpm=1600, climb150_ias_kt=190, cruise_tas_kt=305, cruise_ft=28000, ceiling_ft=31000, range_nm=1000, descent_rod_fpm=1800, approach_ias_kt=160, vat_kt=85, wtc="L", recat="Light"),
    "C750": TypePerf(db="C750", v2_kt=135, takeoff_m=1565, climb_ias_kt=250, climb_roc_fpm=3650, climb150_ias_kt=300, cruise_tas_kt=525, cruise_ft=43000, ceiling_ft=51000, range_nm=3215, descent_rod_fpm=3000, approach_ias_kt=200, vat_kt=130, wtc="M", recat="Lower Medium"),
    "MD82": TypePerf(db="MD82", v2_kt=139, takeoff_m=2280, climb_ias_kt=210, climb_roc_fpm=2500, climb150_ias_kt=300, cruise_tas_kt=440, cruise_ft=33000, ceiling_ft=37000, range_nm=2050, descent_rod_fpm=2500, approach_ias_kt=210, vat_kt=137, wtc="M", recat="Upper Medium"),
    "B744": TypePerf(db="B744", v2_kt=180, takeoff_m=3018, climb_ias_kt=250, climb_roc_fpm=2400, climb150_ias_kt=320, cruise_tas_kt=493, cruise_ft=35000, ceiling_ft=45100, range_nm=7260, descent_rod_fpm=2500, approach_ias_kt=230, vat_kt=145, wtc="H", recat="Upper Heavy"),
    "B748": TypePerf(db="B748", v2_kt=182, takeoff_m=3100, climb_ias_kt=250, climb_roc_fpm=2300, climb150_ias_kt=320, cruise_tas_kt=495, cruise_ft=35000, ceiling_ft=43100, range_nm=7730, descent_rod_fpm=2500, approach_ias_kt=230, vat_kt=148, wtc="H", recat="Upper Heavy"),
    "R22": TypePerf(db="R44", v2_kt=0, takeoff_m=0, climb_ias_kt=55, climb_roc_fpm=1000, climb150_ias_kt=0, cruise_tas_kt=96, cruise_ft=2500, ceiling_ft=14000, range_nm=200, descent_rod_fpm=800, approach_ias_kt=55, vat_kt=15, wtc="L", recat="Light"),
    "CBRI": TypePerf(db="R44", v2_kt=0, takeoff_m=0, climb_ias_kt=55, climb_roc_fpm=1000, climb150_ias_kt=0, cruise_tas_kt=90, cruise_ft=2500, ceiling_ft=13000, range_nm=380, descent_rod_fpm=800, approach_ias_kt=60, vat_kt=15, wtc="L", recat="Light"),
    "B47J": TypePerf(db="B06", v2_kt=0, takeoff_m=0, climb_ias_kt=55, climb_roc_fpm=860, climb150_ias_kt=0, cruise_tas_kt=80, cruise_ft=2500, ceiling_ft=11000, range_nm=210, descent_rod_fpm=800, approach_ias_kt=55, vat_kt=15, wtc="L", recat="Light"),
    "AS55": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=70, climb_roc_fpm=1300, climb150_ias_kt=0, cruise_tas_kt=120, cruise_ft=4000, ceiling_ft=13500, range_nm=380, descent_rod_fpm=1200, approach_ias_kt=65, vat_kt=15, wtc="L", recat="Light"),
    "EC25": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=110, climb_roc_fpm=1600, climb150_ias_kt=110, cruise_tas_kt=150, cruise_ft=5000, ceiling_ft=20000, range_nm=460, descent_rod_fpm=1500, approach_ias_kt=85, vat_kt=15, wtc="M", recat="Lower Medium"),
    "S64": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=80, climb_roc_fpm=1300, climb150_ias_kt=0, cruise_tas_kt=105, cruise_ft=4000, ceiling_ft=9000, range_nm=200, descent_rod_fpm=1000, approach_ias_kt=70, vat_kt=15, wtc="M", recat="Lower Medium"),
    "H47": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=100, climb_roc_fpm=1500, climb150_ias_kt=100, cruise_tas_kt=155, cruise_ft=6000, ceiling_ft=20000, range_nm=400, descent_rod_fpm=1400, approach_ias_kt=80, vat_kt=15, wtc="M", recat="Lower Medium"),
    "SCOU": TypePerf(db="B06", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1400, climb150_ias_kt=0, cruise_tas_kt=105, cruise_ft=3500, ceiling_ft=13000, range_nm=275, descent_rod_fpm=1000, approach_ias_kt=55, vat_kt=15, wtc="L", recat="Light"),
    "WASP": TypePerf(db="B06", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1400, climb150_ias_kt=0, cruise_tas_kt=105, cruise_ft=3500, ceiling_ft=13000, range_nm=260, descent_rod_fpm=1000, approach_ias_kt=60, vat_kt=15, wtc="L", recat="Light"),
    "R44": TypePerf(db="R44", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1000, climb150_ias_kt=0, cruise_tas_kt=110, cruise_ft=3000, ceiling_ft=14000, range_nm=300, descent_rod_fpm=1000, approach_ias_kt=80, vat_kt=15, wtc="L", recat="Light"),
    # The database's H25A and H25C entries are fixed-wing figures -- a
    # "helicopter" that climbs at 3,700 fpm to FL410 is the aeroplane bug
    # this table exists to fix, so these three read the rows their kin
    # actually have instead: the Bell 430 for the H125/R66 light singles,
    # the EC35 for the Dauphin and the EC-family twins.
    "R66": TypePerf(db="B430", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1400, climb150_ias_kt=0, cruise_tas_kt=130, cruise_ft=3000, ceiling_ft=14600, range_nm=324, descent_rod_fpm=1000, approach_ias_kt=60, vat_kt=40, wtc="L", recat="Light"),
    "H125": TypePerf(db="B430", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1400, climb150_ias_kt=0, cruise_tas_kt=130, cruise_ft=4000, ceiling_ft=14600, range_nm=324, descent_rod_fpm=1000, approach_ias_kt=60, vat_kt=40, wtc="L", recat="Light"),
    "AS50": TypePerf(db="B430", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1400, climb150_ias_kt=0, cruise_tas_kt=130, cruise_ft=4000, ceiling_ft=14600, range_nm=324, descent_rod_fpm=1000, approach_ias_kt=65, vat_kt=40, wtc="L", recat="Light"),
    "EC30": TypePerf(db="B430", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1400, climb150_ias_kt=0, cruise_tas_kt=130, cruise_ft=4000, ceiling_ft=14600, range_nm=329, descent_rod_fpm=1000, approach_ias_kt=60, vat_kt=40, wtc="L", recat="Light"),
    "B06": TypePerf(db="B06", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1350, climb150_ias_kt=0, cruise_tas_kt=120, cruise_ft=3500, ceiling_ft=13500, range_nm=374, descent_rod_fpm=1100, approach_ias_kt=80, vat_kt=40, wtc="L", recat="Light"),
    "B407": TypePerf(db="B430", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1400, climb150_ias_kt=0, cruise_tas_kt=130, cruise_ft=3500, ceiling_ft=14600, range_nm=324, descent_rod_fpm=1000, approach_ias_kt=60, vat_kt=40, wtc="L", recat="Light"),
    "EC35": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=110, climb_roc_fpm=1500, climb150_ias_kt=110, cruise_tas_kt=135, cruise_ft=4500, ceiling_ft=20000, range_nm=340, descent_rod_fpm=1500, approach_ias_kt=90, vat_kt=5, wtc="L", recat="Light"),
    "EC45": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=110, climb_roc_fpm=1500, climb150_ias_kt=110, cruise_tas_kt=135, cruise_ft=4500, ceiling_ft=20000, range_nm=340, descent_rod_fpm=1500, approach_ias_kt=90, vat_kt=5, wtc="L", recat="Light"),
    "S76": TypePerf(db="S76", v2_kt=0, takeoff_m=0, climb_ias_kt=70, climb_roc_fpm=1800, climb150_ias_kt=0, cruise_tas_kt=150, cruise_ft=4500, ceiling_ft=13800, range_nm=410, descent_rod_fpm=1500, approach_ias_kt=60, vat_kt=15, wtc="L", recat="Light"),
    "A109": TypePerf(db="A109", v2_kt=0, takeoff_m=0, climb_ias_kt=90, climb_roc_fpm=1900, climb150_ias_kt=100, cruise_tas_kt=140, cruise_ft=5000, ceiling_ft=19600, range_nm=521, descent_rod_fpm=1000, approach_ias_kt=100, vat_kt=40, wtc="L", recat="Light"),
    "A139": TypePerf(db="B412", v2_kt=0, takeoff_m=0, climb_ias_kt=80, climb_roc_fpm=1300, climb150_ias_kt=100, cruise_tas_kt=125, cruise_ft=4500, ceiling_ft=20000, range_nm=402, descent_rod_fpm=1000, approach_ias_kt=60, vat_kt=40, wtc="L", recat="Light"),
    "B412": TypePerf(db="B412", v2_kt=0, takeoff_m=0, climb_ias_kt=80, climb_roc_fpm=1300, climb150_ias_kt=100, cruise_tas_kt=125, cruise_ft=4500, ceiling_ft=20000, range_nm=402, descent_rod_fpm=1000, approach_ias_kt=60, vat_kt=40, wtc="L", recat="Light"),
    "UH1": TypePerf(db="UH1", v2_kt=0, takeoff_m=0, climb_ias_kt=60, climb_roc_fpm=1755, climb150_ias_kt=80, cruise_tas_kt=110, cruise_ft=4000, ceiling_ft=19000, range_nm=275, descent_rod_fpm=1200, approach_ias_kt=60, vat_kt=40, wtc="L", recat="Light"),
    # No database row for the H145, the H160 or the Super Puma; the EC35
    # is the closest published kin for all three, the same stand-in the
    # first officer's own rotorcraft profiles use.
    "H145": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=110, climb_roc_fpm=1500, climb150_ias_kt=110, cruise_tas_kt=135, cruise_ft=5000, ceiling_ft=20000, range_nm=340, descent_rod_fpm=1500, approach_ias_kt=90, vat_kt=5, wtc="L", recat="Light"),
    "H160": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=110, climb_roc_fpm=1500, climb150_ias_kt=110, cruise_tas_kt=135, cruise_ft=5000, ceiling_ft=20000, range_nm=340, descent_rod_fpm=1500, approach_ias_kt=90, vat_kt=5, wtc="L", recat="Light"),
    "AS32": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=110, climb_roc_fpm=1500, climb150_ias_kt=110, cruise_tas_kt=135, cruise_ft=5000, ceiling_ft=17000, range_nm=450, descent_rod_fpm=1500, approach_ias_kt=75, vat_kt=15, wtc="M", recat="Lower Medium"),
    "B47G": TypePerf(db="B06", v2_kt=0, takeoff_m=0, climb_ias_kt=55, climb_roc_fpm=860, climb150_ias_kt=0, cruise_tas_kt=75, cruise_ft=2500, ceiling_ft=10500, range_nm=200, descent_rod_fpm=800, approach_ias_kt=55, vat_kt=15, wtc="L", recat="Light"),
    "H225": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=110, climb_roc_fpm=1600, climb150_ias_kt=110, cruise_tas_kt=150, cruise_ft=5000, ceiling_ft=19000, range_nm=460, descent_rod_fpm=1500, approach_ias_kt=80, vat_kt=15, wtc="M", recat="Lower Medium"),
    "CH53": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=100, climb_roc_fpm=1800, climb150_ias_kt=110, cruise_tas_kt=150, cruise_ft=6000, ceiling_ft=18500, range_nm=540, descent_rod_fpm=1400, approach_ias_kt=85, vat_kt=15, wtc="M", recat="Lower Medium"),
    "H53": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=100, climb_roc_fpm=1800, climb150_ias_kt=110, cruise_tas_kt=150, cruise_ft=6000, ceiling_ft=18500, range_nm=540, descent_rod_fpm=1400, approach_ias_kt=85, vat_kt=15, wtc="M", recat="Lower Medium"),
    "H53S": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=100, climb_roc_fpm=1800, climb150_ias_kt=110, cruise_tas_kt=150, cruise_ft=6000, ceiling_ft=18500, range_nm=540, descent_rod_fpm=1400, approach_ias_kt=85, vat_kt=15, wtc="M", recat="Lower Medium"),
    "EH10": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=100, climb_roc_fpm=1600, climb150_ias_kt=110, cruise_tas_kt=150, cruise_ft=6000, ceiling_ft=15000, range_nm=750, descent_rod_fpm=1400, approach_ias_kt=80, vat_kt=15, wtc="M", recat="Lower Medium"),
    "AW10": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=100, climb_roc_fpm=1600, climb150_ias_kt=110, cruise_tas_kt=150, cruise_ft=6000, ceiling_ft=15000, range_nm=750, descent_rod_fpm=1400, approach_ias_kt=80, vat_kt=15, wtc="M", recat="Lower Medium"),
    "S61": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=80, climb_roc_fpm=1300, climb150_ias_kt=0, cruise_tas_kt=120, cruise_ft=4000, ceiling_ft=12500, range_nm=450, descent_rod_fpm=1000, approach_ias_kt=75, vat_kt=15, wtc="M", recat="Lower Medium"),
    "S97": TypePerf(db="B430", v2_kt=0, takeoff_m=0, climb_ias_kt=100, climb_roc_fpm=1800, climb150_ias_kt=120, cruise_tas_kt=180, cruise_ft=6000, ceiling_ft=15000, range_nm=320, descent_rod_fpm=1200, approach_ias_kt=80, vat_kt=15, wtc="L", recat="Light"),
    "ROTO": TypePerf(db="EC35", v2_kt=0, takeoff_m=0, climb_ias_kt=90, climb_roc_fpm=1400, climb150_ias_kt=110, cruise_tas_kt=160, cruise_ft=6000, ceiling_ft=13000, range_nm=390, descent_rod_fpm=1200, approach_ias_kt=75, vat_kt=15, wtc="M", recat="Lower Medium"),
}

# The takeoff roll's acceleration is worked out from V2 and the takeoff
# distance rather than taken from the class: v^2 / 2d is the average the roll
# actually makes, and it is why an A320 needs half again the roll of the
# class figure. Outside this band the estimate is a database quirk, not a
# roll, and the class figure stands.
_TAKEOFF_ACCEL_MIN, _TAKEOFF_ACCEL_MAX = 0.5, 8.0


def _takeoff_accel_kt_s(perf: TypePerf) -> float:
    """Average acceleration to V2 over the published takeoff distance."""
    if perf.v2_kt <= 0 or perf.takeoff_m <= 0:
        return 0.0
    # V2 is reached at the screen height, so the published distance to
    # 35 ft includes the rotation and the airborne segment; the ground
    # roll is roughly the first seventy percent of it, ending at about
    # V2 minus five (rotation speed).
    v_ms = (perf.v2_kt - 5.0) * 0.514444
    a_ms2 = v_ms * v_ms / (2.0 * 0.7 * perf.takeoff_m)
    return a_ms2 / 0.514444


@dataclass(frozen=True)
class TrafficPerformance(Performance):
    """The class profile plus the per-type figures the terminal model uses.

    ``approach_ias_kt`` is the type's published approach IAS -- the speed a
    fixed-wing arrives at from the terminal area (250 kt or less below ten
    thousand). ``approach_kt`` remains the final/threshold speed: for a
    fixed-wing that is Vat, for a rotorcraft its approach IAS. ``arrival_kt``
    is the far-out arrival schedule figure, kept separate from ``cruise_kt``
    so the enroute/terminal climb speed is not mistaken for an approach IAS.
    """

    approach_ias_kt: float = 0.0
    arrival_kt: float = 0.0


def traffic_performance(type_code: str, light: bool = False) -> Performance:
    """How this type flies, for the invented traffic.

    The class profile from :func:`flying.performance_for` first -- it owns
    the turn rate, the pattern and everything the database does not state --
    then the row's figures where it has them. A type the table does not
    know is exactly what it was before.
    """
    base = fly.performance_for(type_code, light=light)
    code = (type_code or "").strip().upper()
    perf = TABLE.get(code)
    if perf is None:
        return base

    rotors = code in HELI_TYPES
    more: dict[str, float] = {}
    if perf.climb_roc_fpm > 0:
        more["climb_fpm"] = perf.climb_roc_fpm
    if perf.climb_ias_kt > 0:
        more["climb_kt"] = perf.climb_ias_kt
    if perf.climb150_ias_kt > 0:
        # The enroute climb speed is the closest the database gets to the
        # "cruise" a departure is flown at in the terminal model; the true
        # cruise TAS would have it racing at flight level, which is not what
        # this number is for.
        more["cruise_kt"] = perf.climb150_ias_kt
    elif rotors and perf.cruise_tas_kt > 0:
        # A rotorcraft has no FL150 leg to read; its cruise TAS is the
        # figure, and the class fallback would leave it at jet speed.
        more["cruise_kt"] = perf.cruise_tas_kt
    if perf.descent_rod_fpm > 0:
        more["descend_fpm"] = perf.descent_rod_fpm
    # Final-approach speed: the landing Vat for a fixed-wing, the approach
    # IAS for a rotorcraft whose Vat is a near-zero figure.
    approach = perf.approach_ias_kt if perf.db and \
        rotors else perf.vat_kt
    if approach <= 0:
        approach = perf.approach_ias_kt
    if approach > 0:
        more["approach_kt"] = approach
    accel = _takeoff_accel_kt_s(perf)
    if _TAKEOFF_ACCEL_MIN <= accel <= _TAKEOFF_ACCEL_MAX:
        more["takeoff_kt_s"] = accel
    if perf.range_nm > 0:
        more["range_nm"] = perf.range_nm
    if perf.ceiling_ft > 0:
        more["ceiling_ft"] = perf.ceiling_ft
    if perf.cruise_ft > 0:
        more["cruise_ft"] = perf.cruise_ft

    # Keep the arrival IAS separate from the FL150 climb/cruise figure. A
    # fixed-wing's terminal arrival is its approach IAS (capped at the
    # 250 kt below 10,000 ft limit); a rotorcraft historically arrives at
    # its cruise figure and slows to its approach IAS on final.
    approach_ias = perf.approach_ias_kt if perf.approach_ias_kt > 0 else 0.0
    if rotors:
        arrival = more.get("cruise_kt", base.cruise_kt)
    elif approach_ias > 0:
        arrival = min(250.0, approach_ias)
    else:
        arrival = min(250.0, more.get("cruise_kt", base.cruise_kt))

    values = {item.name: getattr(base, item.name)
              for item in fields(Performance)}
    values.update(more)
    return TrafficPerformance(**values, approach_ias_kt=approach_ias,
                              arrival_kt=arrival)


def range_for(type_code: str, light: bool = False) -> float:
    """Still-air range for routing, table first, class figure after.

    Zero only where even the class cannot say -- which for this model is
    nowhere, since the class fallback covers it.
    """
    perf = type_perf(type_code)
    if perf is not None and perf.range_nm > 0:
        return perf.range_nm
    code = (type_code or "").strip().upper()
    if code in HELI_TYPES:
        # A rotorcraft the table does not know still does not fly an
        # airliner's leg -- checked before the light single's figure,
        # since a small helicopter is called with light=True.
        return 400.0
    if code in fly._LIGHT_TYPES or (light and code not in fly._TURBOPROP_TYPES):
        return 450.0
    if code in fly._TURBOPROP_TYPES:
        return 1200.0
    return 2500.0


def type_perf(type_code: str) -> TypePerf | None:
    """The row for a type, for anything else that wants the raw figures."""
    return TABLE.get((type_code or "").strip().upper())


def ceiling_for(type_code: str = "", profile=None, wake: str = "") -> float:
    """Service ceiling in feet for an aircraft type or class."""
    code = (type_code or "").strip().upper()
    perf = TABLE.get(code)
    if perf is not None and perf.ceiling_ft > 0:
        return float(perf.ceiling_ft)
    if code in HELI_TYPES:
        return 15000.0
    if code in fly._LIGHT_TYPES:
        return 18000.0
    if code in fly._TURBOPROP_TYPES:
        return 30000.0
    if wake in ("heavy", "super") or (profile is not None and getattr(profile, "airliner", False)):
        return 43000.0
    if profile is not None and getattr(profile, "name", "") == "general_aviation":
        return 20000.0
    return 41000.0


def clamp_cruise_altitude(requested_ft: float, type_code: str = "",
                          profile=None, route_nm: float = 0.0,
                          wake: str = "") -> float:
    """Clamp requested or defaulted cruise altitude to aircraft ceiling and route length."""
    code = (type_code or "").strip().upper()
    perf = TABLE.get(code)
    ceiling = ceiling_for(code, profile=profile, wake=wake)
    if requested_ft and requested_ft > 0:
        level = float(requested_ft)
    elif perf is not None and perf.cruise_ft > 0:
        level = float(perf.cruise_ft)
    elif wake in ("heavy", "super"):
        level = 35000.0
    elif profile is not None and getattr(profile, "airliner", False):
        level = 33000.0
    else:
        level = 9000.0
    level = min(level, ceiling)
    if route_nm and route_nm > 0:
        # Realistic top-of-climb cap for short sectors (~250 ft/NM total climb+descent envelope).
        max_by_dist = max(3000.0, round((float(route_nm) * 250.0) / 1000.0) * 1000.0)
        level = min(level, max_by_dist)
    return max(3000.0, round(level / 1000.0) * 1000.0)


__all__ = ["HELI_TYPES", "TABLE", "TrafficPerformance", "TypePerf",
           "ceiling_for", "clamp_cruise_altitude", "range_for",
           "traffic_performance", "type_perf"]
