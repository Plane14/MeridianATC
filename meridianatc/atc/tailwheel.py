"""Conventional-gear handling: the taildragger rules the ground keeps.

What the sim calls a taildragger and what the Airplane Flying Handbook
(AFH, chapter 14) says to do with one:

- the tailwheel steers through springs to about 30 degrees and then
  casters; past that angle it breaks free and the aeroplane is held straight on
  rudder and differential brake alone;
- the centre of gravity sits behind the mains, so the aeroplane
  weathervanes harder and every skid is a ground loop beginning --
  corrections want to be early and small;
- the stick positions for a quartering wind are the tricycle's
  reversed: "climb into" a quartering headwind (elevator back, aileron
  up on the windward wing), "dive away" from a quartering tailwind
  (elevator forward, aileron down on the windward wing);
- the nose hides the taxiway ahead, so the pilot zigzags gently -- the
  S-turns every tailwheel checkout teaches.

Detection is layered: the sim's own flag first (``IS TAIL DRAGGER`` on
SimConnect, ``sim/aircraft/gear/acf_is_taildragger`` on X-Plane), then
the ICAO type and the title for sources that do not report it.
"""

from __future__ import annotations

import math
from typing import NamedTuple

# ICAO type designators that are conventional gear as built. Not every
# tailwheel machine has a code (most warbirds do not), and not every
# airframe under a code has kept its tailwheel (C170 conversions exist),
# so the sim's own flag wins whenever it reports one.
TAILWHEEL_TYPES = frozenset({
    "J3", "PA11", "PA12", "PA14", "PA15", "PA16", "PA18", "PA20",
    "PA25",
    "C120", "C140", "C170", "C180", "C185", "C188", "C195",
    # The DC-4 onward is nosewheel; only the DC-3 sits on its tail.
    "DC3", "BT67", "C46", "BE17", "BE18",
    "AN2", "DHC2", "DHC3", "F5AT", "TRI", "FVII", "JU52", "JN4", "NYP", "FI15", "DRCO",
    # P-38 and B-24 are tricycle; the rest of the fighters and both
    # other bombers are conventional.
    "T6", "P40", "P47", "P51", "SPIT", "B17", "B25", "WACO", "YMF5",
    "BL8", "CH7A", "CH7B", "PTS1", "PTS2", "EXTR", "EDGE", "MX2",
    "SU26", "SU29", "SU31", "YAK52", "YAK55",
    "ST75", "DH82", "STIL", "L5", "L6", "L8", "L13", "L19",
    # Van's "A"-suffixed kits and the RV-10/12 are nosewheel; the
    # RV-7/8/14 tailwheel models are the conventional ones.
    "RV7", "RV8", "RV14",
    # Modern conventional-gear types the older table missed: the Air
    # Tractor ag aircraft and the CubCrafters/Zlin Cub-family models.
    "AT8T", "SAVG", "CC19",
    # PA-22 Tri-Pacer, DR40, Z-42/43 and SYMP are all nosewheel
    # despite sitting next to tailwheel families.
})

# Title words a type code does not cover: restored warbirds, kitplanes,
# and the Cub family's endless renames. Bare words that also name a
# tricycle model ("mustang", "dakota", "sukhoi", "texan", "scout",
# "champ") are qualified by the exclusions below or made model-specific.
TAILWHEEL_TITLE_FRAGMENTS = (
    "super cub", "carbon cub", "top cub", "sport cub", "cubcrafters",
    "savage cub", "zlin savage", "nx cub", "nxcub", "x cub", "xcub",
    "piper cub", "j-3 cub", "j3 cub", "clipped cub", "wolf cub",
    "taildragger", "tail dragger", "conventional gear",
    "spitfire", "hurricane", "mustang", "p-51", "p51", "f-51",
    "warhawk", "p-40", "p40", "stearman", "kaydet",
    "citabria", "decathlon", "bellanca scout", "champion scout",
    "american champion scout",
    "pitts", "chipmunk", "texan", "t-6 texan", "t-6", "harvard",
    "dc-3", "awxdc3", "c-47", "dakota", "beech 18", "staggerwing",
    "ford trimotor", "fokker vii", "spirit of st", "jenny", "storch", "draco",
    "husky", "christen eagle", "extra 300", "extra 330", "edge 540",
    "sukhoi", "su-26", "su-29", "su-31", "yak-52", "yak 52", "yak-55",
    "stinson", "luscombe", "aeronca", "aeronca champ", "7ac champ",
    "7bc champ", "7ec champ", "taylorcraft",
    "maule", "bearhawk", "aviat", "waco", "jungmann", "stampe",
    "tiger moth", "bf 109", "me-109", "fw 190", "corsair",
    # Ag aircraft and modern Cub-family marketing names.
    "air tractor", "at-301", "at-401", "at-501", "at-601", "at-802",
    "at-502", "at-504", "at-602", "at-402", "at-302",
    "savage cub", "nx cub", "nxcub",
    # Cessna's conventional-gear line, including the Skywagon/Agwagon
    # names a blank type code often arrives under. The model numbers
    # are stated with "cessna" so the tricycle 150/152/172/182/206
    # family cannot match through a bare number.
    "cessna 120", "cessna 140", "cessna 170", "cessna 180",
    "cessna 185", "cessna 188", "cessna 190", "cessna 195",
    "cessna 305", "skywagon", "agwagon", "agtruck",
    # De Havilland's bush types: Beaver and single Otter are tailwheel,
    # the Twin Otter (DHC-6) is not and is excluded below.
    "de havilland beaver", "dhc-2", "dhc2", "beaver",
    "de havilland otter", "dhc-3", "dhc3", "otter",
    "piper pawnee", "pawnee", "pa-25",
    "antonov an-2", "antonov an2", "an-2", "an2",
    "cessna l-19", "o-1 bird dog", "bird dog",
    "pilatus porter", "pc-6", "pc6",
)

# Titles whose words overlap a tailwheel fragment above but whose gear is
# a nosewheel (or a helicopter). Checked before the type/title table so a
# blank-code feed cannot turn a Citation Mustang, Piper Dakota, Su-30 or
# T-6 Texan II into a taildragger.
TAILWHEEL_TITLE_EXCLUSIONS = (
    "citation mustang", "cessna citation", "citation jet",
    "piper dakota", "pa-28-236 dakota", "pa-28-235 dakota",
    "pa-28 dakota", "pa28-236", "pa28-235",
    "texan ii", "t-6a", "t-6b", "t-6 texan ii", "beechcraft t-6",
    "su-27", "su-30", "su-33", "su-34", "su-35", "su-57",
    "su27", "su30", "su33", "su34", "su35", "su57",
    "westland scout", "westland wasp",
    # Tricycle aircraft whose titles overlap the new conventional-gear
    # fragments above: the Twin Otter and the tricycle Antonovs must
    # not be turned into taildraggers by "otter" or "an-2".
    "twin otter", "dhc-6", "dhc6",
    "an-22", "an-24", "an-26", "an-28", "an-30", "an-32",
    "an-72", "an-74", "an-124", "an-225",
    "an22", "an24", "an26", "an28", "an30", "an32",
    "an72", "an74", "an124", "an225",
    "cessna 150", "cessna 152", "cessna 172", "cessna 177",
    "cessna 182", "cessna 206", "cessna 208", "cessna 210",
    "cessna 337", "cessna 402", "cessna 414", "cessna 421",
    "cessna 425", "cessna 441",
)


# ICAO type designators of free-castering nosewheel types: the wheel
# trails, it does not steer, and at taxi pace the aeroplane's only real
# steering is the inside brake. The Cirrus POH's braking section says it
# the way every handbook does: rudder plus the minimum differential
# braking the turn needs. UNVERIFIED: the table is the types commonly
# delivered that way (Cirrus, the Grumman-American AA line, the
# Skycatcher, the Katana, the Columbias, the Ercoupe), not a spec.
CASTORING_TYPES = frozenset({
    "SR20", "SR22", "SR22T", "SF50",
    "AA1", "AA1A", "AA1B", "AA1C", "AA5", "AA5A", "AA5B",
    "C162", "DA20", "COL3", "COL4", "MCR4", "ERCO",
})

# Title words the type table misses: the Cirrus family's renames and the
# Grumman line's model names (Yankee, Traveler, Cheetah, Tiger).
CASTORING_TITLE_FRAGMENTS = (
    "cirrus", "vision jet", "sf50", "sf-50",
    "yankee", "traveler", "cheetah", "grumman tiger", "aa-5", "ag-5",
    "skycatcher", "katana", "ercoupe", "columbia",
    "castering", "castoring", "free castering",
)


def _norm_code(state) -> str:
    return str(getattr(state, "type_code", "") or "").strip().upper()


def _norm_title(state) -> str:
    return " ".join(str(getattr(state, "title", "") or "").lower().split())


def is_castoring(state) -> bool:
    """Whether this aeroplane's nosewheel swivels instead of steers.

    A sim flag (``state.castoring_wheel``) wins where a source reports
    one; else the type table and the title answer. A taildragger is not
    counted -- its castoring tailwheel already has the conventional-gear
    rules above, so that check comes first.

    The old "any jet except SF50 is not castoring" short-circuit hid the
    Cirrus Vision Jet when a feed left the type code blank; the title
    fragments below name the castoring families directly instead.
    """
    if is_tailwheel(state):
        return False
    seen = getattr(state, "castoring_wheel", None)
    if seen is not None:
        return bool(seen)
    code = _norm_code(state)
    if code in CASTORING_TYPES:
        return True
    title = _norm_title(state)
    return any(fragment in title
               for fragment in CASTORING_TITLE_FRAGMENTS)


def is_tailwheel(state) -> bool:
    """Whether this aeroplane sits on its tail.

    The sim's flag wins: it knows the gear it loaded. Where it does not
    report one (``None``), the type code and then the title answer, so
    an online feed that only sends "PA18" still flies like a Cub.
    """
    seen = getattr(state, "tail_dragger", None)
    if seen is not None:
        return bool(seen)
    code = _norm_code(state)
    title = _norm_title(state)
    if any(fragment in title for fragment in TAILWHEEL_TITLE_EXCLUSIONS):
        return False
    if code in TAILWHEEL_TYPES:
        return True
    return any(fragment in title for fragment in TAILWHEEL_TITLE_FRAGMENTS)


def _relative(wind_from: float, heading: float) -> float:
    """Wind direction relative to the nose, + = blowing from the right."""
    return ((wind_from - heading + 540.0) % 360.0) - 180.0


def _smoothstep(edge0: float, edge1: float, value: float) -> float:
    if edge1 <= edge0:
        return 1.0 if value >= edge1 else 0.0
    t = max(0.0, min(1.0, (value - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def taxi_controls(wind_from: float, wind_kt: float, heading: float,
                  tailwheel: bool) -> tuple[float, float]:
    """The stick position a taxi holds in a wind: (elevator, aileron).

    Elevator is +1 stick back (nose up), aileron +1 turns the yoke right
    (right wing down). The AFH's figure 14-4, in numbers:

    - quartering headwind: aileron up on the windward wing -- the yoke
      turns *into* the wind; the elevator stays neutral on a tricycle
      and comes back on a tailwheel, pinning the tail down ("climb
      into the wind").
    - quartering tailwind: aileron down on the windward wing and the
      elevator forward on either gear -- "dive away from the wind".
    - calm: nothing but the tailwheel's habit of keeping the stick
      back, which keeps the tail planted over rough pavement.

    The old branch logic jumped at wind 4 kt and again at the 90-degree
    head/tail boundary. Here the head and crosswind components are
    continuous, the light-wind blend is smooth, a dead-on head or
    tailwind leaves the aileron neutral, and the tricycle elevator stays
    neutral in every headwind component.

    The aileron follows the *crosswind magnitude* rather than
    ``sin(2*rel)``: a direct 90-degree crosswind is where the into-wind
    aileron matters most, not where it vanishes. Its sense is into the
    wind while the headwind component is carrying the wing (climb into
    the wind) and smoothly swings away from the wind once the wind has
    a real tailwind component (dive away from the wind).
    """
    wind_kt = max(0.0, float(wind_kt or 0.0))
    authority = min(1.0, wind_kt / 15.0)
    light = _smoothstep(0.0, 4.0, wind_kt)
    rel = math.radians(_relative(wind_from, heading))
    head = math.cos(rel)
    cross = math.sin(rel)
    # Into wind through the headwind and pure-crosswind regimes, then a
    # smooth reversal to "dive away" in the deep quartering-tail sector.
    tail_blend = _smoothstep(0.0, 0.5, -head)
    aileron_wind = (
        authority * cross * (1.0 - 2.0 * tail_blend)
        if abs(cross) > 1e-12 else 0.0)
    if tailwheel:
        base_back = 0.2 + 0.4 * authority
        if head >= 0.0:
            elevator_wind = base_back + 0.2 * authority * head
        else:
            t = -head
            elevator_wind = base_back * (1.0 - t) - 0.8 * authority * t
        calm = 0.4
    else:
        if head < 0.0:
            elevator_wind = -0.8 * authority * (-head)
        else:
            elevator_wind = 0.0
        calm = 0.0
    elevator = calm * (1.0 - light) + elevator_wind * light
    aileron = aileron_wind * light
    return (max(-1.0, min(1.0, elevator)),
            max(-1.0, min(1.0, aileron)))


# Differential braking on the ground: used below this speed, blended out
# above it, where the rudder has the authority the brakes no longer need
# to add to. UNVERIFIED: the numbers are handling tuning, not SOP.
DIFF_BRAKE_FULL_KT = 10.0
DIFF_BRAKE_MAX_KT = 28.0
# Pedal demand below this steers on rudder and nosewheel alone; past it
# the inside wheel starts to help. High enough that straight tracking
# never drags a brake.
DIFF_BRAKE_AFTER = 0.35
DIFF_BRAKE_GAIN = 1.0
DIFF_BRAKE_MAX = 0.45


def brake_speed_fade(gs_kt: float) -> float:
    """How much differential-brake steering the current groundspeed allows."""
    if gs_kt >= DIFF_BRAKE_MAX_KT:
        return 0.0
    if gs_kt <= DIFF_BRAKE_FULL_KT:
        return 1.0
    span = DIFF_BRAKE_MAX_KT - DIFF_BRAKE_FULL_KT
    return max(0.0, 1.0 - (gs_kt - DIFF_BRAKE_FULL_KT) / span)


def brake_assist(demand: float, gs_kt: float) -> tuple[float, float]:
    """The (left, right) brake a steering demand wants added.

    ``demand`` is the law's signed steering ask, -1..+1 (+ = right) --
    the value before ``_pedal_dir``, so an inverted-axis model still
    brakes the wheel the turn wants. A taildragger's answer to a turn
    it cannot steer into is the inside wheel braked: at walking pace
    the castered tailwheel gives nothing and the rudder has no
    airflow, so the tight apron turn is flown on the pedals' tops.
    The assist fades with groundspeed and is gone by
    DIFF_BRAKE_MAX_KT, where standing on a brake would lift the tail.
    """
    if gs_kt >= DIFF_BRAKE_MAX_KT:
        return 0.0, 0.0
    excess = abs(demand) - DIFF_BRAKE_AFTER
    if excess <= 0.0:
        return 0.0, 0.0
    amount = min(DIFF_BRAKE_MAX, excess * DIFF_BRAKE_GAIN)
    amount *= brake_speed_fade(gs_kt)
    return (0.0, amount) if demand > 0.0 else (amount, 0.0)


def split_brakes(base: float, add_left: float,
                 add_right: float) -> tuple[float, float]:
    """Combine symmetric ``base`` braking with a steering differential.

    Additive brake steering disappears as soon as the base pedal is
    already at the stop (``max(1.0, 1.0)``): the outside wheel has to
    come off the brake for the differential to remain a turning force.
    The additive side is clamped inside the pedal travel; when that
    clamping would erase the requested difference, the outside wheel is
    reduced by the same difference instead. Used by the ground law and
    exposed for the rollout/abort callers.
    """
    base = max(0.0, min(1.0, float(base or 0.0)))
    add_left = max(0.0, float(add_left or 0.0))
    add_right = max(0.0, float(add_right or 0.0))
    left = min(1.0, base + add_left)
    right = min(1.0, base + add_right)
    difference = abs(add_right - add_left)
    if difference > 0.0 and max(left, right) >= 1.0 - 1e-9:
        if add_right > add_left:
            right = 1.0
            left = max(0.0, min(left, right - difference))
        elif add_left > add_right:
            left = 1.0
            right = max(0.0, min(right, left - difference))
    return left, right


# Tailwheel spring linkage: the pedals turn the wheel through springs
# up to about 30 degrees; past that the wheel breaks free and casters.
# Tight turns beyond break-free are rudder plus the inside brake.
# UNVERIFIED: the AFH's qualitative ~30 deg linkage, tuned as numbers.
TAILWHEEL_SPRING_DEG = 30.0
TAILWHEEL_CASTER_DEG = 60.0
TAILWHEEL_BREAK_FREE_DEG = TAILWHEEL_SPRING_DEG
TAILWHEEL_BREAK_FREE_FRACTION = (TAILWHEEL_SPRING_DEG
                                 / TAILWHEEL_CASTER_DEG)


class TailwheelSteering(NamedTuple):
    """The tailwheel's response to a signed steering demand (-1..+1)."""
    angle_deg: float          # full commanded caster angle
    linkage_deg: float        # angle the spring linkage actually carries
    castoring: bool           # true once past the break-free angle
    brake_demand: float       # signed brake-steering demand (-1..+1)
    nosewheel_steer: float    # tailwheel aircraft have no nosewheel steer
    steer_scale: float = 1.0  # 0..1 scale for the ground controller's write

    @property
    def authority(self) -> float:
        """Alias for the steering/rudder scale applied by ground control."""
        return self.steer_scale

    @property
    def rudder_scale(self) -> float:
        """Alias for the steering/rudder scale applied by ground control."""
        return self.steer_scale


def tailwheel_steering(demand: float,
                       speed_kt: float = 0.0) -> TailwheelSteering:
    """The tailwheel steering schedule for ``demand`` at ``speed_kt``.

    ``demand`` is the law's full-travel pedal/tiller ask, -1..+1 (+ right).
    Up to ``TAILWHEEL_SPRING_DEG`` (30 deg of caster) the spring linkage
    carries the wheel; beyond that it breaks free and casters, and the
    residual demand is turned into differential-brake steering (which
    ``brake_assist`` then speed-fades). The nosewheel steering channel is
    always zero: a conventional-gear aeroplane is not steered by a
    nosewheel tiller.
    """
    demand = max(-1.0, min(1.0, float(demand or 0.0)))
    speed_kt = max(0.0, float(speed_kt or 0.0))
    angle = demand * TAILWHEEL_CASTER_DEG
    linkage = max(-TAILWHEEL_BREAK_FREE_DEG,
                  min(TAILWHEEL_BREAK_FREE_DEG, angle))
    excess = max(0.0, abs(demand) - TAILWHEEL_BREAK_FREE_FRACTION)
    span = max(1e-6, 1.0 - TAILWHEEL_BREAK_FREE_FRACTION)
    castoring = excess > 1e-9
    if castoring:
        # Continuous from zero residual: the wheel has broken free and
        # the inside brake ramps in from nothing rather than jumping a
        # fixed step at the 30-degree break-free angle.
        ratio = min(1.0, excess / span)
        # Smooth progressive ramp from zero residual: 1-(1-r)^2 reaches
        # full brake demand at full pedal and still clears the assist's
        # small deadband just past break-free.
        ramp = ratio * (2.0 - ratio)
        brake_demand = math.copysign(ramp, demand)
    else:
        brake_demand = 0.0
    # The spring linkage carries the wheel up to break-free, then the
    # wheel casters: useful authority peaks at break-free and eases past
    # it as the pedal's residual goes to the brake. Sensitivity also
    # comes down with speed, where a taildragger's steering is smaller.
    link_ramp = min(1.0, abs(linkage) / max(TAILWHEEL_BREAK_FREE_DEG, 1e-6))
    carry = abs(linkage) / max(abs(angle), 1e-6) if abs(angle) > 1e-9 else 1.0
    speed_scale = max(0.35, min(1.0, 1.0 - max(0.0, speed_kt - 10.0) * 0.03))
    steer_scale = max(0.0, min(1.0, link_ramp * carry * speed_scale))
    return TailwheelSteering(
        angle_deg=angle,
        linkage_deg=linkage,
        castoring=castoring,
        brake_demand=brake_demand,
        nosewheel_steer=0.0,
        steer_scale=steer_scale,
    )


# The weave a taildragger taxis: a slow S so the pilot can see past the
# nose. Small enough that the corridor logic never reads it as leaving
# the path and the yaw demand stays well under the steering law's weave
# threshold (~6 deg/s); the phase advances by distance so a stopped
# aeroplane does not wag its tail, and the amplitude ramps in and out.
S_TURN_DEG = 6.0
S_TURN_WAVELENGTH_M = 90.0
S_TURN_MAX_PHASE_KT = 22.0
S_TURN_RAMP_S = 3.0


class STurnState:
    """Per-aeroplane S-turn phase and amplitude, stored in taxi/ground state."""

    __slots__ = ("phase", "amplitude", "last_at")

    def __init__(self) -> None:
        self.phase = 0.0
        self.amplitude = 0.0
        self.last_at: float | None = None

    def reset(self) -> None:
        self.phase = 0.0
        self.amplitude = 0.0
        self.last_at = None

    def update(self, now_s: float, gs_kt: float, active: bool) -> float:
        """Advance the S-turn and return the heading offset in degrees."""
        if self.last_at is None:
            dt = 0.0
        else:
            dt = max(0.0, min(1.0, float(now_s) - self.last_at))
        self.last_at = float(now_s)
        target = 1.0 if active else 0.0
        if S_TURN_RAMP_S <= 0.0:
            self.amplitude = target
        else:
            step = dt / S_TURN_RAMP_S
            if self.amplitude < target:
                self.amplitude = min(target, self.amplitude + step)
            elif self.amplitude > target:
                self.amplitude = max(target, self.amplitude - step)
        gs = max(0.0, float(gs_kt or 0.0))
        effective_kt = min(gs, S_TURN_MAX_PHASE_KT)
        if effective_kt > 0.0 and dt > 0.0:
            distance_m = effective_kt * 0.514444 * dt
            self.phase = (self.phase
                          + 2.0 * math.pi * distance_m
                          / S_TURN_WAVELENGTH_M) % (2.0 * math.pi)
        return self.offset_deg()

    def offset_deg(self) -> float:
        return self.amplitude * S_TURN_DEG * math.sin(self.phase)


def surface_friction(precip_rate_mmh: float = 0.0,
                     precip_state: int = 0,
                     temperature_c: float = 15.0,
                     snow: bool = False) -> float:
    """Approximate tyre-to-surface grip factor (1.0 dry, lower wet/ice).

    Exposed for the rollout/abort and taxi-in follow-up: wet pavement is
    about 0.7, compacted snow/standing water lower, and ice near 0.25.
    UNVERIFIED tuning based on the usual contaminated-runway guidance.
    """
    rate = max(0.0, float(precip_rate_mmh or 0.0))
    freezing = float(temperature_c if temperature_c is not None else 15.0) <= 0.0
    state = int(precip_state or 0)
    # Precip-state bit 2 is snow (a bitmask, so 6 is snow plus rain);
    # ordinary rain is bit 4 and must not be mistaken for snowfall. A
    # caller that only knows a rate still gets the snowfall factor at
    # freezing temperatures.
    snowing = bool(snow) or bool(state & 2)
    wet_precip = snowing or rate > 0.05 or bool(state)
    if snowing and freezing:
        factor = 0.35
    elif snowing:
        factor = 0.55 if rate >= 5.0 else 0.65
    elif rate >= 2.0:
        factor = 0.35 if freezing else (0.55 if rate >= 5.0 else 0.65)
    elif wet_precip:
        factor = 0.45 if freezing else 0.75
    elif freezing:
        factor = 0.55
    else:
        factor = 1.0
    return max(0.2, min(1.0, factor))
