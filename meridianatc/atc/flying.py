"""What an aeroplane does between transmissions.

The traffic on the frequency used to be a timetable. A flight sat in a phase
until a timer fired, and where it was drawn came from which phase that was, so
an aeroplane cleared for takeoff appeared four hundred yards down the runway
because the phase had changed, not because it had rolled.

This is the other half: the instruction arrives, the crew reads it back, and
from that moment the aeroplane is *flying it*. A go-around is not a phase, it
is a nose coming up and a rate of climb; "turn left heading two seven zero" is
three degrees a second for the fifty seconds it takes. What the map draws and
what the simulator injects is the result of that, not a lookup.

Three ideas, and nothing else in here:

*A target.* Where the aeroplane is trying to get to -- a heading, an altitude,
a speed. Empty fields mean "carry on as you are", which is what an aeroplane
does when nobody has said anything.

*A performance.* How fast it can get there. A Cessna turns twice as fast as an
A320 and climbs at a third the rate, and both of those are visible on the map
within ten seconds of an instruction, so they are worth having right.

*A step.* One slice of time. Turn a little, climb a little, accelerate a
little, then move along the heading at whatever speed that left. Integrating
rather than interpolating is what lets an aeroplane be interrupted halfway
through a turn and do something else, which is the whole point.

Nothing here knows about controllers, phraseology or the radio. It is given a
target and a number of seconds, and it moves an aeroplane.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from ..navdata.build import project

# A standard rate turn: three degrees a second, two minutes for a circle. What
# every airliner flies below 250 knots and what every published procedure
# assumes.
RATE_ONE = 3.0

# Light aircraft turn faster and are allowed to: rate one at 90 knots is about
# fifteen degrees of bank, and a Cessna in the circuit is doing more than that.
RATE_LIGHT = 5.0

# Below this the aeroplane is stopped rather than creeping, which stops a
# holding point from drifting over ten minutes of rounding error.
STOPPED_KT = 0.4

# The takeoff, as a crew flies it: the nose comes up at Vr at about two and a
# half degrees a second, the mains leave the runway when it has reached about
# eight -- three seconds after rotation began -- and the climb then builds
# over a few seconds rather than starting at its full rate. Without these the
# aeroplane went from rolling to climbing at two thousand feet a minute in
# one tick, which in the simulator was a step into the air.
ROTATE_DEG_S = 2.5
LIFTOFF_PITCH_DEG = 8.0
LIFTOFF_AFTER_S = LIFTOFF_PITCH_DEG / ROTATE_DEG_S
# How fast a climb rate may build, feet a minute per second. An airliner is at
# its initial climb rate five seconds after the wheels leave.
CLIMB_ONSET_FPM_S = 450.0
# The flare: below this height over the runway the descent is eased off, to
# about this rate at the touchdown.
FLARE_FT = 40.0
FLARE_FPM = 160.0

# Gravity in knots a second: the rate energy trades at. A climb spends it
# (the vertical speed, in knots, over the true airspeed), a descent gives it
# back -- which is why an aeroplane accelerates going downhill and is in no
# hurry to speed up on the way up.
_G_KT_S = 19.05

# The drag index of a configured aeroplane: flaps and gear out make a dirty
# wing decelerate faster than the book figure and accelerate slower. The
# model carries no flap handle; the approach speed is where the dirty wing
# lives, so "at or below the class's approach figure" is where the drag is.
_DIRTY_DECEL = 1.6
_DIRTY_ACCEL = 0.7


@dataclass(frozen=True)
class Performance:
    """Roughly what a class of aeroplane can do.

    Rounded numbers, not a flight model. The point is that a Cessna and an
    A320 do not do the same thing when told the same thing -- one rotates at
    sixty knots and climbs at seven hundred feet a minute, the other at a
    hundred and forty and two and a half thousand -- and that both of them
    take a plausible time about it.
    """

    turn_rate: float = RATE_ONE          # degrees per second
    climb_fpm: float = 2200.0
    # Enough to hold a three-degree path at the speed this type flies the
    # arrival at, with room to spare. An aeroplane that cannot come down as
    # fast as the glide path descends floats above it for the whole approach.
    descend_fpm: float = 2000.0
    accelerate_kt_s: float = 3.0         # knots per second
    decelerate_kt_s: float = 2.0
    # On the takeoff roll, at takeoff thrust: an airliner is at a hundred and
    # forty knots in thirty-five seconds, in about 1,400 m.
    takeoff_kt_s: float = 4.2
    # The speeds each phase of flight is flown at.
    taxi_kt: float = 14.0
    rotate_kt: float = 145.0
    climb_kt: float = 220.0
    cruise_kt: float = 280.0
    approach_kt: float = 140.0
    # How hard it stops once it is down.
    braking_kt_s: float = 4.5
    # What it climbs to before anybody has said otherwise.
    pattern_agl_ft: float = 1500.0
    # Still-air range and service ceiling, where the type's figures are
    # known (atc/perftable.py); zero means "the table does not say", and
    # callers must not read zero as "cannot fly".
    range_nm: float = 0.0
    ceiling_ft: float = 0.0
    # The level the type is actually filed at on a mid-length leg -- a
    # Citation X rides FL430 where an A320 files the mid-thirties, and a
    # Concorde is above them all. Zero means the table does not say.
    cruise_ft: float = 0.0
    # Flown-by-hand numbers: the speed over the numbers and the speed a
    # go-around climbs away at, the bank a pilot would take as his limit
    # for "stable", and the flap lever positions this type uses for
    # takeoff and landing (0..1 of travel). Zero means the class's own
    # figure -- a profile that does not say does not guess. For
    # takeoff_flaps, zero itself *is* a figure -- a flaps-up takeoff a
    # type's own procedure may call for -- so "not said" is a negative
    # sentinel and the takeoff configures its first detent instead.
    touchdown_kt: float = 0.0
    goaround_kt: float = 0.0
    max_bank_deg: float = 0.0
    takeoff_flaps: float = -1.0
    landing_flaps: float = 0.0
    # The structural load limits the autonomous envelope is held inside,
    # positive and negative G. Zeros mean "the class figure": the
    # normal-category numbers a type's certification settles at -- a
    # transport +2.5/-1.0, a light aeroplane +3.8/-1.5 -- rounded, the
    # way every figure in this table is. An autofly profile that knows
    # its own limits says them; one that does not gets these.
    pos_g: float = 0.0
    neg_g: float = 0.0
    # Total-airframe cruise fuel flow in pounds per hour where a POH or
    # usable class figure is known. Zero means the fuel planner falls
    # back to propulsion-class estimates.
    cruise_fuel_pph: float = 0.0


AIRLINER = Performance(pos_g=2.5, neg_g=-1.0)

TURBOPROP = Performance(
    turn_rate=RATE_ONE, climb_fpm=1500.0, descend_fpm=1600.0,
    accelerate_kt_s=2.6, decelerate_kt_s=1.8, takeoff_kt_s=3.4,
    rotate_kt=105.0, climb_kt=170.0, cruise_kt=230.0, approach_kt=115.0,
    braking_kt_s=4.0, pattern_agl_ft=1500.0, pos_g=2.5, neg_g=-1.0)

LIGHT = Performance(
    turn_rate=RATE_LIGHT, climb_fpm=750.0, descend_fpm=900.0,
    accelerate_kt_s=2.2, decelerate_kt_s=2.2, takeoff_kt_s=2.4,
    taxi_kt=10.0, rotate_kt=60.0, climb_kt=85.0, cruise_kt=110.0,
    approach_kt=70.0, braking_kt_s=3.5, pattern_agl_ft=1000.0,
    pos_g=3.8, neg_g=-1.5)

POWERED_LIFT = Performance(
    turn_rate=RATE_LIGHT, climb_fpm=1200.0, descend_fpm=1100.0,
    accelerate_kt_s=2.8, decelerate_kt_s=2.4, takeoff_kt_s=3.0,
    taxi_kt=10.0, rotate_kt=65.0, climb_kt=110.0, cruise_kt=160.0,
    approach_kt=70.0, braking_kt_s=4.0, pattern_agl_ft=1000.0,
    pos_g=2.5, neg_g=-0.5)

# Which types fly like what. Anything unlisted is judged by the company it
# keeps: a flight with an operator is an airliner, a registration is not.
_LIGHT_TYPES = frozenset({
    "C152", "C172", "C182", "PA28", "P28A", "PA34", "DA40", "DA42", "DA62",
    "SR22", "BE36", "TB20", "AT3", "R44", "R22", "CBRI", "B47J", "C25A",
    # X-Plane 12's piston natives: the Baron is the twin in a table that
    # judges by cabin rather than engines, the Cub and RV-10 its singles.
    "BE58", "PA18", "RV10", "L5", "A103", "ASK21",
})
_TURBOPROP_TYPES = frozenset(
    {"AT76", "DH8D", "TBM9", "PC12",
     # King Air C90B and the Lancair Evolution: X-Plane 12's turboprops.
     "BE9L", "EVOT"})
_POWERED_LIFT_TYPES = frozenset({
    "V22", "A609", "AW69", "HAR", "AV8B", "ALIA", "A250",
    "JBY4", "AMID", "JAS4", "MDNT",
})


def performance_for(type_code: str, light: bool = False) -> Performance:
    """How this type flies."""
    code = (type_code or "").upper()
    if code in _POWERED_LIFT_TYPES:
        base = POWERED_LIFT
    elif code in _LIGHT_TYPES:
        base = LIGHT
    elif code in _TURBOPROP_TYPES:
        base = TURBOPROP
    elif not code and light:
        base = LIGHT
    else:
        base = LIGHT if light and code not in _TURBOPROP_TYPES else AIRLINER
    # The same table the first officer calls rotate from, each figure with
    # its source (atc/vspeeds.py).
    from .vspeeds import rotate_kt

    rotate = rotate_kt(code)
    if rotate is not None and rotate != base.rotate_kt:
        return replace(base, rotate_kt=rotate)
    return base


@dataclass
class Target:
    """What the aeroplane is currently trying to do.

    ``None`` everywhere means nobody has said anything and it carries on as it
    is, which is exactly what an aeroplane does. A field that is set is a thing
    somebody asked for, and the aeroplane works towards it at the rate its
    performance allows.
    """

    heading: float | None = None
    altitude_ft: float | None = None
    speed_kt: float | None = None
    # The desired track over the ground where navigation means a course --
    # a procedure leg, final approach or circuit leg. Distinct from an ATC
    # heading, which is the direction the nose points and therefore drifts
    # with the wind.
    course: float | None = None
    # Which way round to a commanded heading. Empty turns the short way, which
    # is what an aeroplane does when the direction is not specified.
    turn: str = ""
    # Held still on the ground: a holding point, a lined-up aeroplane waiting
    # for its clearance, a stand.
    hold: bool = False
    # How fast it may speed up, knots a second, where that is not its
    # ordinary rate: the takeoff roll.
    accel_kt_s: float | None = None
    # The most it may descend, feet a minute, where that is less than it
    # can: the flare.
    max_descent_fpm: float | None = None
    # What this is, in one word, for the strip and the map. Not used by the
    # model; it is what the pilot sees when they ask what that aeroplane is
    # doing.
    intent: str = ""

    def clear(self) -> None:
        self.heading = self.course = self.altitude_ft = self.speed_kt = None
        self.turn = ""
        self.hold = False
        self.accel_kt_s = None
        self.max_descent_fpm = None


# Every kind of instruction an aeroplane can be given. The window needs a word
# for each of them in each language it is read in, so the list is here rather
# than implied by whatever the traffic happens to have said this session.
ORDERS: tuple[str, ...] = (
    "clearance", "taxi", "hold_short", "line_up", "takeoff", "land",
    "touch_and_go", "go_around", "extend", "continue", "pattern", "handoff",
    "taxi_in", "turn_out", "heading", "altitude", "speed", "resume",
)

# What the strip shows instead, at a field where nobody clears anybody: the
# aeroplane's own decision. A traffic list reading "cleared takeoff" at
# Kortrijk's AFIS was a tower that does not exist.
OWN_DECISIONS: dict[str, str] = {
    "takeoff": "takeoff_discretion",
    "land": "land_discretion",
    "touch_and_go": "touch_and_go_discretion",
    "line_up": "line_up_own",
    # And what the traffic decides on its own in the circuit: an AFIS
    # extends nobody's downwind ("prolongez vent arrière" was shown).
    "extend": "extend_own",
    "continue": "continue_own",
    "pattern": "pattern_own",
    "hold_short": "hold_short_own",
}


@dataclass
class Command:
    """One thing a controller told this aeroplane, and what became of it.

    It is recorded when the instruction goes out and applied when the readback
    finishes, which is why an aeroplane starts its turn a beat after you hear
    it acknowledge one rather than on the controller's last syllable.
    """

    kind: str                       # "takeoff", "go_around", "heading", ...
    at: float = 0.0                 # when it takes effect, monotonic seconds
    text: str = ""                  # what was said, for the strip
    values: dict = field(default_factory=dict)
    applied: bool = False
    # What the strip calls it, where that is not the kind: at a field nobody
    # clears anybody at, a takeoff is the aeroplane's own decision and the
    # traffic list said "cleared takeoff" (``TrafficInjector._tell``).
    shown: str = ""

    @property
    def detail(self) -> str:
        """The number in the instruction, where there is one.

        A heading, a level or a speed is the same three digits in every
        language, so it travels as digits and the window puts its own word in
        front of them. Everything else is the kind alone.
        """
        values = self.values
        if self.kind == "heading":
            return f"{int(values.get('heading', 0)) % 360:03d}"
        if self.kind == "altitude":
            return f"{int(values.get('altitude_ft', 0)):,}"
        if self.kind == "speed":
            return f"{int(values.get('speed_kt', 0))}"
        return ""

    def as_dict(self) -> dict:
        """What the window is told about this instruction.

        The kind rather than the words for it. The window is read in
        forty-one languages and the aeroplanes on the map are named in all of
        them; an English "go around" underneath a translated everything else
        would be the one thing on the page that had not been thought about.
        """
        return {"kind": self.shown or self.kind, "detail": self.detail}


# ----------------------------------------------------------------------
# moving an aeroplane
# ----------------------------------------------------------------------


def turn_towards(heading: float, wanted: float, rate: float, dt: float,
                 direction: str = "") -> float:
    """Swing a heading towards another one, no faster than ``rate``.

    ``direction`` forces the long way round where a controller asked for it:
    "turn right heading three six zero" from 010 is 350 degrees of turn and
    the aeroplane flies every one of them.
    """
    change = (wanted - heading + 540.0) % 360.0 - 180.0
    if direction == "left" and change > 0:
        change -= 360.0
    elif direction == "right" and change < 0:
        change += 360.0
    limit = rate * dt
    if abs(change) > limit:
        change = limit if change > 0 else -limit
    return (heading + change) % 360.0


def _towards(value: float, wanted: float, up: float, down: float,
             dt: float) -> float:
    """Move a number towards another at one rate going up and another down."""
    if wanted > value:
        return min(wanted, value + up * dt)
    return max(wanted, value - down * dt)


def _turn_rate(performance: Performance, speed_kt: float,
               on_ground: bool) -> float:
    """How fast the heading may change here, degrees a second.

    In the air a turn is banked lift: the rate falls out of the speed and
    the bank the type will take (rate-one at 140 kt is about seventeen
    degrees; the same rate at 250 is thirty), bounded by the class's own
    figure so a light aeroplane at circuit speed is not held to a
    heavy's manners. On the ground below taxi speed the nosewheel steers
    and a castering wheel turns faster than any bank.
    """
    if on_ground and speed_kt < 40.0:
        return performance.turn_rate * 3.0
    bank = math.radians(performance.max_bank_deg or 25.0)
    return min(performance.turn_rate,
               _G_KT_S * math.tan(bank) * 57.2958 / max(speed_kt, 30.0))


def ias_to_tas(ias_kt: float, altitude_ft: float) -> float:
    """True airspeed for an indicated figure at altitude, ISA.

    Performance figures are indicated airspeeds; the model carries the
    true figure, and at height the difference is not small -- 290 KIAS
    at fifteen thousand is about 360 knots over the ground before wind.
    """
    sigma = max(0.2, (1.0 - 6.8756e-6 * max(0.0, altitude_ft)) ** 4.2561)
    return ias_kt / math.sqrt(sigma)


def wind_triangle(heading: float, airspeed_kt: float, wind_deg: float,
                  wind_kt: float) -> tuple[float, float]:
    """Track and groundspeed for a heading through a wind."""
    hdg = math.radians(heading)
    wdir = math.radians(wind_deg + 180.0)
    east = airspeed_kt * math.sin(hdg) + wind_kt * math.sin(wdir)
    north = airspeed_kt * math.cos(hdg) + wind_kt * math.cos(wdir)
    return (math.degrees(math.atan2(east, north)) % 360.0,
            math.hypot(east, north))


def heading_and_airspeed_from_ground(
        groundspeed_kt: float, track: float, wind_deg: float,
        wind_kt: float) -> tuple[float, float]:
    """The nose direction and airspeed implied by an observed track."""
    if wind_kt <= 0.1 or groundspeed_kt <= 0.0:
        return track % 360.0, max(0.0, groundspeed_kt)
    trk = math.radians(track)
    wdir = math.radians(wind_deg + 180.0)
    east = (groundspeed_kt * math.sin(trk)
            - wind_kt * math.sin(wdir))
    north = (groundspeed_kt * math.cos(trk)
             - wind_kt * math.cos(wdir))
    return (math.degrees(math.atan2(east, north)) % 360.0,
            math.hypot(east, north))


def airspeed_from_ground(groundspeed_kt: float, track: float,
                         wind_deg: float, wind_kt: float) -> float:
    """The airspeed implied by an observed ground track in this wind."""
    return heading_and_airspeed_from_ground(
        groundspeed_kt, track, wind_deg, wind_kt)[1]


def heading_on_course(course: float, airspeed_kt: float, wind_deg: float,
                      wind_kt: float) -> float:
    """The heading that makes the ground track ``course`` in this wind."""
    if wind_kt <= 0.1 or airspeed_kt <= 1.0:
        return course % 360.0
    heading = course % 360.0
    for _ in range(5):
        track, _groundspeed = wind_triangle(
            heading, airspeed_kt, wind_deg, wind_kt)
        error = (course - track + 540.0) % 360.0 - 180.0
        if abs(error) < 0.01:
            break
        heading = (heading + max(-45.0, min(45.0, error))) % 360.0
    return heading


def _airspeed_of(flight) -> float:
    """The speed through the air a flight state is carrying."""
    ground = max(0.0, float(getattr(flight, "ground_speed_kt", 0.0) or 0.0))
    air = max(0.0, float(getattr(flight, "air_speed_kt", 0.0) or 0.0))
    wind = float(getattr(flight, "wind_kt", 0.0) or 0.0)
    if air <= 0.0 and ground > 0.0:
        return ground
    if flight.on_ground or wind <= 0.1:
        return ground
    return air


def step(flight, target: Target, performance: Performance, dt: float,
         ground_elevation_ft: float = 0.0, energy: bool = True) -> None:
    """Fly one slice of time.

    ``flight`` is anything carrying the six numbers an aeroplane is made of --
    latitude, longitude, altitude_ft, heading, ground_speed_kt, on_ground --
    which is what a :class:`~meridianatc.atc.traffic.Flight` carries. It is moved
    in place.

    With ``energy`` the numbers are coupled the way an airframe couples
    them: a climb spends the acceleration, a descent lends it, a dirty
    wing drags the speed to the approach figure, turns cost what the bank
    allows, and a wind blows the track off the heading. ``ground_speed_kt``
    is the speed through the air in that case; the track and the rate over
    the ground are what the wind makes of it. ``energy=False`` is the old
    integrator, kept for a model or a test that wants it.
    """
    if dt <= 0.0:
        return

    airspeed = _airspeed_of(flight)
    if target.hold:
        # Told to stop, and stopping takes a moment: an aeroplane rolling to
        # a holding point does not become stationary the instant the word is
        # said.
        airspeed = max(0.0, airspeed - performance.braking_kt_s * dt)
        if airspeed <= STOPPED_KT:
            flight.air_speed_kt = 0.0
            flight.ground_speed_kt = 0.0
            flight.vertical_rate_fpm = 0.0
            return
    elif target.speed_kt is not None:
        up = performance.accelerate_kt_s
        down = (performance.braking_kt_s if flight.on_ground
                else performance.decelerate_kt_s)
        if energy and not flight.on_ground:
            # The energy trade: vertical speed is bought or sold against
            # the acceleration -- power spent on height is not spent on
            # speed, and a descent feeds the deceleration a clean wing
            # otherwise cannot find.
            vs_kt = flight.vertical_rate_fpm * 0.00987
            trade = _G_KT_S * vs_kt / max(airspeed, 30.0)
            up = max(0.2, up - trade)
            down = max(0.2, down + trade)
            # Configured for the arrival: drag is brake below the
            # approach figure, and thrust fights it above it.
            if target.speed_kt <= performance.approach_kt * 1.15:
                up *= _DIRTY_ACCEL
                down *= _DIRTY_DECEL
        if target.accel_kt_s is not None:
            up = target.accel_kt_s
        airspeed = _towards(airspeed, max(0.0, target.speed_kt),
                            up, down, dt)

    wanted_heading = target.heading
    if target.course is not None and energy and not flight.on_ground:
        wanted_heading = heading_on_course(
            target.course, airspeed,
            float(getattr(flight, "wind_deg", 0.0) or 0.0),
            float(getattr(flight, "wind_kt", 0.0) or 0.0))
    if wanted_heading is not None:
        rate = (_turn_rate(performance, airspeed, flight.on_ground)
                if energy else
                (performance.turn_rate * 3.0
                 if flight.on_ground and airspeed < 40.0
                 else performance.turn_rate))
        flight.heading = turn_towards(flight.heading, wanted_heading, rate, dt,
                                      target.turn)

    if target.altitude_ft is not None:
        before = flight.altitude_ft
        wanted = max(ground_elevation_ft, target.altitude_ft)
        # A climb builds from the rate it has; a descent is not eased in,
        # because the glide path is followed by it and lagging it would
        # float every arrival above the slope.
        rate = max(0.0, getattr(flight, "vertical_rate_fpm", 0.0) or 0.0)
        climb = min(performance.climb_fpm, rate + CLIMB_ONSET_FPM_S * dt)
        if energy:
            # Accelerating is spent height: an aeroplane speeding up to
            # its climb speed has less left over to climb with.
            gap = ((target.speed_kt or 0.0) - airspeed
                   if target.speed_kt is not None else 0.0)
            if gap > 10.0:
                climb *= max(0.3, 1.0 - gap / 150.0)
        descend = performance.descend_fpm
        if target.max_descent_fpm is not None:
            descend = min(descend, target.max_descent_fpm)
        flight.altitude_ft = _towards(
            flight.altitude_ft, wanted, climb / 60.0, descend / 60.0, dt)
        flight.vertical_rate_fpm = (flight.altitude_ft - before) / dt * 60.0
    else:
        flight.vertical_rate_fpm = 0.0

    track = flight.heading
    groundspeed = airspeed
    if energy and not flight.on_ground:
        # The wind triangle: the aeroplane points at its heading and
        # travels its track, and the difference is the drift the wind
        # makes of it. The commanded speed accelerates the airframe; only
        # the displacement over the ground is wind-aided.
        wind_kt = float(getattr(flight, "wind_kt", 0.0) or 0.0)
        if wind_kt > 0.1:
            wind_deg = float(getattr(flight, "wind_deg", 0.0) or 0.0)
            track, groundspeed = wind_triangle(
                flight.heading, airspeed, wind_deg, wind_kt)
    flight.air_speed_kt = airspeed
    flight.ground_speed_kt = groundspeed
    track_attr = getattr(flight, "track", None)
    if track_attr is not None:
        flight.track = track
    if groundspeed > 0.0:
        distance = groundspeed * (dt / 3600.0)
        flight.latitude, flight.longitude = project(
            flight.latitude, flight.longitude, track, distance)


def glide_altitude(elevation_ft: float, distance_nm: float,
                   ft_per_nm: float = 318.0) -> float:
    """Where a three-degree path is, that far from the threshold."""
    return elevation_ft + max(0.0, distance_nm) * ft_per_nm


def offset_from_track(lat: float, lon: float, from_lat: float, from_lon: float,
                      track: float) -> tuple[float, float]:
    """How far along a track a point is, and how far off to the side of it.

    Both in nautical miles, the sideways one positive to the right. This is
    what says whether an aeroplane is on the runway rather than merely near
    the airport, and what an interception has left to close.
    """
    from ..navdata.db import bearing_deg, haversine_nm

    distance = haversine_nm(from_lat, from_lon, lat, lon)
    if distance <= 0.0:
        return 0.0, 0.0
    relative = math.radians(bearing_deg(from_lat, from_lon, lat, lon) - track)
    return distance * math.cos(relative), distance * math.sin(relative)


__all__ = [
    "Performance", "Target", "Command", "ORDERS", "OWN_DECISIONS",
    "AIRLINER", "TURBOPROP", "LIGHT",
    "performance_for", "step", "turn_towards", "wind_triangle",
    "airspeed_from_ground", "heading_on_course", "glide_altitude",
    "offset_from_track", "RATE_ONE", "RATE_LIGHT",
]
