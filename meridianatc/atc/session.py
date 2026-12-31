"""Flight session state.

What the controller remembers about this aircraft: who it is, what it has been
cleared to do, what it still owes a readback for, and where it is in the flight.
Keeping this explicit is what lets a handoff work -- the next controller knows
the aircraft was cleared to twelve thousand because the last one wrote it down,
not because a model happened to recall it.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import StrEnum
from typing import Any

from ..navdata.db import Airport, Station
from .phraseology import Aircraft
from .profile import DEFAULT as DEFAULT_PROFILE
from .profile import FlightProfile


class Phase(StrEnum):
    """Where the flight has got to."""

    PREFLIGHT = "preflight"
    CLEARED = "cleared"               # IFR clearance received, still at the gate
    PUSHBACK = "pushback"
    TAXI_OUT = "taxi_out"
    HOLDING_SHORT = "holding_short"
    LINED_UP = "lined_up"
    TAKEOFF = "takeoff"
    DEPARTURE = "departure"           # with departure control
    ENROUTE = "enroute"
    DESCENT = "descent"
    APPROACH = "approach"
    LANDING = "landing"
    LANDED = "landed"
    TAXI_IN = "taxi_in"
    PARKED = "parked"

    @property
    def on_ground(self) -> bool:
        return self in (
            Phase.PREFLIGHT, Phase.CLEARED, Phase.PUSHBACK, Phase.TAXI_OUT,
            Phase.HOLDING_SHORT, Phase.LINED_UP, Phase.LANDED, Phase.TAXI_IN,
            Phase.PARKED,
        )

    @property
    def outbound(self) -> bool:
        return self in (
            Phase.PREFLIGHT, Phase.CLEARED, Phase.PUSHBACK, Phase.TAXI_OUT,
            Phase.HOLDING_SHORT, Phase.LINED_UP, Phase.TAKEOFF, Phase.DEPARTURE,
        )


# How long the controller waits for a readback before asking for one, and how
# long it leaves between repeats. A readback is not optional, so an instruction
# that is never read back is chased rather than quietly forgotten.
#
# The clock does not start when the instruction is composed. It starts when the
# transmission has finished playing, because until then the pilot has not heard
# it -- and then it has to allow for a person finding the transmit button,
# thinking, speaking a whole clearance back, and the recogniser working through
# it. Twelve seconds covered none of that and produced a controller that
# interrupted the readback it was asking for.
READBACK_GRACE_S = 35.0
READBACK_REPEAT_S = 40.0

# After this many unanswered prompts the whole instruction is read again. A
# pilot who has not read back twice has usually not heard it, and asking a
# third time for a readback of something they never received helps nobody.
PROMPTS_BEFORE_REISSUE = 2

# The instruction kinds that release a standing "hold position": the
# movement the hold was waiting for. A hold, a sequence number or an
# advisory is not one of them.
_RELEASES_HOLD = frozenset({
    "taxi", "taxi_in", "line_up_and_wait", "takeoff_clearance",
    "landing_clearance", "transition", "vfr_release",
    "go_around", "expedite_vacate",
    # Not "ifr_clearance": an amended route clearance is not movement
    # authority, and a standing "hold position" outlives it.
})

# How many wrong readbacks are corrected item by item before the controller
# gives up on the item and re-reads the instruction in full. It never gives up
# on the readback itself: an instruction that has not been read back correctly
# is not an instruction the aircraft is operating under.
ATTEMPTS_BEFORE_REISSUE = 3

# A touch this soon after a departure's own liftoff is still the takeoff's --
# the struts' bounce straight off the runway, a settle back after a low
# rotation, a porpoise down the strip. It is not a landing: no touchdown is
# recorded, no advisory is armed, and the go-around arithmetic never sees it.
# Past the window the aeroplane really did come back.
SETTLING_TOUCH_S = 15.0


@dataclass
class Instruction:
    """Something the controller told the aircraft to do.

    Held until the pilot reads it back, so the readback can be checked item by
    item rather than merely acknowledged.
    """

    kind: str
    station_key: str
    text: str = ""
    values: dict[str, Any] = field(default_factory=dict)
    # Through a lambda, so a test that moves the clock moves this with it:
    # the bare function is bound when the class is made.
    issued_at: float = field(default_factory=lambda: time.monotonic())
    readback_required: bool = True
    read_back: bool = False
    # The language it was said in, so a repeat in another one is rebuilt
    # rather than wrapped round it (see atc.restate). Stamped by remember().
    language: str = ""
    attempts: int = 0
    # How many times the controller has had to ask for the readback, and when
    # it last did.
    prompts: int = 0
    prompted_at: float = 0.0
    # What the pilot asked for that produced this. A pilot who asks the same
    # thing again has not heard the answer, and gets the answer rather than a
    # demand for a readback of it.
    from_intent: str = ""
    # What is still wrong, once the controller has challenged something. A
    # pilot answering "hold short of runway zero four left" has answered the
    # question they were asked, and judging that reply as though it were a
    # readback of the whole clearance again is how an exchange becomes a loop
    # with no way out of it.
    outstanding: set[str] | None = None
    # Which of ``values`` the pilot must read back. ``None`` means the standard
    # set; an instruction can narrow it where the standard set would be
    # pedantic, such as a full clearance where omitting the departure frequency
    # is normal and a controller would not challenge it.
    required_items: set[str] | None = None
    # Items the controller has asked the pilot to confirm, rather than
    # corrected: "affirm" settles them.
    confirming: set[str] | None = None
    # How it is delivered: "voice" (said on the frequency, read back out
    # loud) or "cpdlc" (uplinked to the flight deck, answered WILCO or
    # UNABLE on the link -- see atc.cpdlc). Stamped by remember(), which
    # is the one place that decides.
    delivery: str = "voice"

    @property
    def age_s(self) -> float:
        return time.monotonic() - self.issued_at

    @property
    def since_prompt_s(self) -> float:
        """How long since the controller last asked for this readback."""
        return time.monotonic() - (self.prompted_at or self.issued_at)

    @property
    def overdue(self) -> bool:
        """Whether the controller should chase this readback now."""
        if not self.readback_required or self.read_back:
            return False
        wait = READBACK_GRACE_S if not self.prompts else READBACK_REPEAT_S
        return self.since_prompt_s >= wait

    def prompted(self) -> None:
        self.prompts += 1
        self.prompted_at = time.monotonic()

    def hold_off(self) -> None:
        """Restart the clock, because the pilot could not have answered yet.

        Called while the frequency is busy or the pilot has the button down.
        Without it the wait ran through the controller's own transmission and
        through the pilot's reply, and the first prompt landed on top of the
        readback it was asking for.
        """
        now = time.monotonic()
        if self.prompted_at:
            self.prompted_at = now
        else:
            self.issued_at = now

    @property
    def owed_items(self) -> list[str]:
        """The items the pilot still has to say back, in the issued order."""
        required = REQUIRED_READBACK if self.required_items is None else self.required_items
        if self.outstanding is not None:
            required = required & self.outstanding
        return [key for key in self.values if key in required]

    def mismatches(self, heard: dict[str, Any]) -> list[str]:
        """Which required items the pilot got wrong or left out.

        Only items the controller actually issued are checked, and only those
        a pilot is required to read back: altitude, heading, runway assignment,
        hold-short instructions, squawk and frequency. Reading back a wind
        check is not required and its absence is not an error.
        """
        required = REQUIRED_READBACK if self.required_items is None else self.required_items
        if self.outstanding is not None:
            required = required & self.outstanding
        wrong: list[str] = []
        for key, expected in self.values.items():
            if key not in required:
                continue
            got = heard.get(key)
            try:
                matched = got is not None and _matches(key, expected, got)
            except (TypeError, ValueError, OverflowError):
                matched = False
            if not matched:
                wrong.append(key)
        return wrong


# Items FAA AIM 4-4-7 and ICAO Doc 4444 4.5.7.5 require the pilot to read back.
# ICAO also names the altimeter setting and transition level explicitly; FAA
# practice accepts an acknowledgement for those, so they join only outside
# the FAA dialect (see required_readback_items).
REQUIRED_READBACK = {
    "altitude_ft", "heading", "runway", "squawk", "frequency",
    "hold_short", "speed_kt",
}


def required_readback_items(values: dict[str, Any], dialect: str) -> set[str]:
    """The readback items present in an instruction, dialect-adjusted.

    ICAO Doc 4444 4.5.7.5 lists the altimeter setting among the items that
    must be read back; the FAA list this engine already enforced does not.
    Restricting the answer to keys actually issued keeps an instruction
    without a pressure from requiring one.
    """
    required = set(REQUIRED_READBACK)
    if dialect != "faa":
        required.add("altimeter")
    return required & set(values)


# The readback items whose value a recogniser can get one figure wrong:
# heard that close with the recogniser unsure, they are asked about, not
# refused (:func:`nearly_matches`).
NEARLY_HEARD = ("frequency", "squawk", "altitude_ft", "runway")


def _figures(key: str, value: Any) -> str:
    """A value as the figures that were said: 135.900 is "135900", FL050
    and 5,000 ft are "50", runway 27L is "27L"."""
    if key == "frequency":
        return f"{float(value):.3f}".replace(".", "")
    if key == "squawk":
        return str(value).strip().zfill(4)
    if key == "altitude_ft":
        return str(int(round(float(value) / 100.0)))
    from ..navdata.db import normalize_runway

    return normalize_runway(str(value))


def _edits(a: str, b: str) -> int:
    previous = list(range(len(b) + 1))
    for i, x in enumerate(a, 1):
        current = [i]
        for j, y in enumerate(b, 1):
            current.append(min(previous[j] + 1, current[j - 1] + 1,
                               previous[j - 1] + (x != y)))
        previous = current
    return previous[-1]


def nearly_matches(key: str, expected: Any, got: Any) -> bool:
    """A value read back one figure off what was given -- one changed,
    dropped or added: "five" heard for "nine", 27R for 27L, 135.95 for
    135.90. What a recogniser does to a figure it was unsure of, and what a
    pilot who misheard does too; only the recogniser's confidence tells
    which."""
    if key not in NEARLY_HEARD or got is None:
        return False
    try:
        return _edits(_figures(key, expected), _figures(key, got)) == 1
    except (TypeError, ValueError):
        return False


def _matches(key: str, expected: Any, got: Any) -> bool:
    if key == "frequency":
        from ..navdata.channels import same_channel

        return same_channel(float(expected), float(got), 0)
    if key == "runway":
        from ..navdata.db import normalize_runway

        return normalize_runway(str(expected)) == normalize_runway(str(got))
    if key == "hold_short":
        # A hold-short readback that names a runway has to name the right one.
        # One that names none is a pilot the recogniser dropped a word from
        # rather than a pilot who is about to cross the wrong runway, and is
        # accepted -- the restriction itself was read back.
        from ..navdata.db import normalize_runway

        if isinstance(expected, str) and isinstance(got, str):
            return normalize_runway(expected) == normalize_runway(got)
        return bool(expected) == bool(got)
    if key in ("altitude_ft", "heading", "speed_kt"):
        a, b = float(expected), float(got)
        if not math.isfinite(a) or not math.isfinite(b):
            return False
        return (a - b) % 360 == 0 if key == "heading" else a == b
    if key == "altimeter":
        # Hectopascals to the unit, inches to the hundredth.
        tolerance = 0.006 if float(expected) < 100.0 else 0.5
        return abs(float(expected) - float(got)) <= tolerance
    return str(expected).strip().upper() == str(got).strip().upper()


@dataclass
class FlightSession:
    """Everything the controllers know about this flight."""

    aircraft: Aircraft
    departure: Airport | None = None
    destination: Airport | None = None
    destination_input: str = ""

    # --- clearance ---
    cruise_altitude_ft: float = 0.0
    max_cruise_altitude_ft: float = 0.0
    initial_altitude_ft: float = 5000.0
    # The SID the clearance named, as the chart prints it ("ROUSY 1L"), or
    # "" for radar vectors; and whether the tower sent the flight off on
    # runway heading, which departure then turns on course with a direct.
    sid: str = ""
    runway_heading: bool = False
    # When a centre first saw the flight near the level it gave, for the
    # next step of the climb (atc/climb.py), and which station that was.
    level_reached_at: float = 0.0
    level_reached_with: str = ""
    # The en route (atc/routing.py): a fix the flight was sent direct to,
    # until it is passed, so the legs it cuts are not "off route"; a weather
    # deviation, "approved" and then "away" once the flight has left the
    # route, until it is back on it; since when the flight has been off its
    # route, and whether it was asked about it; when the last shortcut was
    # given.
    route_direct: str = ""
    # ... and where on the route that fix sits: a route that names a fix
    # twice resolves the ident to its first occurrence, which is not the
    # one the direct was issued for.
    route_direct_index: int = -1
    # The approach to expect, chosen once (ControllerBrain.approach_choice)
    # and the (field, runway, request) it was chosen for.
    approach_choice: object = None
    approach_key: tuple = ()
    # The STAR the flight was told to "descend via" (FAA), and the fix where
    # its STAR joins the final when it was cleared along it (Phase 5).
    descend_via: str = ""
    star_join: str = ""
    # Radar vectors (atc/vectors.py): the leg last given and its side, when,
    # whether the pilot reported the field in sight (a visual is cleared
    # only then), and whether the flight joined the final by itself.
    vector_leg: str = ""
    vector_side: float = 0.0
    vector_at: float = 0.0
    field_in_sight: bool = False
    joined_final: bool = False
    # Speed control (Phase 5 (c)): "pattern" or "final" when one was given,
    # and whether it has been lifted since.
    speed_given: str = ""
    speed_lifted: bool = False
    # The hold the flight is in (atc/holds.py Hold), and whether the pilot
    # asked for one (Phase 6).
    hold: object = None
    hold_requested: bool = False
    deviating: str = ""
    # The executable parts of a weather-deviation clearance: side, angle,
    # permitted lateral distance, the fix the controller expects the flight
    # back at, and when it was issued. A pilot may manoeuvre only inside
    # these lateral limits, normally at the assigned altitude.
    weather_deviation_side: str = ""
    weather_deviation_degrees: int = 0
    weather_deviation_miles_nm: int = 0
    weather_deviation_rejoin: str = ""
    weather_deviation_at: float = 0.0
    weather_deviation_course: float = -1.0
    weather_deviation_urgent: bool = False
    off_route_since: float = 0.0
    off_route_asked: bool = False
    shortcut_at: float = 0.0
    # A shortcut the centre offered but has not cleared yet: the fix, and
    # when the offer was made, so an "affirm" within a few minutes is the
    # acceptance (after LocalTC: offered first, cleared on consent).
    route_offer: str = ""
    route_offer_at: float = 0.0
    route_offer_index: int = -1
    assigned_altitude_ft: float = 0.0
    assigned_heading: float | None = None
    assigned_speed_kt: float | None = None
    squawk: str = "1200"
    # Whether a controller has actually given this flight a code: the
    # transponder watch only asks about a code somebody assigned, never
    # about the 1200 a session happens to start with.
    squawk_assigned: bool = False
    # The departure field had no clearance position, so an IFR flight leaves
    # on the broadcast with the VFR conspicuity code until one is issued.
    clearance_broadcast_departure: bool = False
    # The last altimeter setting a controller gave, as given (hectopascals,
    # or inches of mercury); 0 for none. The first officer checks the
    # altimeter against it.
    altimeter: float = 0.0
    # The last clearance as the controller said it, for "read me the
    # clearance" (the first officer).
    last_clearance: str = ""
    # The rules this flight is flying under. They start as ``flight.ifr``
    # and change only for an explicit request on the radio (a VFR release,
    # "IFR" said to any station, an IFR cancellation) -- never as a side
    # effect of asking for circuits or a service.
    ifr: bool = True
    # ``flight.ifr`` as it was when the session was built, so a session
    # rebuilt for a new callsign keeps what the radio changed, and one
    # rebuilt because the pilot changed the rules on the screen does not.
    ifr_setting: bool = True
    # What kind of flying this is and which region's words, as the pilot
    # said it (atc.profile). Everything that differs between an airline and
    # a light aeroplane reads this rather than guessing from the type.
    profile: FlightProfile = DEFAULT_PROFILE
    clearance_issued: bool = False
    clearance_read_back: bool = False
    # The pressure setting was said in a release or a Special VFR
    # approval, so the taxi instruction need not say it again. IFR
    # clearances do not carry it, which is why ground gives it to the
    # IFR flight and the flag only lives on the VFR paths.
    altimeter_issued: bool = False

    # --- VFR ---
    # A VFR flight is worked differently from the first call to the last: it is
    # not cleared to a destination, it is not given a level to maintain, and at
    # a tower it is sequenced into the circuit rather than vectored onto an
    # instrument approach. What that needs recording is which way round the
    # circuit goes, where the aircraft is in it, and whether a radar position
    # has taken the flight on for advisories.
    pattern_direction: str = "left"
    # Whether the pilot named the side themselves ("left traffic"), which
    # wins over the published side for the rest of the circuit.
    pattern_direction_said: bool = False
    # The side a departing VFR pilot asked to leave the circuit on
    # ("right downwind"), approved with the takeoff clearance.
    vfr_turnout: str = ""
    pattern_leg: str = ""
    # Staying in the circuit: touch-and-goes, the option, closed traffic.
    pattern_work: bool = False
    # Radar advisories, which a VFR flight has to ask for and can be refused.
    flight_following: bool = False
    # A level a VFR flight has been held at or below, e.g. under a shelf.
    vfr_ceiling_ft: float = 0.0
    # The radar position that has said "radar contact" to this VFR flight
    # (its station key), until that service is ended. Flight following or
    # not: a departure handed over by the tower is being watched too.
    radar_service: str = ""
    # When the radar controller asked this flight its altitude for being
    # above vfr_ceiling_ft, while it still is (atc.watch.RestrictionWatch).
    restriction_asked_at: float = 0.0
    # Cleared through somebody's airspace on the way past.
    transition_approved: bool = False
    # The circuit report the tower asked for ("downwind", "base", "final"),
    # and whether it has already been chased once for not coming.
    expected_report: str = ""
    expected_report_chased: bool = False
    # "Extend downwind, I'll call your base": the base is owed, behind the
    # aeroplane written here.
    base_owed_behind: str = ""
    # The reporting point an arrival was asked to report, by name, while it
    # has not reported it.
    expected_vrp: str = ""
    # The field whose Class B the flight has been cleared into, which two-way
    # contact alone does not give (navdata airspace rules).
    cleared_bravo: str = ""
    # And the one it has reported, so it is not asked for it twice.
    vrp_reported: str = ""
    # The traffic this flight has been told about, by callsign: "called",
    # "seen", "looking", "negative", or "done" once it was said to be no
    # factor (atc.trafficinfo).
    traffic_called: dict = field(default_factory=dict)
    # A VFR flight plan opened with flight service and not yet closed.
    flight_plan_open: bool = False
    # Given Special VFR into or out of the zone (atc.svfr), so the
    # below-minima refusal does not apply to it again.
    special_vfr: bool = False
    # The runway change this flight has been told about, "LFQQ:26", so the
    # tower says it once (watch.RunwayWatch).
    runway_change_heard: str = ""
    # The runway was occupied when the landing clearance was due: "continue
    # approach", and the clearance -- or the go-around -- is the tower's to
    # give when it can see which (arrival.ArrivalWatch).
    landing_withheld: bool = False
    # Cleared to land with a departure still on the runway (the FAA's
    # anticipated separation), by the departure's callsign.
    landing_anticipated: str = ""
    # Cleared to land under UK CAP 413 "land after" behind this preceding
    # landing aircraft's callsign.
    land_after_behind: str = ""
    # Held for an arrival on final: lined up behind it, or (in the US) held
    # short of the runway until it has landed, by its callsign.
    held_for_landing: str = ""
    # An orbit for spacing in progress: which way, how far round the track
    # has turned so far, and the last track seen (-1 before the first).
    orbiting: str = ""
    orbit_turned: float = 0.0
    orbit_track: float = -1.0
    # The reporting point an arrival is holding at while the circuit is full.
    holding_at: str = ""
    # When the takeoff clearance was given (time.monotonic), for "expedite".
    cleared_takeoff_at: float = 0.0
    # The liftoff timestamp whose clearance was spent. The surface watch
    # can run after the liftoff debounce has already spent the flag; this
    # ties that spent clearance to this departure rather than excusing a
    # later roll merely because the flight once held one.
    takeoff_clearance_spent_at: float = 0.0
    # The word "expedite" has a shelf life (time.monotonic): while it
    # stands the aeroplane is being told the runway wants it moving, and
    # the crew taxis it briskly rather than at the book's figure.
    expedite_until: float = 0.0
    # The last "standby"/"hold position" this flight was given
    # (time.monotonic): a crew told to wait does not keep asking -- the
    # controller has it on the list and calls back.
    told_to_wait_at: float = float("-inf")
    # A literal "hold position" still standing: the aeroplane stops
    # where it is until the next movement instruction -- a taxi route,
    # a crossing grant, a line-up or a takeoff clearance -- releases it.
    hold_position: bool = False
    # The wind the last takeoff/landing clearance carried, as
    # (direction, kt, gust kt): the baseline a wind check is issued from.
    wind_at_clearance: tuple = ()
    # The point a VFR departure was released by and has not yet reported.
    expected_exit: str = ""
    # "Say again the fix" was the last thing this flight was asked: the
    # next transmission is the fix, named on its own.
    expected_fix: bool = False
    # The station whose busy frequency let this flight's first call go
    # unanswered; the next call there is answered.
    first_call_missed: str = ""
    # The information services that have given this flight the field --
    # runway, wind, QNH, traffic -- once, keyed by station. After that they
    # say what is new, until the field is asked for again.
    field_given_by: set = field(default_factory=set)

    # --- airport operations ---
    departure_runway: str = ""
    arrival_runway: str = ""
    # The pushback the crew/controller briefed: nose-left or nose-right
    # from the flight deck, and the exact final nose heading where the
    # airport graph supplied one. Straight/negative means no direction.
    pushback_direction: str = "straight"
    pushback_target_heading: float = -1.0
    # Seen rolling on the way out -- the ground-speed readings have shown
    # the aeroplane moving since this outbound journey began. It is what
    # separates a holding point reached by taxiing from a stand that
    # happens to sit near the runway end: the distance to the threshold
    # alone cannot tell the two apart (a south stand at Vigo is three
    # hundred metres from the 01 threshold).
    left_the_stand: bool = False
    # Consecutive airborne readings while the session is still the takeoff
    # roll: at speed the gear's own word is noisy -- the struts unload and
    # touch again, a skipped sim frame reads the same -- so outbound, one
    # airborne read is a bounce and only the one that keeps answering is a
    # liftoff. Counted only in the roll phases; zero everywhere else.
    roll_air_ticks: int = 0
    taxi_route: list[str] = field(default_factory=list)
    hold_short_of: str = ""
    # The same route on the simulator's own taxiways, where it came from
    # there (:mod:`meridianatc.atc.taxi`): the graph nodes, the line the map
    # draws as (latitude, longitude), every runway it crosses in order, and
    # the stand number of a taxi in. All empty for an invented route.
    taxi_nodes: list = field(default_factory=list)
    taxi_path: list[tuple[float, float]] = field(default_factory=list)
    taxi_crossings: list[str] = field(default_factory=list)
    # The holding point's paved way onto the runway and just past it
    # onto the centreline, from the same plan (TaxiPlan.lineup): what
    # "line up and wait" is flown along, where there is a real route.
    lineup_path: list[tuple[float, float]] = field(default_factory=list)
    # An intersection departure (TaxiPlan.intersection): the taxiway the
    # aeroplane joins the runway at and the pavement still ahead of it.
    # The takeoff clearance names the first and offers the second (JO
    # 7110.65 3-7-1); both empty/zero for a full-length departure.
    departure_intersection: str = ""
    departure_remaining_m: float = 0.0
    # An acknowledged LAHSO restriction: the crossing runway and the point
    # on the landing runway before which the aircraft must stop. Empty/zero
    # for an unrestricted landing; cleared when the restriction is spent or
    # the landing is abandoned.
    lahso_runway: str = ""
    # Set when the aircraft is first seen off its landing runway before the
    # hold-short point; the restriction is then spent even if it taxies on
    # abeam the intersection before stopping.
    lahso_exit_before: bool = False
    lahso_lat: float = 0.0
    lahso_lon: float = 0.0
    lahso_distance_nm: float = 0.0
    # For FAA taxiway LAHSO, the authorized crossing contact's callsign.
    lahso_taxiway_behind: str = ""
    # The autonomous first officer's own preference for an intersection
    # departure: rolled once a flight, the way a crew's habit is, and
    # only ever an ask -- the taxi planner still decides whether the
    # runway has an entry to offer that leaves the type's takeoff
    # distance ahead of it.
    intersection_preferred: bool = False
    # Each runway the route crosses is a clearance of its own, taken one at
    # a time in the order they are met: ``crossing_index`` is how far down
    # the list the aircraft has got, and ``crossing_granted`` the one it is
    # cleared across right now. A granted crossing makes that runway the
    # allowed one (``cleared_runway``) until the aircraft is off it again.
    crossing_index: int = 0
    crossing_granted: str = ""
    # A long taxi cut in two (atc.taxi.split_route): the taxiways still to
    # be given, where (lat, lon) the aeroplane was told to hold short for
    # them, and whether it is a taxi in.
    taxi_rest: list[str] = field(default_factory=list)
    taxi_split_at: tuple | None = None
    taxi_rest_inbound: bool = False
    taxi_stand: int | None = None
    # What the controller last offered to help with -- "taxi" when the
    # aeroplane was seen off its cleared route, "flight" after one deviation
    # call too many -- and when. An affirmative inside the window that
    # follows answers the offer; silence or "negative" lets it lapse.
    assist_offered: str = ""
    assist_offered_at: float = 0.0
    # The last "verify altitude/heading/speed" the deviation watch put on
    # the frequency -- which kind, and when. A query is not a clearance, so
    # nothing is owed back in items; the crew answers it with a report and
    # this stamp is how the answer is owed at all.
    deviation_query: str = ""
    deviation_query_at: float = 0.0
    cleared_takeoff: bool = False
    # The tower's "cancel takeoff clearance" (JO 7110.65 3-9-11), said for
    # safety with somebody on the runway: set when the call was made, held
    # until a fresh clearance or the reject's reset ends it. The roll stops
    # on it below V1 the way it stops on a crew's own reject.
    takeoff_cancelled: bool = False
    cleared_landing: bool = False
    # Sent round, and not yet back on the final. No landing clearance is
    # issued while this is set: it is cleared when the aeroplane is in the
    # cone again and descending, or when it lands. The revision is the
    # order's identity: the boolean alone cannot distinguish a second
    # controller order while the first latch is still up, and the climb
    # witnesses stop the tower judging the still-descending first seconds
    # of the missed approach as "re-established" before the crew has had
    # one tick to execute it.
    going_around: bool = False
    going_around_revision: int = 0
    # Only a controller's explicit order is an order. A pilot's own
    # "going around" report also latches the episode for the tower's
    # landing-clearance logic, but must not echo back to the crew that
    # initiated it as though ATC had commanded a second missed approach.
    going_around_ordered_revision: int = 0
    going_around_reference_altitude_ft: float = 0.0
    going_around_climbed: bool = False
    # Reaching the assigned missed-approach level is remembered separately:
    # after radar vectors begin, the descent back toward the next intercept
    # must not make the unfinished-missed gate true again.
    going_around_missed_reached: bool = False
    # Cleared for the option: the touch-and-go, the low approach or the full
    # stop. Not a landing clearance, and not a takeoff clearance either, but
    # it covers both halves of a touch-and-go.
    cleared_option: bool = False
    # The last touchdown, so a liftoff straight after it can be told from a
    # takeoff: when, on which runway, whether it was cleared, and the slowest
    # the rollout got. ``rollout_liftoff_at`` is set while an aeroplane that
    # got airborne again off that rollout has not yet been classified.
    touchdown_at: float = 0.0
    touchdown_runway: str = ""
    touchdown_cleared: bool = False
    rollout_min_kt: float = 0.0
    rollout_liftoff_at: float = 0.0
    # When an enroute descent read began. A level-off capture dips a few
    # hundred feet per minute for seconds; only a sustained descent is the
    # arrival phase, so the clock below is the witness.
    descending_since: float = 0.0
    # The last liftoff read outbound. A re-touch inside the settling
    # window that follows it -- the struts' own bounce straight off the
    # runway, a settle back after a low rotation -- is still the
    # takeoff's contact, not a landing's: nothing about a touchdown
    # (the record, the advisory, the go-around arithmetic) may be hung
    # on it.
    departed_at: float = 0.0
    # The touchdown already judged a full stop, so it is judged once.
    full_stop_judged_at: float = 0.0
    # What the tower watches to tell a go-around from a bump: the lowest
    # altitude seen on this final, and when the current climb began.
    final_low_ft: float = 0.0
    climb_since: float = 0.0
    # The approach the pilot asked for ("request RNAV 25L"), given whenever
    # the runway has it.
    requested_approach: str = ""
    # The STAR the filed scenario/plan asks the arrival controller for. It
    # is not flown merely because it is here: ``descend_via`` is still set
    # only when ATC issues the clearance.
    requested_star: str = ""
    # Whether the landing that has just happened was a cleared one. The
    # clearance itself is spent on touchdown -- it covers one landing -- so
    # the fact of it has to be kept separately, and it is what decides
    # whether the tower welcomes the aeroplane or has already had words with
    # it about arriving uninvited.
    landed_cleared: bool = False
    atis_letter: str = ""
    atis_acknowledged: str = ""
    # The runway the aircraft is currently allowed to be on, and the one it
    # actually is on. A runway is the one piece of an airport where being
    # somewhere without a clearance is an event in its own right, so the two
    # are tracked separately and compared rather than assumed to agree.
    # Held on the runway waiting for it to clear. Separate from being cleared
    # for takeoff, because an aircraft lined up has not been cleared to go.
    lined_up: bool = False
    lined_up_at: float = 0.0
    held_for_departure_release: bool = False
    conditional_lineup_behind: str = ""
    cleared_runway: str = ""
    occupying_runway: str = ""
    # The runway end the arrival was cleared to before ``arrival_runway``
    # last changed, and when the watch saw the change: a mid-approach
    # runway swap means the aeroplane is repositioning nearer the old end
    # than the new one for minutes, which is not a wrong-surface lineup.
    arrival_runway_prev: str = ""
    arrival_runway_at: float = 0.0
    _arrival_runway_seen: str = ""
    # Advisories already given. A controller says "you departed without a
    # clearance" once, not once per poll of the simulator.
    advisories: set[str] = field(default_factory=set)
    # The queue position last said on the frequency (foresight.ForesightWatch):
    # "number two" is repeated only when it becomes a different number.
    sequence_said: int = 0
    # What the watches want told in the cockpit rather than on the radio:
    # (cue, {substitutions}) pairs the crew director drains one a pass --
    # the first officer's "looks like we'll be number two".
    crew_notes: list = field(default_factory=list)

    # An emergency or an urgency the pilot has declared, which every position
    # answers and which outranks whatever else was being discussed.
    emergency: str = ""
    # A minimum-fuel advisory. AIM 5-5-15: not an emergency and no
    # priority is implied, so it is kept apart from the emergency state.
    minimum_fuel: bool = False
    # What the pilot said when asked: souls on board, fuel endurance.
    emergency_details: dict[str, Any] = field(default_factory=dict)
    # What is wrong, when the crew has said -- "fire", "engine", "gear",
    # "medical", "fuel" and the like. The declaration often carries it,
    # the answer to the controller's question always does.
    emergency_detail: str = ""

    # --- conversation ---
    phase: Phase = Phase.PREFLIGHT
    current_station: Station | None = None
    pending: Instruction | None = None
    # The last instruction issued, readback or no. Kept after the readback
    # clears it so "say again" can be answered with what was actually said
    # rather than with a request to say again.
    last_instruction: Instruction | None = None
    contacted: set[str] = field(default_factory=set)
    last_transmission_at: float = 0.0
    handoff_pending: Station | None = None
    handoff_offered_at: float = 0.0
    # The HF station a flight was sent to over the ocean. It cannot be tuned
    # on COM1, so it is held here, and it is who answers until the next
    # domestic sector takes the flight back (atc/enroute.py).
    oceanic: Station | None = None
    # The data link, while the flight is logged on with a data authority:
    # oceanic sectors for an aircraft that carries the box (atc.cpdlc).
    # Instructions the authority issues ride the link instead of HF.
    cpdlc: Any = None
    # When the flight was handed away from each en-route station, by
    # station_key: a centre never hands a flight back to the one it has
    # just left (atc/enroute.py, Engine._handing_back).
    left_at: dict[str, float] = field(default_factory=dict)
    # When the flight came onto the en-route frequency it is on now by a
    # handoff, so that controller keeps it a few minutes (0: not handed).
    with_since: float = 0.0

    # --- history, for the transcript pane ---
    log: list[tuple[float, str, str]] = field(default_factory=list)

    # ------------------------------------------------------------------

    def established_with(self, station: Station | None) -> bool:
        """Whether two-way contact exists, which allows the abbreviated callsign."""
        return bool(station) and station_key(station) in self.contacted

    @property
    def visual(self) -> bool:
        """Flown by sight in the circuit: a VFR flight, or circuits asked
        for under any rules.

        Asking for touch-and-goes used to make the flight VFR, which is a
        change of rules nobody asked for and which stayed after the last
        circuit. The circuit is worked the same either way, so it is this
        that the circuit's gates ask, and the rules are left alone.
        """
        return not self.ifr or self.pattern_work

    def re_touch_is_the_takeoffs(self) -> bool:
        """Whether a wheels-down read right now is the takeoff's own
        contact and not a landing.

        The roll's strut bounce and the climb-out's settle back both
        read as a touchdown to a watcher that takes the gear at its
        word: an aeroplane the session still counts outbound has no
        landing to record, and a departure's re-touch inside the
        settling window is the takeoff finishing what it started. Only
        a departure that comes back past the window really came back.
        """
        if not self.phase.outbound:
            return False
        if self.phase is Phase.DEPARTURE:
            return time.monotonic() - self.departed_at < SETTLING_TOUCH_S
        return True

    def establish(self, station: Station | None) -> None:
        if not station:
            return
        self.contacted.add(station_key(station))
        # The call that lands on the station a handoff named is the
        # check-in that discharges it. Left pending after that, the
        # handoff is a stale claim on COM1 -- the FO's surface tuning
        # kept obeying a "contact tower" long after the tower was
        # being talked to.
        if self.handoff_pending is not None \
                and station_key(self.handoff_pending) == station_key(station):
            self.handoff_pending = None

    def remember(self, instruction: Instruction) -> Instruction:
        """Hold an instruction, and owe a readback for it if one is due.

        Only an instruction that actually requires a readback becomes pending.
        An advisory -- "continue approach", "expect the ILS" -- is information
        rather than a clearance, so it never becomes one, and it never clears a
        readback that is still owed either: the pilot who has not read back a
        hold-short instruction still has not read it back.
        """
        if not instruction.language:
            instruction.language = getattr(self.aircraft, "language", "") or "en"
        self.last_instruction = instruction
        if instruction.kind in ("ifr_clearance", "ifr_popup", "vfr_release") \
                and instruction.text:
            self.last_clearance = instruction.text
        if instruction.kind in _RELEASES_HOLD:
            # The next movement instruction is the release a "hold
            # position" waits for; a wind check or a handoff is not.
            self.hold_position = False
        if instruction.readback_required:
            if self.pending is instruction:
                return instruction
            if self.pending is not None:
                # A second owed readback displaces the first. The displaced
                # instruction was still given, so what it changed is
                # applied: the chase for its readback is what is lost.
                link = self.cpdlc
                if (link is not None and link.pending is not None
                        and link.pending.instruction is self.pending):
                    link.pending.closed = "superseded"
                    link.pending = None
                if self.pending.values:
                    self.apply(self.pending.values, self.pending.kind)
            self.pending = instruction
            # A link is up and this is the authority's instruction: it is
            # uplinked rather than voiced, and WILCO is its readback.
            link = self.cpdlc
            if link is not None and link.takes(instruction):
                link.uplink(instruction)
        return instruction

    def clear_pending(self) -> None:
        self.pending = None

    def clear_weather_deviation(self) -> None:
        """Reset all weather-deviation steering and approval fields together."""
        self.deviating = ""
        self.weather_deviation_side = ""
        self.weather_deviation_degrees = 0
        self.weather_deviation_miles_nm = 0
        self.weather_deviation_rejoin = ""
        self.weather_deviation_at = 0.0
        self.weather_deviation_course = -1.0
        self.weather_deviation_urgent = False

    def note(self, who: str, text: str) -> None:
        self.log.append((time.time(), who, text))
        if len(self.log) > 500:
            del self.log[:100]

    def apply(self, values: dict[str, Any], kind: str = "") -> None:
        """Record what an accepted instruction changed."""
        if "altitude_ft" in values:
            self.assigned_altitude_ft = float(values["altitude_ft"])
        if "vfr_ceiling_ft" in values:
            self.vfr_ceiling_ft = float(values["vfr_ceiling_ft"])
        if "pattern_direction" in values:
            self.pattern_direction = str(values["pattern_direction"])
        if "heading" in values:
            self.assigned_heading = float(values["heading"])
        if "speed_kt" in values:
            self.assigned_speed_kt = float(values["speed_kt"])
        if "squawk" in values:
            self.squawk = str(values["squawk"])
            self.squawk_assigned = True
        if values.get("altimeter"):
            self.altimeter = float(values["altimeter"])
        if kind == "landing_clearance":
            if values.get("lahso_runway"):
                self.accept_lahso(
                    str(values.get("lahso_runway", "")),
                    float(values.get("lahso_lat", 0.0) or 0.0),
                    float(values.get("lahso_lon", 0.0) or 0.0),
                    float(values.get("lahso_distance_nm", 0.0) or 0.0))
            else:
                self.clear_lahso()
        if "runway" in values and kind not in ("cross_runway", "hold_short"):
            # A crossing or a hold-short names the runway it is ABOUT --
            # the pavement being crossed or held short of -- not the one
            # the flight is leaving from: "cross runway 15" on the way to
            # 24 must not turn the departure into a 15 departure, which
            # is exactly what the crew then read out at the bars.
            if self.phase.outbound:
                self.departure_runway = str(values["runway"])
            else:
                self.arrival_runway = str(values["runway"])

    def accept_lahso(self, runway: str, lat: float, lon: float,
                     distance_nm: float) -> None:
        """Record the hold-short point of an accepted LAHSO clearance."""
        self.lahso_runway = str(runway or "")
        self.lahso_exit_before = False
        self.lahso_lat = float(lat or 0.0)
        self.lahso_lon = float(lon or 0.0)
        self.lahso_distance_nm = float(distance_nm or 0.0)
        if not self.lahso_runway.lower().startswith("taxiway "):
            self.lahso_taxiway_behind = ""

    def clear_lahso(self) -> None:
        """Spend or abandon the LAHSO restriction."""
        self.lahso_runway = ""
        self.lahso_exit_before = False
        self.lahso_lat = 0.0
        self.lahso_lon = 0.0
        self.lahso_distance_nm = 0.0
        self.lahso_taxiway_behind = ""

    def allow_runway(self, runway: str) -> None:
        """Record that the aircraft may now occupy a runway.

        Set by every clearance that puts an aircraft on the pavement -- take
        off, land, line up, cross -- and read by the surface watch, which
        otherwise reads a runway entry as an incursion.
        """
        self.cleared_runway = str(runway or "")

    def note_clearance_wind(self, weather) -> None:
        """The wind a clearance carried, kept so a wind check can be
        issued when it has moved since."""
        if weather is not None:
            self.wind_at_clearance = (
                float(getattr(weather, "wind_dir", 0.0) or 0.0),
                float(getattr(weather, "wind_kt", 0.0) or 0.0),
                float(getattr(weather, "gust_kt", 0.0) or 0.0))

    def pending_crossing(self) -> str:
        """The runway whose crossing the aircraft has reached or is still
        to reach first, or "" when every crossing on the route is done."""
        if 0 <= self.crossing_index < len(self.taxi_crossings):
            return self.taxi_crossings[self.crossing_index]
        return ""

    def grant_crossing(self, runway: str) -> None:
        """Record a crossing clearance: that runway is the allowed one
        until the aircraft is off it again."""
        self.crossing_granted = str(runway or "")
        self.hold_position = False
        self.allow_runway(runway)

    def spend_crossing(self) -> str:
        """The pending crossing now behind the aircraft, granted or not.

        The limit moves to the next runway on the route -- which is what the
        pilot must hold short of now -- and nothing is allowed on any runway
        until the next crossing, the line-up or the takeoff says otherwise.
        """
        crossed = self.pending_crossing()
        self.crossing_index += 1
        self.crossing_granted = ""
        self.allow_runway("")
        self.hold_short_of = self.pending_crossing()
        return crossed

    def abort_crossing(self) -> str:
        """The aircraft came back off the side it entered from.

        That runway is still ahead on the route, so it remains the pending
        crossing; only the permission to be on it ends. Spending the crossing
        here silently deleted the very runway the aircraft still had to cross.
        """
        crossing = self.pending_crossing()
        self.crossing_granted = ""
        self.allow_runway("")
        self.hold_short_of = crossing
        return crossing

    def runway_crossing_ahead(self) -> bool:
        """Whether a runway still has to be crossed before the taxi's end.

        The departure runway's own holding point is not one of these:
        ``hold_short_of`` is only set for a runway crossed on the way,
        never for the assigned strip itself.
        """
        return bool(self.pending_crossing() or self.crossing_granted
                    or self.hold_short_of)

    def tell_to_wait(self, hold: bool = False) -> None:
        """The controller's answer was to wait -- "standby", or a
        literal "hold position". A crew told either one waits for the
        callback instead of asking again; a crew told the second one
        also stops the aeroplane where it is."""
        self.told_to_wait_at = time.monotonic()
        if hold:
            self.hold_position = True

    def mark_going_around(self) -> None:
        """Latch a fresh missed-approach order with a new identity."""
        mark_going_around(self)

    def clear_going_around(self) -> None:
        """Clear the missed-approach latch and its climb witnesses."""
        clear_going_around(self)

    def advise_once(self, key: str) -> bool:
        """True the first time an advisory is due, False every time after."""
        if key in self.advisories:
            return False
        self.advisories.add(key)
        return True

    def offer_assistance(self, what: str, at: float) -> bool:
        """Offer help with ``what`` once, an hour apart at most.

        The offer the taxi and deviation watches share: it is made once
        per thing offered -- a new taxi route is a new offer -- and it
        lapses with :meth:`answer_assistance`.
        """
        import time as _time
        if self.assist_offered == what \
                and at - self.assist_offered_at < 3600.0:
            return False
        self.assist_offered, self.assist_offered_at = what, at or \
            _time.monotonic()
        return True

    def assistance_offered(self, what: str = "", within_s: float = 180.0) -> bool:
        """An offer still open: ``what`` (or any) was made recently."""
        import time as _time
        if not self.assist_offered:
            return False
        if what and self.assist_offered != what:
            return False
        return _time.monotonic() - self.assist_offered_at < within_s

    def answer_assistance(self) -> str:
        """The open offer, taken or declined -- which closes it either way."""
        offered, self.assist_offered = self.assist_offered, ""
        return offered


def clear_landing_clearance(session) -> None:
    """Spend the landing clearance and everything that hangs off it.

    A go-around is the landing clearance not flown: the runway allowance,
    any LAHSO restriction and any withheld/anticipated landing all belong
    to the approach that was abandoned. Left behind, ``cleared_runway``
    still tells the surface watch the aeroplane may use the runway and the
    tower still thinks it owes a clearance it has already spent.
    """
    session.cleared_landing = False
    if hasattr(session, "landing_withheld"):
        session.landing_withheld = False
    if hasattr(session, "landing_anticipated"):
        session.landing_anticipated = ""
    if hasattr(session, "land_after_behind"):
        session.land_after_behind = ""
    if hasattr(session, "lahso_taxiway_behind"):
        session.lahso_taxiway_behind = ""
    clear_lahso = getattr(session, "clear_lahso", None)
    if callable(clear_lahso):
        clear_lahso()
    allow_runway = getattr(session, "allow_runway", None)
    if callable(allow_runway):
        allow_runway("")
    elif hasattr(session, "cleared_runway"):
        session.cleared_runway = ""


def mark_going_around(session, ordered: bool = False) -> None:
    """Record a fresh missed-approach episode on any session-shaped object.

    The boolean remains the controller-facing state; the revision is the
    episode's identity. ``ordered`` marks the subset that was an explicit
    ATC command and is therefore a rising edge an autonomous crew must act
    on. A pilot-initiated report is the same episode for the controller but
    is not a new command to the pilot who just announced it. Each fresh
    episode also resets the climb witnesses: until the aeroplane has
    demonstrably climbed away, its continued descent on the final is the
    missed approach not yet executed, never evidence of being re-established.
    The diagnostic latches belong to one episode too: left set, the second
    go-around never logged why the tower was holding its clearance.
    """
    session.going_around = True
    session.going_around_revision = int(
        getattr(session, "going_around_revision", 0) or 0) + 1
    if ordered:
        session.going_around_ordered_revision = session.going_around_revision
    session.going_around_reference_altitude_ft = 0.0
    session.going_around_climbed = False
    session.going_around_missed_reached = False
    session._tower_gate_why = ""
    session._vectors_too_high_key = None


def clear_going_around(session) -> None:
    """Clear a completed or abandoned go-around on any session-shaped object."""
    session.going_around = False
    session.going_around_ordered_revision = 0
    session.going_around_reference_altitude_ft = 0.0
    session.going_around_climbed = False
    session.going_around_missed_reached = False
    session._tower_gate_why = ""
    session._vectors_too_high_key = None


def station_key(station: Station | None) -> str:
    """Stable identity for a controller position."""
    if station is None:
        return ""
    return f"{station.ident}:{station.position}:{station.mhz:.3f}"
