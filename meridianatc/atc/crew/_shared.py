"""The rest of the aeroplane.

Everything on the radio is a controller. This is everybody else: the first
officer in the other seat, the captain on the address system, and the cabin
crew behind you. None of it goes out over the air, and all of it is off
unless somebody has asked for it.

Why it is not more controller
-----------------------------

The controller is bound by phraseology. What it says is prescribed, it is
checked against a readback, and it is wrong if it deviates. Nothing here is
any of that. The moment the two are written in one place the temptation is to
let the crew say things the controller then has to reason about, and they
never do: the crew read the same aircraft state the controller reads, and
that is the whole of the coupling between them.

What decides when somebody speaks
---------------------------------

The flight itself. The phase machine the controller already keeps, plus the
altitude crossings a phase does not capture -- ten thousand feet, a thousand
above the ground -- and two clocks, for the things that happen after a while
rather than at a moment: the drinks service, and the captain getting round to
the welcome announcement.

Each cue fires once per flight. The most obviously wrong thing a cabin crew
can do is give the safety briefing twice.

What stops somebody saying it anyway
------------------------------------

A cue fires on an event; its lines are spoken over the following seconds. That
gap is where the crew stop describing the aeroplane and start reciting at it --
"V one, rotate" to an aeroplane already five hundred feet up, or a purser
announcing the seatbelt sign off while it is still lit. So a line that makes a
claim about a switch names a condition, and the condition is checked when the
line comes due rather than when it was queued. A callout that has been overtaken
is dropped; a cabin announcement about a switch waits for the switch. The
conditions themselves are in :mod:`meridianatc.atc.crew_lines`, next to the words
they belong to.

What stops two of them arriving at once
---------------------------------------

Cues are minutes apart in the air and they arrive in threes on the ground. The
doors, the push and the captain's welcome all hang on the parking brake coming
off; the taxi checklist, the cabin manager's welcome and the safety
demonstration all hang on the aeroplane starting to roll. A cue's ``delay``
says how long after the event a real crew would start, and each of them was
laid out from that event alone -- as though whatever was in front of it took
no time to say. A departure's first announcement is forty seconds of words.

So the welcome was dated inside the captain's announcement and the briefing
inside the welcome, and because the queue is one list of lines and the drain
took the earliest due one whoever it belonged to, what came out of the speaker
was the three of them cut into each other a paragraph at a time. Every
announcement was complete and in order; what the pilot heard was neither, on
every flight, before the aeroplane had gone anywhere.

Two things hold it apart now, at either end.
:meth:`~CrewDirector._behind_the_queue` makes the delay a *minimum*, so an
announcement is laid out behind what is still to be said rather than on top of
it. :meth:`~CrewDirector._floor` is the guarantee underneath that: an
announcement that has begun holds the speaker until it has finished, however
far the guesses in the queue have drifted from what the words actually took.

And a departure is more words than a short taxi has room for, so what is still
queued when the wheels leave the ground is dropped rather than read to an
aeroplane in the climb -- the same rule as the callout that missed its moment,
applied to the part of the flight that has been left behind.

Where the sound goes
--------------------

Not through the radio player. The first officer is not on the frequency and
must not queue behind it: a controller calling you in the middle of the
safety demonstration has to arrive when they called, not forty seconds later.
:class:`~meridianatc.audio.io.CabinPlayer` is a second audio path for exactly
this, and it is also why the intercom and the cabin have their own effect
profiles -- a first officer who arrives with a squelch burst gets filed by
the ear as a second controller.
"""

from __future__ import annotations

import logging
import re
import threading
import time
from dataclasses import dataclass, field, replace

import numpy as np

from ...audio import aboard
from ...audio.announcements import AnnouncementLibrary, Flight
from ...audio.announcements import load as load_recording
from ...audio.applause import SAMPLE_RATE as APPLAUSE_RATE
from ...audio.applause import applause
from ...audio.boarding import SAMPLE_RATE as BOARDING_RATE
from ...audio.boarding import bed as boarding_bed
from ...audio.boarding import cached_bed as _cached_boarding_bed
from ...audio.boarding import warm_bed_async as _warm_boarding_bed
from ...audio.chime import chime as make_chime
from ...audio.chime import silence
from ...audio.imperfections import rng_for
from ...audio.radio_fx import PROFILE_CABIN, PROFILE_INTERCOM
from ...audio.voices import accent_for, in_language
from ...audio.voices import gender_of as voice_gender
from ...audio.voices import language_of as voice_language
from ...logs import CREW
from ...navdata.db import transition_altitude
from .. import aircraft_class, checklist_files, interphone, vspeeds
from .. import profile as flight_profile
from ..callouts import Callouts, Situation
from ..checklist import OFFER_SETTLE_S, ChecklistRunner
from ..copilot import confirmation
from ..crew_lines import (
    ANSWERS,
    CABIN,
    CABIN_PA,
    CAPTAIN,
    CHECKLIST_DIGITS,
    CHECKLIST_WORDS,
    CONDITIONS,
    CUE_GROUPS,
    CUE_RECORDINGS,
    FIRST_OFFICER,
    FIRST_OFFICER_ANSWERS,
    FIRST_OFFICER_WORDS,
    GROUND,
    GROUP_SIDE,
    INTERCOM,
    LEG_WORDS,
    NOTICE_WORDS,
    PURSER,
    RECORDED_ONLY,
    SCRIPTS,
    Line,
)
from ..landing import APPLAUSE_FPM, touchdown_rate
from ..local_time import field_hour, host_hour
from ..notices import SAFETY as SAFETY_NOTICES
from ..notices import Notices, Watching
from ..session import FlightSession, Phase

_ORIG_BOARDING_BED = boarding_bed

log = logging.getLogger(__name__)


# Surnames the captain can have. Only ever spoken, never matched against
# anything, and picked from the aircraft registration so the same aeroplane
# keeps the same captain.
CAPTAIN_NAMES: tuple[str, ...] = (
    "Bergman", "Calloway", "Doyle", "Enright", "Fairbairn", "Grantham",
    "Hollis", "Ingram", "Jarrett", "Kendall", "Lindqvist", "Marchetti",
    "Novak", "Okafor", "Pemberton", "Quintero", "Radcliffe", "Sandoval",
    "Thackeray", "Ueda", "Vasquez", "Whitfield", "Yarrow", "Zelinski",
)

# The cabin manager's first name, and the names of the crew they say are
# working with them.
#
# First names, unlike the captain's surname, because that is how a cabin crew
# introduce themselves and it is the whole reason the announcement lands:
# "my name is Cassandra" is a person, "your cabin manager" is a job. Picked
# from the registration like everything else here, so the same aeroplane keeps
# the same crew across a re-fly, and by language, because a German cabin
# announcing a purser called Siobhan is the immersion going the other way.
#
# One pool of each gender per language. Which pool the manager comes from
# follows the cabin voice: a pilot who has asked for a man in the back gets a
# man's name with him, and the written lines are worded so that either works.
FIRST_NAMES: dict[str, dict[str, tuple[str, ...]]] = {
    "en": {
        "f": ("Cassandra", "Eleanor", "Fiona", "Harriet", "Imogen", "Joanna",
              "Katherine", "Louise", "Megan", "Nadia", "Olivia", "Rebecca",
              "Siobhan", "Tessa", "Verity", "Yasmin"),
        "m": ("Adrian", "Callum", "Douglas", "Edward", "Gareth", "Howard",
              "Julian", "Malcolm", "Nathan", "Oliver", "Peter", "Roland",
              "Simon", "Trevor", "Vincent", "Warren"),
    },
    "fr": {
        "f": ("Amelie", "Beatrice", "Camille", "Delphine", "Elodie",
              "Fabienne", "Genevieve", "Helene", "Isabelle", "Juliette",
              "Laurence", "Margaux", "Nathalie", "Ophelie", "Sandrine",
              "Veronique"),
        "m": ("Antoine", "Bertrand", "Cedric", "Damien", "Emile", "Fabrice",
              "Gregoire", "Hugues", "Jerome", "Laurent", "Mathieu", "Olivier",
              "Pascal", "Romain", "Sylvain", "Thierry"),
    },
    "de": {
        "f": ("Annika", "Birgit", "Claudia", "Dorothea", "Elke", "Franziska",
              "Gudrun", "Heike", "Ingrid", "Johanna", "Katrin", "Lena",
              "Marlene", "Nadine", "Sabine", "Theresa"),
        "m": ("Andreas", "Bernd", "Christoph", "Dietmar", "Erik", "Florian",
              "Gerhard", "Helmut", "Jonas", "Klaus", "Lukas", "Matthias",
              "Norbert", "Rainer", "Stefan", "Tobias"),
    },
    "nl": {
        "f": ("Anouk", "Bente", "Charlotte", "Dorien", "Els", "Femke",
              "Griet", "Hanne", "Ilse", "Joke", "Katrien", "Lotte",
              "Marieke", "Nele", "Saskia", "Veerle"),
        "m": ("Arne", "Bram", "Christophe", "Dirk", "Elias", "Frederik",
              "Geert", "Hendrik", "Jeroen", "Koen", "Lars", "Maarten",
              "Niels", "Pieter", "Sander", "Wouter"),
    },
}

# How many other cabin crew the manager names. Two is what a narrowbody
# actually carries behind the front pair and is short enough to say in one
# breath; naming nine on a 777 would be a list, not a welcome.
CREW_NAMED = 2

# How long after levelling off in the cruise the captain gets round to the
# welcome, and how long after that the trolley appears. Both are the sort of
# delay a real flight has and a scripted one never does.
WELCOME_DELAY_S = 90.0
SERVICE_DELAY_S = 420.0
# On the flight deck the galley call comes before the cabin service does.
GALLEY_DELAY_S = 330.0
# How often the first officer says something unprompted in a long cruise,
# and only with the chatter turned up.
CHATTER_EVERY_S = 900.0
# How long an advisor's notice pick stands before the same set is asked
# about again -- a declined or unpicked notice stays due while its
# condition holds, and without a re-ask clock the situation loop would
# put the same question to the provider every pass.
NOTICE_REASK_S = 30.0

# The altitude bands the callouts hang on. Above the transition the crew
# would be calling flight levels, but ten thousand is where the signs and the
# lights change and that is what the cabin hears.
TEN_THOUSAND_FT = 10_000.0
# The phases that mean the aeroplane has not gone anywhere yet. Boarding
# happens in all of them: a clearance is something the flight deck does while
# the cabin fills up, not something that ends the boarding.
AT_THE_STAND = (Phase.PREFLIGHT, Phase.CLEARED, Phase.PUSHBACK)


def _about_how_long(text: str) -> float:
    """Roughly how long a line will take to say, in seconds.

    A guess, and only ever used before anything has been rendered: to space a
    cue's own lines when it is queued, and to work out where the end of the
    queue is so that the next cue goes behind it rather than on top of it.
    Roughly three words a second plus a second of margin, deliberately
    generous -- :meth:`CrewDirector._close_up` replaces the guess with the
    real length the moment the line has actually been played.
    """
    return 1.2 + len(text.split()) / 2.6


@dataclass
class _Pending:
    """Something waiting for its moment: a line, or a recording."""

    at: float
    line: Line
    cue: str
    # A file the pilot supplied, played instead of synthesising the line.
    recording: object = None
    # When to give up on a line whose condition has not come true. Equal to
    # ``at`` for a line with no patience, which is a line that is dropped the
    # moment it stops being worth saying.
    expires: float = 0.0
    # The line, already rendered, from before it was due. An announcement is
    # several lines long and the synthesiser is not instant, so a line
    # rendered only once the line before it had finished playing put the
    # whole of that render into the gap between the two. Not compared: a
    # transmission carries a numpy array, and two of those do not answer
    # ``==`` with a yes or a no.
    voice: object = field(default=None, compare=False)
    # A render already asked of the lane and not yet back. Seconds of work
    # happen off the situation loop now, so this is what stops ``_prepare``
    # asking for the same line every pass while the first ask is still
    # being spoken into a waveform.
    rendering: bool = field(default=False, compare=False)
    # The lane tried and the synthesiser said no. Read by the drain as
    # "drop the line" rather than as "wait longer": a render that failed
    # once fails every time, and asking again is a nine-second delay on
    # every line for the rest of the flight.
    failed: bool = field(default=False, compare=False)
    # After this, a callout is not worth saying (immersion.first_officer
    # .callout_late_s past the moment it was queued for). Zero for a line
    # that keeps. Set from the clock when it is queued, so a queue wound on
    # by hand does not age it.
    stale_at: float = 0.0
    # The instruction a "confirm" line is the other seat's hearing of, kept
    # so the drain can drop it when the real readback has already gone out.
    instruction: object = field(default=None, compare=False)


@dataclass
class CrewState:
    """What the crew have already done on this flight."""

    said: set[str] = field(default_factory=set)
    queue: list[_Pending] = field(default_factory=list)
    levelled_at: float = 0.0
    last_chatter: float = 0.0
    # The highest the aeroplane has been, so a descent is a descent rather
    # than a level-off after a climb.
    highest_ft: float = 0.0
    # Which alternative of each cue was used, so a re-armed cue does not
    # repeat the same wording.
    variants: dict[str, int] = field(default_factory=dict)
    # Which switches this aeroplane has been seen to work. A light single
    # reports a seatbelt sign it has not got as permanently off, and a cabin
    # that believed that would never make an announcement about it again --
    # so a switch is only believed once it has been seen used.
    switches: set[str] = field(default_factory=set)
    # Whether this aeroplane has been seen moving under somebody else's
    # power, and since when it has been stationary again. Together they are
    # the end of the push, which is a moment no phase and no variable
    # actually reports: GSX says so when GSX is there, and when it is not,
    # an aeroplane that rolled off the stand and has stopped again has been
    # pushed and is now waiting to taxi.
    pushing: bool = False
    still_since: float = 0.0
    # Whether the brakes have come off at the stand. Its own flag rather
    # than "did the doors-closed cue fire", because that cue belongs to the
    # briefings switch -- and a pilot who turned the briefings off would
    # otherwise have moved the cabin manager's welcome to the taxi without
    # asking for anything of the sort.
    off_stand: bool = False
    # The names the cabin introduced itself by, kept so that a pilot can
    # answer the purser by name and be understood.
    named: tuple[str, ...] = ()
    # When the boarding music is due to start, and whether it is running. The
    # bed is not a queued line -- it has no length and nothing waits for it --
    # so it keeps its own clock rather than a place in the queue.
    music_at: float = 0.0
    music_on: bool = False
    # Which announcement is being said. The queue is a list of lines and the
    # drain used to take the earliest due one of them whoever it belonged to,
    # so two announcements whose schedules overlapped came out of the speaker
    # a paragraph each: the cabin manager's welcome and the safety briefing
    # spliced into one another. This is what holds the floor until the
    # announcement that has begun has finished.
    saying: str = ""
    # The applause after a gentle touchdown: when it is due, and when it
    # stops being worth doing. Like the music it is not a queued line --
    # nobody is speaking -- so it keeps its own clock.
    applause_at: float = 0.0
    applause_until: float = 0.0




# --------------------------------------------------------------------------
# small conversions
# --------------------------------------------------------------------------
#
# The fragments the announcements are *built* from rather than written from: a
# cruising level, a flight time, a clock. They live here because they are
# arithmetic and the words are in crew_lines, and they are a table because the
# alternative was what this program used to do -- read a German cabin
# announcement and then say "flight level 350" in the middle of it.

_WORDS: dict[str, dict[str, str]] = {
    "en": {
        "somewhere": "our destination",
        "this_flight": "this flight",
        "the_airline": "this flight",
        "in_use": "in use",
        "cruise": "our cruising altitude",
        "flight_level": "flight level {level}",
        "feet": "{feet} feet",
        "about_an_hour": "a little over an hour",
        "minutes": "{minutes} minutes",
        "hours": "{hours} hour{s}",
        "hours_minutes": "{hours} hour{s} and {minutes} minutes",
        "degrees": "{degrees} degrees",
        "pleasant": "pleasant",
        "clock": "{hour} {minute} {part}",
        "morning": "in the morning",
        "afternoon": "in the afternoon",
        "evening": "in the evening",
        "service": "{airline} flight {number}",
        "crew_and": "and",
    },
    "fr": {
        "somewhere": "notre destination",
        "this_flight": "ce vol",
        "the_airline": "notre compagnie",
        "in_use": "en service",
        "cruise": "notre altitude de croisière",
        "flight_level": "niveau de vol {level}",
        "feet": "{feet} pieds",
        "about_an_hour": "un peu plus d'une heure",
        "minutes": "{minutes} minutes",
        "hours": "{hours} heure{s}",
        "hours_minutes": "{hours} heure{s} et {minutes} minutes",
        "degrees": "{degrees} degrés",
        "pleasant": "agréable",
        "clock": "{hour} heures {minute}",
        "service": "ce vol {airline} {number}",
        "crew_and": "et",
    },
    "de": {
        "somewhere": "unserem Zielort",
        "this_flight": "unserem Flug",
        "the_airline": "unserer Fluggesellschaft",
        "in_use": "in Betrieb",
        "cruise": "unsere Reiseflughöhe",
        "flight_level": "Flugfläche {level}",
        "feet": "{feet} Fuß",
        "about_an_hour": "etwas mehr als eine Stunde",
        "minutes": "{minutes} Minuten",
        "hours": "{hours} Stunde{s}",
        "hours_minutes": "{hours} Stunde{s} und {minutes} Minuten",
        "degrees": "{degrees} Grad",
        "pleasant": "angenehm",
        "clock": "{hour} Uhr {minute}",
        "service": "{airline} Flug {number}",
        "crew_and": "und",
    },
    "nl": {
        "somewhere": "onze bestemming",
        "this_flight": "deze vlucht",
        "the_airline": "onze maatschappij",
        "in_use": "in gebruik",
        "cruise": "onze kruishoogte",
        "flight_level": "vliegniveau {level}",
        "feet": "{feet} voet",
        "about_an_hour": "iets meer dan een uur",
        "minutes": "{minutes} minuten",
        "hours": "{hours} uur",
        "hours_minutes": "{hours} uur en {minutes} minuten",
        "degrees": "{degrees} graden",
        "pleasant": "aangenaam",
        "clock": "{hour} uur {minute}",
        "service": "{airline} vlucht {number}",
        "crew_and": "en",
    },
}

# Which languages say a clock on a twelve-hour dial. English does; the rest of
# the crew languages read the twenty-four hour one off the same instrument
# panel as everybody else.
_TWELVE_HOUR: frozenset[str] = frozenset({"en"})

# The plural mark the "hour" templates take. German's is empty because
# "Stunden" is not "Stunde" with an s on it, so the whole word is switched;
# Dutch has none at all, because two hours is "twee uur".
_PLURALS: dict[str, tuple[str, str]] = {
    "en": ("", "s"), "fr": ("", "s"), "de": ("", "n"), "nl": ("", ""),
}


def _manner(line: Line) -> aboard.Manner:
    """How readily whoever says this line stalls. See meridianatc.audio.aboard."""
    if line.path == CABIN_PA:
        if line.who == CAPTAIN:
            return aboard.CAPTAIN_PA
        return aboard.PURSER_PA
    if line.who == GROUND:
        return aboard.RAMP
    return aboard.FLIGHT_DECK


def _say(language: str, key: str, **values) -> str:
    """One built fragment, in the language the crew are speaking."""
    book = _WORDS.get(language) or _WORDS["en"]
    template = book.get(key) or _WORDS["en"][key]
    return template.format(**values) if values else template

def _peak(audio) -> float:
    """How loud what was handed to the player actually is.

    Written into the crew log beside every line, because a waveform of digital
    silence and no waveform at all sound identical and are completely
    different faults. One is a synthesiser that produced nothing; the other is
    a device that played nothing.
    """
    try:
        return float(np.max(np.abs(np.asarray(audio, dtype=np.float32))))
    except Exception:
        return 0.0


def _cabin_names(seed: int, language: str, gender: str = "") -> tuple[str, ...]:
    """The cabin manager's own name, then the crew they name with them.

    From the seed, so the same aeroplane keeps the same cabin across a
    re-fly, and from the language, because a German cabin whose manager is
    called Siobhan is the immersion running backwards.

    Mixed on purpose after the first: a cabin of three people with names from
    one pool reads as a list rather than as a crew.
    """
    book = FIRST_NAMES.get(language) or FIRST_NAMES["en"]
    lead = book.get(gender if gender in ("m", "f") else "f") or book["f"]
    names = [lead[seed % len(lead)]]
    for index in range(CREW_NAMED):
        pool = book["m"] if index % 2 == 0 else book["f"]
        at = (seed >> (4 * (index + 1))) % len(pool)
        # Past anybody already named. Bounded rather than a while: a pool
        # shorter than the crew would otherwise spin here forever.
        for _ in range(len(pool)):
            if pool[at] not in names:
                break
            at = (at + 1) % len(pool)
        names.append(pool[at])
    return tuple(names)


def _join(names, language: str = "en") -> str:
    """Two or three names, said the way somebody would say them."""
    names = [n for n in names if n]
    if not names:
        return ""
    if len(names) == 1:
        return names[0]
    joiner = _say(language, "crew_and")
    return f"{', '.join(names[:-1])} {joiner} {names[-1]}"


def _speaker_for(cue: str) -> str:
    """Who a recorded cue is credited to.

    Read off the written lines for the same cue, so the transcript names the
    person the recording is of rather than a fixed guess. A cue that exists
    only as a recording has no lines to read, and the purser is the right
    default for those: they are all cabin announcements.
    """
    script = SCRIPTS["en"].get(cue)
    if script and script[0]:
        return script[0][0].who
    return PURSER


_SPEAKER_NAMES: dict[str, str] = {
    FIRST_OFFICER: "First officer",
    CAPTAIN: "Captain",
    PURSER: "Cabin manager",
    CABIN: "Cabin crew",
    GROUND: "Ground crew",
}


def _after_dark(hour: float) -> bool:
    """Whether the cabin lights would be dimmed for departure.

    Local clock time at the field, not a sun angle. The cabin crew dim the
    lights for a night departure so that eyes are adjusted if the aeroplane
    has to be got out of in a hurry, and they go by the time of day like
    everybody else.
    """
    return hour >= 19.0 or hour < 7.0


def _stable_number(text: str) -> int:
    """A repeatable number from a string, for casting and for wording."""
    import hashlib

    return int(hashlib.sha1(text.encode("utf-8")).hexdigest()[:8], 16)


def _spoken_name(recording) -> str:
    """What the transcript says about a recording that was played.

    There are no words to show -- it is somebody's audio file -- so it says
    which announcement it was and which pack it came from. Enough to know it
    happened, and enough to find the file when it turns out to be the wrong
    one.
    """
    where = f" · {recording.airline}" if recording.airline else ""
    return f"[{recording.path.stem}{where}]"


_FLIGHT_ID = re.compile(r"^[A-Z]{3}[0-9][A-Z0-9]{0,3}$")


def _airline_code(written: str) -> str:
    """The operator designator a pack folder is named for.

    Fenix takes this from ``icao_airline`` in aircraft.cfg, which only exists
    on a liveried airliner. It is taken from the callsign here instead, so a
    pack works in an aeroplane that has no livery -- and a private
    registration simply has none, and falls through to the default folder.
    """
    text = (written or "").strip().upper()
    # An ICAO flight identification is the designator and up to four
    # characters, the first of them a digit: BEL6VF as well as BAW123.
    # Digits only made Brussels Airlines' BEL6VF nobody's flight, so its crew
    # took the language of the field it left from -- French at Nice -- and
    # then repeated everything in English.
    if _FLIGHT_ID.match(text):
        return text[:3]
    return ""


def _airline_from(callsign, language: str = "en") -> str:
    """What the crew call the airline.

    The callsign already carries it: the radio has to say "Delta twelve
    thirty four" rather than "delta alpha lima", so the telephony name was
    resolved when the callsign was built and there is no second table here
    to fall out of step with the first. A private registration has no
    airline, and the crew say "this flight" rather than inventing a company
    for it.
    """
    if callsign is None:
        return _say(language, "the_airline")
    if getattr(callsign, "is_airline", False):
        name = (getattr(callsign, "telephony", "") or "").strip()
        if name:
            return name
    return _say(language, "the_airline")


def _service(callsign, airline: str, language: str = "en") -> str:
    """The flight as an announcement to the cabin names it.

    One substitution rather than an airline and a number side by side,
    because the two do not compose: a private registration has no flight
    number, and "{airline} flight {flight}" came out of the templates as
    "this flight flight November one seven two Sierra Papa".
    """
    spoken = _flight_number(callsign, language)
    if callsign is not None and getattr(callsign, "is_airline", False):
        return _say(language, "service", airline=airline, number=spoken)
    return _say(language, "this_flight")


def _flight_number(callsign, language: str = "en") -> str:
    """The flight, as an announcement to the cabin says it.

    An airline flight is its number, read the way the radio reads it --
    "twelve thirty four", not "one two three four", because a passenger is
    being told a flight number and not a clearance. A private aeroplane has
    no flight number, so its registration is what it is called.
    """
    if callsign is None:
        return _say(language, "this_flight")
    spoken = (getattr(callsign, "spoken_full", "") or "").strip()
    telephony = (getattr(callsign, "telephony", "") or "").strip()
    if (getattr(callsign, "is_airline", False) and telephony
            and spoken.lower().startswith(telephony.lower())):
        rest = spoken[len(telephony):].strip()
        if rest:
            return rest
    return spoken or _say(language, "this_flight")



def _place(airport, language: str = "en") -> str:
    """Where an airport is, as a person would say it."""
    nowhere = _say(language, "somewhere")
    if airport is None:
        return nowhere
    town = getattr(airport, "municipality", "") or ""
    if town:
        return town
    return getattr(airport, "spoken", "") or getattr(airport, "name", "") or \
        getattr(airport, "ident", nowhere)


def _level(altitude_ft: float, language: str = "en",
           transition: int = 18_000) -> str:
    """A cruising level, as the captain says it to the cabin."""
    feet = round(float(altitude_ft or 0) / 500.0) * 500
    if feet <= 0:
        return _say(language, "cruise")
    # Above the transition altitude the crew are on standard pressure and
    # would say a level; below it, a height. The announcement follows the
    # same rule, because it is the same two people saying it -- and it
    # follows the *region's* transition, because a captain over London
    # telling the cabin "twelve thousand feet" for the level air traffic
    # control just called flight level one two zero is the same aeroplane
    # disagreeing with itself.
    if feet >= (transition or 18_000):
        return _say(language, "flight_level", level=int(feet / 100))
    return _say(language, "feet", feet=_thousands(int(feet), language))


def _thousands(feet: int, language: str) -> str:
    """A height, written out rather than punctuated.

    This goes to a speech synthesiser, and a thousands separator is a comma
    to it, which is a pause. English says the two halves separately -- "twelve
    thousand five hundred" is not one word -- and the languages that spell a
    whole number as one word are spelled by :mod:`meridianatc.atc.numbers`, which
    is the same table the controller reads numbers out of.
    """
    if language != "en":
        try:
            from ..numbers import cardinal

            return cardinal(feet, language)
        except (KeyError, ValueError):
            pass
    thousands, hundreds = divmod(feet, 1000)
    words = f"{thousands} thousand" if thousands else ""
    if hundreds:
        words = f"{words} {hundreds}".strip()
    return words or "zero"


def _duration(session, state, language: str = "en") -> str:
    """Roughly how long the flight is, from the distance still to run."""
    destination = getattr(session, "destination", None)
    if destination is None or not getattr(state, "has_position", False):
        return _say(language, "about_an_hour")
    try:
        from ...navdata.db import haversine_nm

        distance = haversine_nm(state.latitude, state.longitude,
                                destination.lat, destination.lon)
    except Exception:
        return _say(language, "about_an_hour")
    speed = max(120.0, float(state.ground_speed_kt or 420.0))
    minutes = int(round(distance / speed * 60.0))
    if minutes < 45:
        return _say(language, "minutes", minutes=max(10, minutes))
    hours, rest = divmod(minutes, 60)
    rest = int(round(rest / 5.0) * 5)
    if rest >= 60:
        hours, rest = hours + 1, 0
    one, many = _PLURALS.get(language, _PLURALS["en"])
    plural = one if hours == 1 else many
    if not rest:
        return _say(language, "hours", hours=hours, s=plural)
    return _say(language, "hours_minutes", hours=hours, s=plural,
                minutes=rest)


def _clock_now(language: str = "en", hour: float | None = None) -> str:
    """The local time at the far end, as an announcement says it.

    On a twelve-hour dial where the language uses one and a twenty-four hour
    one everywhere else. A German purser saying "3 15 in the afternoon" is
    the same mistake as an English one saying "fifteen fifteen".
    """
    if hour is None:
        now = time.localtime()
        hour = now.tm_hour + now.tm_min / 60.0
    whole = int(hour) % 24
    minute = int(round((hour - int(hour)) * 60.0))
    if minute >= 60:
        whole, minute = (whole + 1) % 24, 0
    if language in _TWELVE_HOUR:
        part = _say(language, "morning" if whole < 12 else (
            "afternoon" if whole < 18 else "evening"))
        return _say(language, "clock", hour=whole % 12 or 12,
                    minute=f"{minute:02d}", part=part)
    return _say(language, "clock", hour=whole,
                minute=f"{minute:02d}", part="")


