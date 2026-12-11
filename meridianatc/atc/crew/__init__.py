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

from ._shared import *  # noqa: F403
from ._shared import (
    _ORIG_BOARDING_BED,
    _PLURALS,
    _TWELVE_HOUR,
    _WORDS,
    _about_how_long,
    _after_dark,
    _airline_code,
    _airline_from,
    _cabin_names,
    _cached_boarding_bed,
    _clock_now,
    _duration,
    _flight_number,
    _join,
    _level,
    _manner,
    _peak,
    _Pending,
    _place,
    _say,
    _service,
    _speaker_for,
    _spoken_name,
    _stable_number,
    _thousands,
    _warm_boarding_bed,
)
from .cabin import CabinMixin
from .callouts import CalloutsMixin
from .checklists import ChecklistsMixin
from .render import RenderMixin


class CrewDirector(CabinMixin, RenderMixin, CalloutsMixin, ChecklistsMixin):
    """The first officer and the cabin, following the flight."""


__all__ = ["CrewDirector", "CrewState", "CAPTAIN_NAMES"]
