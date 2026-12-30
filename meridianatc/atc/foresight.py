"""Looking ahead: what the controller says before the flight needs it.

Every other watch in this package answers the present: a crossing reached,
a base leg flown, a squawk not set. This one answers the near future -- the
flat-frame extrapolation a radar room runs in its head all day:

* **conflict probe.** :func:`~meridianatc.atc.trafficinfo.closest_approach`
  with a four-minute horizon, far outside the 45-second box the safety
  alert watches. A predicted conflict confirmed on a second look gets
  action graded by what the flight is: an IFR flight in a centre's cruise
  gets an early vector -- separation is the centre's job, not an advisory
  -- while a flight on advisories (VFR following, anything on approach or
  departure) only hears the traffic call early instead of late. The
  emergency turn at 45 seconds still belongs to the safety alert; this is
  the tier between it and the routine call.

* **arrival sequencing.** A flight still miles out is told its place in
  the queue -- "number two, follow the Boeing" -- and told again every
  time the number moves. The tower sequences the circuit and the radar
  position sequences the final; between them the pilot used to hear
  nothing until the clearance itself.

* **departure sequencing.** Held at the runway with arrivals on the
  final: "number two, traffic a Cessna, three mile final" -- the reason
  for the wait said once, on the frequency the flight is standing on.

What it never does is stack over an owed readback or repeat itself: one
reply per look, per-contact cooldowns, and every call written to the
arrival log as a ``decision`` row. The whole watch sits behind
``realism.foresight`` -- off, nothing is said that was not said before.
"""

from __future__ import annotations

import logging
import time

from ..logs import decision
from ..navdata.build import haversine_nm
from ..navdata.db import NavDB, Station
from .controller import ControllerBrain, Reply
from .phraseology import _join, language_of
from .session import (
    FlightSession,
    Instruction,
    Phase,
    station_key,
)
from .trafficinfo import closest_approach, relative

log = logging.getLogger(__name__)

# ----------------------------------------------------------------------
# the conflict probe
# ----------------------------------------------------------------------

# How far ahead the flat extrapolation looks. Four minutes is long enough
# to act calmly and short enough that the straight-line answer still means
# something -- beyond it real tracks wander off the prediction anyway.
FORECAST_HORIZON_S = 240.0
# The box a predicted closest approach must fit before it is a conflict:
# outside this nothing needs doing at all.
FORECAST_MISS_NM = 2.5
FORECAST_VERT_FT = 1200.0
# The tighter box that earns an actual instruction on a centre. A looser
# conflict there is watched, not yet fixed -- turning two miles early on a
# prediction is how false vectors are born.
ISSUE_MISS_NM = 1.5
ISSUE_VERT_FT = 900.0
ISSUE_S = 150.0
# A conflict must still be predicted this long later before anything is
# said: one extrapolated frame is a flicker, two in a row is a conflict.
CONFIRM_S = 15.0
# After acting on a contact, leave it alone this long -- whether the
# action was a vector or a call.
ACT_COOLDOWN_S = 300.0
# The turn the early vector makes, off the current track. Thirty degrees
# for minutes is the gentle correction a controller gives before it has
# to be the ninety the safety alert shouts. UNVERIFIED: the figure is
# judgement, not a published minima.
TURN_DEG = 30.0

# ----------------------------------------------------------------------
# sequencing
# ----------------------------------------------------------------------

# Inside this band of the destination the sequence call means something:
# nearer, the clearance itself is next; further, the queue still changes
# too fast to be worth a number.
SEQ_MIN_NM = 8.0
SEQ_MAX_NM = 45.0
# Only arrivals inside this of the field count as the queue.
SEQ_QUEUE_NM = 40.0

# ----------------------------------------------------------------------
# the departure hold
# ----------------------------------------------------------------------

# Arrivals on the final inside this distance make a wait at the hold a
# numbered place in line.
DEP_SEQ_FINAL_NM = 7.0
# "At the hold" means this close to the end of the cleared taxi route,
# or the holding-short phase itself.
DEP_SEQ_HOLD_M = 350.0
DEP_FIELD_RADIUS_NM = 8.0


class ForesightWatch:
    """The controller's forward look, one reply a look.

    Wired like every other watch: the situation loop calls :meth:`look`
    once a pass and transmits whatever comes back. The order inside is the
    order of urgency -- the conflict probe before the sequence calls.
    """

    def __init__(self, brain: ControllerBrain, navdb: NavDB):
        self.brain = brain
        self.navdb = navdb
        # callsign -> [first-predicted-at, acted-at] for the conflict probe.
        self._probe: dict[str, list] = {}

    def look(self, session: FlightSession, station: Station | None, state,
             previous=None, language: str = "en") -> Reply | None:
        if not getattr(self.brain.realism, "foresight", False):
            return None
        if station is None or state is None \
                or not getattr(state, "has_position", False):
            return None
        if not self.brain.staffed(station):
            return None
        pos = station.position
        if pos in ("APP", "DEP", "CTR"):
            if state.on_ground or not session.established_with(station):
                # Radar answers the flights that are talking to it; a
                # target that never called is a blip, not a conversation.
                return None
            return (self._conflict_probe(session, station, state, language)
                    or self._arrival_sequence(session, station, state,
                                              language))
        if pos in ("TWR", "GND") and state.on_ground:
            return self._departure_sequence(session, station, state,
                                            language)
        return None

    # ------------------------------------------------------------------
    # the conflict probe
    # ------------------------------------------------------------------

    def _conflict_probe(self, session, station, state,
                        language: str) -> Reply | None:
        """The predicted conflict, graded by who owns the separation."""
        from .enroute import is_oceanic
        from .final import course_over_ground

        if is_oceanic(station):
            return None
        track = course_over_ground(state)
        if track is None:
            return None
        if session.phase in (Phase.TAKEOFF, Phase.LANDING, Phase.LANDED) \
                or getattr(session, "going_around", False):
            return None
        # On a centre the probe fixes, it does not comment -- but not over
        # an instruction the pilot has not even read back yet.
        can_issue = getattr(session, "ifr", False) \
            and station.position == "CTR" \
            and session.phase in (Phase.ENROUTE, Phase.DESCENT)
        if can_issue and getattr(session, "pending", None) is not None:
            return None
        own_speed = float(getattr(state, "ground_speed_kt", 0.0) or 100.0)
        own_vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        own = (state.latitude, state.longitude,
               float(state.altitude_ft or 0.0), track)
        now = time.monotonic()
        if len(self._probe) > 64:
            self._probe.clear()
        p = self.brain.for_station(station, language)
        session.aircraft.language = language_of(p)

        for contact in self.brain.contacts():
            if contact.on_ground or not contact.written:
                continue
            miss, seconds, vertical = closest_approach(
                own[0], own[1], own[2], track, own_speed,
                contact.latitude, contact.longitude,
                float(contact.altitude_ft or 0.0),
                float(contact.heading or 0.0),
                float(contact.ground_speed_kt or 100.0),
                own_vs_fpm=own_vs,
                vs_fpm=float(getattr(contact, "vertical_rate_fpm", 0.0)
                             or 0.0),
                horizon_s=FORECAST_HORIZON_S)
            box = (0.0 < seconds <= FORECAST_HORIZON_S
                   and miss <= FORECAST_MISS_NM
                   and vertical <= FORECAST_VERT_FT)
            key = contact.written
            seen = self._probe.get(key)
            if not box:
                if seen is not None and not seen[1]:
                    del self._probe[key]
                continue
            if seen is None:
                # First sighting: note it for the cockpit and wait for the
                # next pass to confirm it is still there.
                self._probe[key] = [now, 0.0]
                getattr(session, "crew_notes", []).append(
                    ("heads_up_conflict", {}))
                decision("foresight", event="conflict_seen", contact=key,
                         miss_nm=round(miss, 2), seconds=round(seconds),
                         vertical_ft=round(vertical))
                continue
            if now - seen[0] < CONFIRM_S:
                continue
            if seen[1] and now - seen[1] < ACT_COOLDOWN_S:
                continue
            where = relative(*own, contact.latitude, contact.longitude,
                             float(contact.altitude_ft or 0.0),
                             float(contact.heading or 0.0),
                             own_speed=own_speed,
                             speed=float(contact.ground_speed_kt or 100.0))
            if can_issue:
                if not (miss <= ISSUE_MISS_NM and seconds <= ISSUE_S
                        and vertical <= ISSUE_VERT_FT):
                    # On the centre the loose conflict is watched, not yet
                    # turned for.
                    continue
                direction = ("left" if where.oclock in (1, 2, 3, 4, 5)
                             else "right")
                heading = (track + (-TURN_DEG if direction == "left"
                                    else TURN_DEG)) % 360.0
                heading = round(heading / 5.0) * 5.0
                seen[1] = now
                decision("foresight", event="conflict_turn", contact=key,
                         heading=round(heading), turn=direction,
                         miss_nm=round(miss, 2), seconds=round(seconds))
                text = p.turn_heading(session.aircraft, heading, direction)
                instruction = session.remember(Instruction(
                    "heading", station_key(station), text,
                    {"heading": heading}))
                return Reply(text, station, instruction=instruction)
            # Advisory tier: the traffic call, said early. A pilot who
            # already answered "looking" or "in sight" does not hear it
            # again from us.
            if getattr(session, "traffic_called", {}).get(key) in (
                    "called", "looking", "negative"):
                seen[1] = now
                continue
            seen[1] = now
            decision("foresight", event="conflict_advisory", contact=key,
                     oclock=where.oclock, miles=round(where.distance_nm, 1),
                     miss_nm=round(miss, 2), seconds=round(seconds))
            text = p.traffic_call(
                session.aircraft, oclock=where.oclock,
                distance_nm=where.distance_nm, motion=where.motion,
                heading=float(contact.heading or 0.0),
                traffic=contact.indefinite(language_of(p)),
                relative_ft=where.relative_ft)
            instruction = session.remember(Instruction(
                "traffic", station_key(station), text, {},
                readback_required=False))
            return Reply(text, station, instruction=instruction)
        return None

    # ------------------------------------------------------------------
    # arrivals in line
    # ------------------------------------------------------------------

    def _arrival_sequence(self, session, station, state,
                          language: str) -> Reply | None:
        """"number two, follow the Boeing" -- and again when it moves."""
        from .enroute import is_oceanic

        if is_oceanic(station):
            return None
        destination = getattr(session, "destination", None)
        if destination is None:
            return None
        if session.phase not in (Phase.ENROUTE, Phase.DESCENT,
                                 Phase.APPROACH):
            return None
        to_run = state.distance_to(destination.lat, destination.lon)
        if not (SEQ_MIN_NM <= to_run <= SEQ_MAX_NM):
            return None
        ahead, nearest = self._arrivals_ahead(state, destination)
        advise = getattr(session, "advise_once", None)
        if ahead < 1:
            session.sequence_said = 0
            # Still cruising with the field in range: the descent is the
            # next thing coming, and the cockpit may as well expect it.
            if session.phase is Phase.ENROUTE and advise is not None \
                    and advise("foresight:descent"):
                getattr(session, "crew_notes", []).append(
                    ("heads_up_descent", {}))
            return None
        number = ahead + 1
        # A queue this size holds before it lands: the cockpit may as well
        # know before the hold clearance arrives.
        from . import holds as hold_rules

        if getattr(session, "hold", None) is None \
                and ahead >= hold_rules.sequence_hold_ahead(
                    destination.ident) and advise is not None \
                and advise("foresight:hold_ahead"):
            getattr(session, "crew_notes", []).append(
                ("heads_up_hold", {}))
        if getattr(session, "sequence_said", 0) == number:
            return None
        p = self.brain.for_station(station, language)
        session.aircraft.language = language_of(p)
        desc = self._desc(nearest, language_of(p))
        text = _join(session.aircraft.spoken(True),
                     p.sequence_number(number, desc))
        session.sequence_said = number
        getattr(session, "crew_notes", []).append(
            ("heads_up_sequence", {"number": str(number)}))
        decision("foresight", event="sequence", airport=destination.ident,
                 number=number, ahead=ahead,
                 traffic=getattr(nearest, "written", ""))
        instruction = session.remember(Instruction(
            "traffic", station_key(station), text, {},
            readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _arrivals_ahead(self, state, destination) -> tuple:
        """(how many, the nearest) arrivals nearer the field than us.

        The invented flights answer first -- they are the queue the panel
        shows; the contacts fill in where no traffic is running, the same
        split the arrival watch's own counter makes.
        """
        mine = state.distance_to(destination.lat, destination.lon)
        count = 0
        nearest = None
        nearest_d = 0.0
        traffic = getattr(self.brain, "traffic", None)
        for flight in list(getattr(traffic, "flights", []) or []):
            if (not getattr(flight, "arriving", False)
                    or getattr(flight, "on_ground", True)
                    or getattr(flight, "done", False)
                    or getattr(flight, "stuck", False)
                    or not (getattr(flight, "latitude", 0.0)
                            or getattr(flight, "longitude", 0.0))):
                continue
            theirs = haversine_nm(flight.latitude, flight.longitude,
                                  destination.lat, destination.lon)
            if theirs < mine and theirs <= SEQ_QUEUE_NM:
                count += 1
                if nearest is None or theirs < nearest_d:
                    nearest, nearest_d = flight, theirs
        if count:
            return count, nearest
        for contact in self.brain.contacts():
            if contact.on_ground \
                    or getattr(contact, "vertical_rate_fpm", 0.0) > -300.0:
                continue
            theirs = haversine_nm(contact.latitude, contact.longitude,
                                  destination.lat, destination.lon)
            if theirs < mine and theirs <= SEQ_QUEUE_NM \
                    and contact.altitude_ft \
                    < float(state.altitude_ft or 0.0) + 2000.0:
                count += 1
                if nearest is None or theirs < nearest_d:
                    nearest, nearest_d = contact, theirs
        return count, nearest

    # ------------------------------------------------------------------
    # the departure hold
    # ------------------------------------------------------------------

    def _departure_sequence(self, session, station, state,
                            language: str) -> Reply | None:
        """"number two, traffic a Cessna, three mile final" at the hold."""
        if session.phase not in (Phase.TAXI_OUT, Phase.HOLDING_SHORT):
            return None
        airport = self.navdb.airport(station.ident)
        if airport is None:
            return None
        if state.distance_to(airport.lat, airport.lon) \
                > DEP_FIELD_RADIUS_NM:
            return None
        runway = getattr(session, "departure_runway", "")
        if not runway:
            return None
        near = session.phase is Phase.HOLDING_SHORT
        if not near and getattr(session, "taxi_path", None):
            end = session.taxi_path[-1]
            near = state.distance_to(end[0], end[1]) * 1852.0 \
                <= DEP_SEQ_HOLD_M
        if not near or getattr(session, "cleared_takeoff", False):
            return None
        finals = self.brain.arrivals_on_final(airport, runway,
                                              DEP_SEQ_FINAL_NM)
        if not finals:
            return None
        number = len(finals) + 1
        if not session.advise_once(f"foresight:depseq:{runway}:{number}"):
            return None
        p = self.brain.for_station(station, language)
        session.aircraft.language = language_of(p)
        one = finals[0]
        contact = getattr(one, "contact", one)
        desc = contact.indefinite(language_of(p)) \
            if hasattr(contact, "indefinite") else ""
        traffic = p.traffic_on_final(desc,
                                     float(getattr(one, "distance_nm", 0.0)
                                           or 0.0))
        getattr(session, "crew_notes", []).append(
            ("heads_up_sequence", {"number": str(number)}))
        decision("foresight", event="departure_sequence",
                 airport=airport.ident, runway=runway, number=number,
                 traffic=getattr(contact, "written", ""))
        text = _join(session.aircraft.spoken(True),
                     p.sequence_number(number), traffic)
        instruction = session.remember(Instruction(
            "traffic", station_key(station), text, {},
            readback_required=False))
        return Reply(text, station, instruction=instruction)

    # ------------------------------------------------------------------

    @staticmethod
    def _desc(one, language: str) -> str:
        """"the Boeing" for the sequence call, whatever object it was."""
        if one is None:
            return ""
        describe = getattr(one, "describe", None)
        if describe is not None:
            try:
                return describe(language)
            except Exception:
                return ""
        try:
            from .traffic import article, make_of

            return article(make_of(getattr(one, "type_code", "") or "")
                           or "", language)
        except Exception:
            return ""
