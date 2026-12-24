"""Traffic information: who else is out there, from the pilot's seat.

The phrases for it existed and nothing called them. Flight following
assigned a code and never mentioned another aeroplane again, and the
controller's whole picture of the sky was the traffic this program invents:
a pilot flying with FSLTL, or with the simulator's own traffic, or with the
invented traffic switched off, had a controller blind to everything out of
the window.

So there are three things here.

:class:`Contact` is one aeroplane in the controller's picture, whatever put
it there -- an invented :class:`~meridianatc.atc.traffic.Flight`, or a
:class:`~meridianatc.integrations.simaircraft.Seen` the simulator reported --
with the few things a controller reads off a radar label.
``ControllerBrain.contacts`` builds the picture out of both.

:func:`relative` is where a contact is from the pilot: the clock position off
the pilot's own track, the distance, the height above or below, which way it
is moving across the windscreen, and whether it is still a factor or has
gone behind and is opening.

:class:`TrafficWatch` is what a radar controller giving a VFR flight
advisories does without being asked: a traffic call for anything converging
inside five miles and 1,500 ft, once, and "no factor" once it has passed --
unless the pilot has said they have it in sight. A centre does the same for
an IFR flight in cruise inside five miles and 1,000 ft; it used to say
nothing to one, because the watch was for advisories only.
"""

from __future__ import annotations

import math
import re
import time
from dataclasses import dataclass
from types import SimpleNamespace

from ..logs import decision
from ..navdata.build import bearing_deg, haversine_nm
from .session import Instruction, Phase, station_key

# A traffic call is made for anything converging inside these (FAA JO
# 7110.65 2-1-21 leaves it to judgement; these are the figures commonly
# used for VFR advisories).
CALL_WITHIN_NM = 5.0
CALL_WITHIN_FT = 1500.0

# How long a model pick for the same contact set stands before it is asked
# again: a declined call may not suppress the advisories forever, because
# the contacts it declined are still closing.
_PICK_REASK_S = 30.0
# An IFR flight in a centre's cruise is told about traffic inside five miles
# and a thousand feet: the RVSM level next to its own, which is the only
# traffic a controller separating it would mention.
IFR_CALL_WITHIN_FT = 1000.0

# The safety-alert tier above routine advisories (JO 7110.65 2-1-6): a
# conflict this close, this soon, is no longer pointed out -- the crew is
# told to turn.
ALERT_MISS_NM = 0.6
ALERT_VERT_FT = 600.0
ALERT_TIME_S = 45.0
# One alert per conflict: the same pair is not re-alerted inside a minute.
ALERT_COOLDOWN_S = 60.0
# Low altitude alert (JO 7110.65 2-1-6): this far below the conservative
# terrain floor is a hazard even allowing for the floor's own margin --
# the floor carries terrain clearance inside it, so a small dip under it
# is not yet a check-your-altitude.
LOW_ALT_MARGIN_FT = 500.0
# A departure is below the vectoring floor by definition for its first
# miles. The alert is for the aeroplane that has stopped climbing away,
# not for the normal initial climb the controller just launched.
LOW_ALT_DEPARTURE_GRACE_S = 90.0
LOW_ALT_DEPARTURE_CLIMB_FPM = 300.0
LOW_ALT_DEPARTURE_NM = 10.0
# On a real final the aeroplane is supposed to be low: inside this far of
# a runway's cone the terrain floor does not apply the way it does en
# route, and the alert would cry wolf on every approach.
LOW_ALT_FINAL_NM = 15.0
LOW_ALT_COOLDOWN_S = 120.0
# Past these, a called contact is no longer a factor whatever its geometry.
NO_FACTOR_NM = 6.0
NO_FACTOR_FT = 2000.0


@dataclass(frozen=True)
class Contact:
    """One aeroplane in the controller's picture."""

    written: str
    type_code: str
    latitude: float
    longitude: float
    altitude_ft: float
    heading: float
    ground_speed_kt: float = 0.0
    vertical_rate_fpm: float = 0.0
    on_ground: bool = False
    observed: bool = False          # the simulator's, not ours
    runway: str = ""
    phase: str = ""
    arriving: bool = False
    lahso_runway: str = ""

    def describe(self, language: str = "en") -> str:
        """"the Piper", "le Cessna": by make, as it is pointed out."""
        from .traffic import article, make_of

        return article(make_of(self.type_code), language) or {
            "fr": "le trafic", "es": "el tráfico", "de": "der Verkehr",
            "it": "il traffico", "pt": "o tráfego"}.get(language, "the traffic")

    def indefinite(self, language: str = "en") -> str:
        """"a Piper", for a traffic call, which introduces it."""
        from .traffic import make_of

        make = make_of(self.type_code)
        if not make:
            return ""
        if language == "en":
            return f"{'an' if make[0] in 'AEIOU' else 'a'} {make}"
        articles = {"fr": "un", "es": "un", "de": "eine", "it": "un", "pt": "um"}
        return f"{articles.get(language, '')} {make}".strip()


def from_flight(flight) -> Contact:
    return Contact(
        written=flight.written, type_code=flight.type_code,
        latitude=flight.latitude, longitude=flight.longitude,
        altitude_ft=float(flight.altitude_ft or 0.0),
        heading=float(getattr(flight, "heading", 0.0) or 0.0),
        ground_speed_kt=float(getattr(flight, "ground_speed_kt", 0.0) or 0.0),
        vertical_rate_fpm=float(getattr(flight, "vertical_rate_fpm", 0.0) or 0.0),
        on_ground=bool(getattr(flight, "on_ground", False)),
        observed=bool(getattr(flight, "observed", False)),
        runway=getattr(flight, "runway", "") or "",
        phase=str(getattr(flight, "phase", "") or ""),
        arriving=bool(getattr(flight, "arriving", False)),
        lahso_runway=str(getattr(flight, "lahso_runway", "") or ""))


def from_seen(one) -> Contact:
    # MSFS PLANE HEADING DEGREES TRUE, live ADS-B track, and X-Plane TCAS psi
    # are already true headings. Only convert explicitly magnetic inputs.
    try:
        heading = float(one.heading or 0.0)
        if getattr(one, "heading_is_true", True) is False:
            from ..navdata.magvar import to_true, variation
            heading = to_true(heading, variation(one.latitude, one.longitude))
    except (TypeError, ValueError):
        heading = float(one.heading or 0.0)
    return Contact(
        written=(one.callsign or one.registration or "").strip().upper(),
        type_code=one.type_code, latitude=one.latitude,
        longitude=one.longitude, altitude_ft=float(one.altitude_ft or 0.0),
        heading=heading,
        ground_speed_kt=float(one.ground_speed_kt or 0.0),
        vertical_rate_fpm=float(one.vertical_speed_fpm or 0.0),
        on_ground=bool(one.on_ground), observed=True)


# ----------------------------------------------------------------------
# where it is
# ----------------------------------------------------------------------

@dataclass(frozen=True)
class Relative:
    oclock: int
    distance_nm: float
    relative_ft: int            # its height minus the pilot's, to 100 ft
    motion: str                 # same, opposite, left_to_right, right_to_left
    factor: bool                # converging, or close enough to matter


def _angle(a: float) -> float:
    return ((a + 540.0) % 360.0) - 180.0


def relative(own_lat: float, own_lon: float, own_alt: float, own_track: float,
             lat: float, lon: float, alt: float, heading: float, *,
             own_speed: float = 100.0, speed: float = 100.0) -> Relative:
    """A contact as the pilot sees it."""
    distance = haversine_nm(own_lat, own_lon, lat, lon)
    bearing = bearing_deg(own_lat, own_lon, lat, lon)
    off = (bearing - own_track) % 360.0
    oclock = int(round(off / 30.0)) % 12 or 12
    turn = _angle(heading - own_track)
    if abs(turn) < 30.0:
        motion = "same"
    elif abs(turn) > 150.0:
        motion = "opposite"
    else:
        motion = "left_to_right" if turn > 0 else "right_to_left"
    # Closing or opening: the rate of change of the distance, from the two
    # velocities, in a flat frame centred on the pilot.
    rx = distance * math.sin(math.radians(bearing))
    ry = distance * math.cos(math.radians(bearing))
    vx = speed * math.sin(math.radians(heading)) - own_speed * math.sin(math.radians(own_track))
    vy = speed * math.cos(math.radians(heading)) - own_speed * math.cos(math.radians(own_track))
    opening = rx * vx + ry * vy > 0.0
    height = int(round((alt - own_alt) / 100.0) * 100)
    behind = oclock in (4, 5, 6, 7, 8)
    factor = (distance <= NO_FACTOR_NM and abs(height) <= NO_FACTOR_FT
              and not (opening and (behind or distance > 2.0)))
    return Relative(oclock, distance, height, motion, factor)


def closest_approach(own_lat: float, own_lon: float, own_alt_ft: float,
                     own_track: float, own_speed_kt: float,
                     lat: float, lon: float, alt_ft: float,
                     heading: float, speed_kt: float, *,
                     own_vs_fpm: float = 0.0, vs_fpm: float = 0.0,
                     horizon_s: float = 120.0) -> tuple[float, float, float]:
    """Where two aeroplanes come closest, if both keep flying as they are.

    Returns ``(miss_nm, seconds_to_it, vertical_gap_ft)``: the horizontal
    distance at the closest point of approach, how far ahead that point
    is, and how far apart they are in height when they reach it --
    straight-line extrapolation, the same arithmetic a conflict probe
    uses for the near term. Over the minute or two it is asked to look
    ahead, real tracks change little enough that the flat answer is the
    honest one.

    ``seconds_to_it`` is negative when the closest point is behind them
    (they are already opening), zero when the closest point is now or the
    relative motion is stationary, and positive for a future CPA up to
    ``horizon_s``. In the first two cases the miss and vertical figures are
    the current separations, so a caller can preserve an already-close
    conflict without mistaking an opening pair far apart for one.
    """
    distance = haversine_nm(own_lat, own_lon, lat, lon)
    bearing = bearing_deg(own_lat, own_lon, lat, lon)
    rx = distance * math.sin(math.radians(bearing))
    ry = distance * math.cos(math.radians(bearing))
    # Relative velocity in nautical miles a second: their track minus
    # ours, in the same flat frame as the position.
    vx = (speed_kt * math.sin(math.radians(heading))
          - own_speed_kt * math.sin(math.radians(own_track))) / 3600.0
    vy = (speed_kt * math.cos(math.radians(heading))
          - own_speed_kt * math.cos(math.radians(own_track))) / 3600.0
    speed2 = vx * vx + vy * vy
    if speed2 <= 1e-12:
        # Stationary relative motion: the distance is what it is.
        t = 0.0
    else:
        raw = -(rx * vx + ry * vy) / speed2
        t = raw if raw <= 0.0 else min(horizon_s, raw)
    at = max(0.0, t)
    miss = math.hypot(rx + vx * at, ry + vy * at)
    vertical = abs((alt_ft + vs_fpm * at / 60.0)
                   - (own_alt_ft + own_vs_fpm * at / 60.0))
    return miss, t, vertical


# ----------------------------------------------------------------------
# cautions
# ----------------------------------------------------------------------

# Precipitation in a METAR's present weather, not in the vicinity (VC) and
# not a recent (RE) one. UNVERIFIED as a basis for "runway wet": no runway
# condition report is available, so falling rain or snow at the field is
# taken as the runway being wet.
_PRECIPITATION = re.compile(
    r"[-+]?(?:TS|SH|FZ)?(?:DZ|RA|SN|SG|PL|GR|GS|UP)+")


def runway_wet(weather) -> bool:
    raw = getattr(weather, "raw", "") or ""
    if not raw:
        return False
    body = raw.upper().split(" RMK", 1)[0]
    from ..weather.metar import weather_tokens
    return any(not token.startswith(("VC", "RE"))
               and _PRECIPITATION.fullmatch(token)
               for token in weather_tokens(body))


# What the wake caution names the generating aeroplane as doing (FAA JO
# 7110.65 2-1-20: "CAUTION WAKE TURBULENCE (traffic information)", e.g.
# "heavy Boeing 747 departing runway two seven right").
_WAKE_ROLE: dict[str, dict[str, str]] = {
    "departing": {"en": "departing", "fr": "au décollage", "es": "en despegue",
                  "de": "beim Start", "it": "in decollo", "pt": "em decolagem"},
    "landing": {"en": "on final", "fr": "en finale", "es": "en final",
                "de": "im Endanflug", "it": "in finale", "pt": "em final"},
}


def wake_traffic(type_code: str, role: str = "", language: str = "en") -> str:
    """Who a wake caution names: "heavy Boeing departing".

    JO 7110.65 2-1-20 wants the generating aircraft described in the caution,
    with "heavy" or "super" in the description when it is one -- the same
    words the callsign carries, which is why they stay in English.
    """
    from .traffic import make_of

    make = make_of(type_code)
    if not make:
        return ""
    from .phraseology import wake_suffix

    words = []
    category = wake_suffix(type_code)
    if category:
        words.append(category)
    words.append(make)
    said = _WAKE_ROLE.get(role, {}).get(language, _WAKE_ROLE.get(role, {}).get("en", ""))
    if said:
        words.append(said)
    return " ".join(words)


def caution(p, *, wet: bool = False, wake: bool = False,
            wake_traffic: str = "") -> str:
    """The cautions for a clearance, in the phrasebook's words."""
    parts = []
    if wake:
        parts.append(p.caution_wake(wake_traffic))
    if wet:
        parts.append(p.runway_wet())
    return ", ".join(parts)


def needs_wake_caution(ahead_type: str, own_type: str,
                       light: bool | None = None) -> bool:
    """Who the wake caution goes to.

    A light aircraft behind a jet is the case that matters most (ICAO Doc
    4444 chapter 5 wake turbulence categories; FAA JO 7110.65 2-1-20 for the
    caution), and the same paragraph has it issued to *any* aircraft it may
    affect -- so an airliner hears it behind a heavy or a super as well
    ("caution wake turbulence, heavy Boeing seven seven"), just not behind
    one of its own category.

    ``light`` is the pilot's profile saying whether their own aeroplane is
    not an airliner; None asks the type, which did not know a C25C."""
    from . import speech as sp
    from .phraseology import wake_suffix

    if light is None:
        light = not sp.is_airliner(own_type or "")
    if not ahead_type:
        return False
    if sp.is_airliner(ahead_type) and light:
        return True
    # A bigger category ahead: the same advisory goes to a 737 behind a
    # 777, and to anything at all behind a super.
    rank = {"super": 2, "heavy": 1, "": 0}
    return rank.get(wake_suffix(ahead_type), 0) > rank.get(
        wake_suffix(own_type), 0)


# ----------------------------------------------------------------------
# the watch
# ----------------------------------------------------------------------

class TrafficWatch:
    """Traffic calls for a VFR flight receiving radar advisories, and for
    an IFR flight with a radar centre."""

    def __init__(self, brain, advisor=None):
        self.brain = brain
        # An optional llm.decisions.Decisions. With one, the model picks
        # which of the eligible contacts is called first -- or that none is
        # -- but only among contacts that already qualified for a call.
        # The call itself, and whether one is owed at all, stay here.
        self.advisor = advisor
        # One model pick per eligible set, remembered: ``look`` runs on the
        # situation loop, which may not stall behind a provider timeout.
        self._picks: dict = {}

    def look(self, session, station, state, language: str = "en"):
        from .controller import Reply
        from .final import course_over_ground

        if station is None or station.position not in ("APP", "DEP", "CTR"):
            return None
        if state is None or not state.has_position or state.on_ground:
            return None
        # Safety alerts are not advisory service: approach and departure
        # owe an IFR flight the same avoiding turn a centre does, whether
        # or not routine traffic calls are part of the service.
        pre_track = course_over_ground(state)
        # The picture is built once for the whole look: the safety scan and
        # the routine calls below read the same sky, and nothing moves
        # between them. It is built lazily -- only a radar service with the
        # pilot established has any use for it at all.
        contacts = None
        if (pre_track is not None and session.established_with(station)
                and self.brain.staffed(station)):
            contacts = self.brain.contacts()
            p0 = self.brain.for_station(station, language)
            alert = self._safety_alert(
                session, station, state, pre_track,
                float(getattr(state, "ground_speed_kt", 0.0) or 100.0),
                p0, language, contacts=contacts)
            if alert is not None:
                return alert
            low = self._low_altitude_alert(session, station, state, pre_track,
                                           p0, language)
            if low is not None:
                return low
        within_ft = CALL_WITHIN_FT
        if session.ifr:
            # A centre with radar, and only a centre: departure and approach
            # sequence their IFR traffic, and an HF station over the ocean
            # cannot see any.
            from .enroute import is_oceanic

            if station.position != "CTR" or is_oceanic(station):
                return None
            within_ft = IFR_CALL_WITHIN_FT
        elif not session.flight_following:
            return None
        if not session.established_with(station) or not self.brain.staffed(station):
            return None
        if state is None or not state.has_position or state.on_ground:
            return None
        track = course_over_ground(state)
        if track is None:
            return None
        p = self.brain.for_station(station, language)
        own = (state.latitude, state.longitude, float(state.altitude_ft or 0.0), track)
        own_speed = float(getattr(state, "ground_speed_kt", 0.0) or 100.0)
        called = session.traffic_called
        eligible = []
        if contacts is None:
            contacts = self.brain.contacts()
        for contact in contacts:
            if contact.on_ground or not contact.written:
                continue
            where = relative(*own, contact.latitude, contact.longitude,
                             contact.altitude_ft, contact.heading,
                             own_speed=own_speed,
                             speed=contact.ground_speed_kt or 100.0)
            said = called.get(contact.written, "")
            if said in ("called", "looking", "negative") and not where.factor:
                called[contact.written] = "done"
                decision("traffic", contact=contact.written, said="no_factor")
                return Reply(p.traffic_no_factor(session.aircraft), station)
            if said or not where.factor:
                continue
            if where.distance_nm > CALL_WITHIN_NM or abs(where.relative_ft) > within_ft:
                continue
            eligible.append((where, contact))
        if not eligible:
            return None
        where, contact = self._pick(eligible) or (None, None)
        if where is None:
            return None
        called[contact.written] = "called"
        session.aircraft.language = getattr(p, "language", "en")
        text = p.traffic_call(
            session.aircraft, oclock=where.oclock, distance_nm=where.distance_nm,
            motion=where.motion, heading=contact.heading,
            traffic=contact.indefinite(getattr(p, "language", "en")),
            relative_ft=where.relative_ft)
        decision("traffic", contact=contact.written, said="call",
                 oclock=where.oclock, miles=round(where.distance_nm, 1),
                 relative_ft=where.relative_ft, motion=where.motion,
                 observed=contact.observed)
        instruction = session.remember(Instruction(
            "traffic", station_key(station), text, {}, readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _low_altitude_alert(self, session, station, state, track, p,
                            language):
        """"Low altitude alert, check your altitude immediately" -- the
        other half of JO 7110.65 2-1-6, for an aeroplane seen under the
        terrain floor outside any final it should be low on."""
        from .controller import Reply
        from .vectors import mva_ft

        altitude = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        now = time.monotonic()
        if getattr(session, "phase", None) in (Phase.TAKEOFF, Phase.DEPARTURE):
            since_takeoff = now - float(
                getattr(session, "cleared_takeoff_at", 0.0) or 0.0)
            if 0.0 <= since_takeoff < LOW_ALT_DEPARTURE_GRACE_S:
                return None
            departure = getattr(session, "departure", None)
            if departure is not None and getattr(state, "has_position", False):
                try:
                    distance = haversine_nm(
                        state.latitude, state.longitude,
                        float(getattr(departure, "lat", 0.0) or 0.0),
                        float(getattr(departure, "lon", 0.0) or 0.0))
                except (TypeError, ValueError):
                    distance = None
                climb = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
                if (distance is not None
                        and distance <= LOW_ALT_DEPARTURE_NM
                        and climb >= LOW_ALT_DEPARTURE_CLIMB_FPM):
                    return None
        # The reference the mountain margin is measured against is the
        # field being flown to, the way an MSA is -- zero where the flight
        # has none in hand, which errs on the cautious side.
        reference = 0.0
        for airport in (getattr(session, "destination", None),
                        getattr(session, "departure", None)):
            elev = float(getattr(airport, "elev_ft", 0.0) or 0.0)
            if elev:
                reference = elev
                break
        floor = mva_ft(state.latitude, state.longitude, track, reference)
        if not floor or altitude >= floor - LOW_ALT_MARGIN_FT:
            return None
        # A final the aeroplane is legitimately low on: inside the cone of
        # a runway at the field this frequency works, being low is the
        # approach, not a hazard.
        navdb = getattr(self.brain, "navdb", None)
        if navdb is not None:
            try:
                from .final import final_for
                fields = set()
                for airport in (getattr(session, "destination", None),
                                getattr(session, "departure", None)):
                    ident = getattr(airport, "ident", airport)
                    if isinstance(ident, str) and ident:
                        fields.add(ident)
                seen = SimpleNamespace(latitude=state.latitude,
                                       longitude=state.longitude,
                                       track_true=track, heading_true=track)
                for ident in fields:
                    for rw in navdb.runways(ident) or []:
                        for end in (getattr(rw, "le_ident", ""),
                                    getattr(rw, "he_ident", "")):
                            if not end:
                                continue
                            final = final_for(navdb, ident, end)
                            if final is not None and final.in_cone(
                                    seen, LOW_ALT_FINAL_NM, aligned=False):
                                return None
            except Exception:
                pass
        alerted = getattr(self, "_low_alerted_at", 0.0)
        if now - alerted < LOW_ALT_COOLDOWN_S:
            return None
        self._low_alerted_at = now
        mva = int(math.ceil(floor / 100.0) * 100.0)
        words = (f"low altitude alert, check your altitude immediately, "
                 f"the minimum vectoring altitude in your area is "
                 f"{p.alt(mva)}" if getattr(p, "dialect", "") == "faa"
                 else "low altitude alert, check your altitude immediately")
        text = f"{session.aircraft.spoken(True)}, {words}."
        decision("low_altitude_alert", altitude_ft=round(altitude),
                 floor_ft=round(floor))
        instruction = session.remember(Instruction(
            "low_altitude_alert", station_key(station), text, {},
            readback_required=False))
        session.aircraft.language = getattr(p, "language", "en")
        return Reply(text, station, instruction=instruction)

    def _safety_alert(self, session, station, state, track, own_speed,
                      p, language, contacts=None):
        """The collision the controller cannot wait on: a contact whose
        extrapolated closest approach is inside the alert box, answered
        with the avoiding turn rather than a traffic call."""
        from .controller import Reply

        now = time.monotonic()
        alerted = getattr(self, "_alerted", None)
        if alerted is None:
            alerted = self._alerted = {}
        own_vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        if contacts is None:
            contacts = self.brain.contacts()
        for contact in contacts:
            if contact.on_ground or not contact.written:
                continue
            if now - alerted.get(contact.written, 0.0) < ALERT_COOLDOWN_S:
                continue
            miss, seconds, vertical = closest_approach(
                state.latitude, state.longitude,
                float(state.altitude_ft or 0.0), track, own_speed,
                contact.latitude, contact.longitude,
                float(contact.altitude_ft or 0.0),
                float(contact.heading or 0.0),
                float(contact.ground_speed_kt or 100.0),
                own_vs_fpm=own_vs,
                vs_fpm=float(getattr(contact, "vertical_rate_fpm", 0.0) or 0.0),
                horizon_s=ALERT_TIME_S)
            if not (0.0 < seconds <= ALERT_TIME_S
                    and miss <= ALERT_MISS_NM
                    and vertical <= ALERT_VERT_FT):
                continue
            where = relative(state.latitude, state.longitude,
                             float(state.altitude_ft or 0.0), track,
                             contact.latitude, contact.longitude,
                             float(contact.altitude_ft or 0.0),
                             float(contact.heading or 0.0),
                             own_speed=own_speed,
                             speed=float(contact.ground_speed_kt or 100.0))
            # Away from the traffic: a contact on the right is avoided to
            # the left, and a head-on one always to the right -- the same
            # instinct the rules of the air teach.
            direction = "left" if where.oclock in (1, 2, 3, 4, 5) else "right"
            heading = (track + (-90.0 if direction == "left" else 90.0)) % 360.0
            alerted[contact.written] = now
            text = p.traffic_alert(session.aircraft, where.oclock,
                                   where.distance_nm, direction, heading)
            decision("traffic_alert", contact=contact.written,
                     miss_nm=round(miss, 2), seconds=round(seconds),
                     vertical_ft=round(vertical), turn=direction)
            instruction = session.remember(Instruction(
                "traffic_alert", station_key(station), text, {},
                readback_required=False))
            session.aircraft.language = getattr(p, "language", "en")
            return Reply(text, station, instruction=instruction)
        return None

    def _pick(self, eligible):
        """Which eligible contact gets the call: the closest, or the one the
        advisor names.

        The model only ever chooses among contacts that already qualified,
        and the wording comes from the phrasebook either way -- the pick is
        ordering, never whether a call may exist. ``-1`` from the advisor
        declines the call this pass.
        """
        # A canonical order -- distance, then callsign -- so the same set
        # always presents the same option list and a cached pick cannot
        # silently point at a different contact.
        eligible = sorted(
            eligible, key=lambda wc: (wc[0].distance_nm, wc[1].written))
        closest = 0
        if self.advisor is None or len(eligible) < 2:
            return eligible[closest]
        options = []
        for where, contact in eligible:
            options.append(
                f"{contact.written}: {where.oclock} o'clock, "
                f"{where.distance_nm:.1f} miles, "
                f"{abs(where.relative_ft)} feet "
                f"{'above' if where.relative_ft > 0 else 'below'}, "
                f"moving {where.motion.replace('_', ' ')}")
        signature = tuple(c.written for _w, c in eligible)
        entry = self._picks.get(signature)
        if entry is not None and time.monotonic() - entry[1] < _PICK_REASK_S:
            picked = entry[0]
        else:
            # The situation loop polls telemetry, cautions and the autopilot;
            # the model gets a second to advise, never a provider timeout.
            picked = self.advisor.pick(
                "traffic_call",
                "Several contacts qualify for a traffic advisory to this "
                "flight. Which is most worth calling out first?",
                options, allow_none=True, default=closest, wait_s=1.0)
            if len(self._picks) > 64:
                self._picks.clear()
            self._picks[signature] = (picked, time.monotonic())
        if picked == -1:
            decision("traffic", said="none", advisor="model")
            return None
        if picked is not None:
            where, contact = eligible[picked]
            decision("traffic", contact=contact.written, said="advisor_pick",
                     miles=round(where.distance_nm, 1))
            return where, contact
        return eligible[closest]


__all__ = ["Contact", "Relative", "TrafficWatch", "caution",
           "closest_approach", "from_flight", "from_seen",
           "needs_wake_caution", "relative", "runway_wet"]
