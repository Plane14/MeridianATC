from __future__ import annotations

from ...navdata.channels import carrier_khz, same_channel
from ._shared import (
    AutonomousPhase,
    Phase,
    log,
    station_key,
    time,
)

# The positions a handoff may move COM1 to while the aeroplane is on the
# ground: the surface progression, and nothing else. "Contact departure"
# is flown before it is dialled -- a radar handoff that arrives on the
# stand is armed for liftoff, not obeyed from it, and a handoff to another
# field's surface positions is nonsense on the stand either way.
_GROUND_HANDOFF_POSITIONS = frozenset({"DEL", "GND", "TWR", "RMP"})

# The positions that can own COM1 on the ground, per phase, best first.
# The position the phase is worked through leads; the broadcast channels
# are appended by ``_ground_station`` itself, not listed here.
_PHASE_POSITIONS = {
    AutonomousPhase.PREFLIGHT: ("DEL", "GND", "TWR"),
    AutonomousPhase.REQUEST_CLEARANCE: ("DEL", "GND", "TWR"),
    AutonomousPhase.PUSHBACK: ("GND", "RMP", "TWR"),
    AutonomousPhase.TAXI_OUT: ("GND", "TWR"),
    AutonomousPhase.HOLDING_SHORT: ("TWR",),
    AutonomousPhase.LINE_UP: ("TWR",),
    AutonomousPhase.TAKEOFF: ("TWR",),
    AutonomousPhase.TAXI_IN: ("GND", "TWR"),
    AutonomousPhase.PARKED: ("GND", "TWR"),
}

# Where the announcements go at a field with nobody worked: the traffic
# channel, then an information frequency (an open AFIS is somebody to
# talk to -- ``staffed`` says which -- and a closed one is still the
# field's published channel).
_BROADCAST_POSITIONS = ("CTAF", "INFO")

# The calls that volunteer something rather than answer something, held
# while COM1 is mid-retune: a request made on the frequency being left
# is one nobody was asked to hear. A readback is the opposite -- it is
# owed on the frequency it is leaving, before the switch -- and a
# go-around or a "runway vacated" cannot wait for a dial to settle.
_VOLUNTEERED = frozenset({
    "clearance", "vfr", "taxi", "cross_runway", "ready", "pushback",
    "check_in", "weather_deviation", "clear_of_weather", "downwind",
    "base", "final", "step_climb", "frequency_change", "cancel_ifr",
})

# Seconds of quiet on the frequency before the first officer keys in. A
# transmission that leaves on the same breath the other station lets go
# is a machine waiting on the unkey, not a crew that was listening -- the
# same beat the cabin's own answers leave (crew.ANSWER_DELAY_S).
UNKEY_BEAT_S = 1.2

# How long a crew waits before asking "ready for departure" again. The
# tower has the flight on its list the moment the first call lands, and
# the answer -- "standby", "hold position", the clearance itself -- is
# what comes back, not a second ask. A minute and a half is the interval
# a patient crew leaves before reminding the tower it is still there.
READY_REASK_S = 90.0

# The calls keyed on top of that beat rather than behind it: a go-around
# is what the tower is already listening for, and a call that urgent is
# late exactly the length of the pause a slower one would leave. The
# rejected takeoff's "stopping" is the same kind of word.
_CANNOT_WAIT = frozenset({"going_around", "stopping", "deviating_weather"})


class RadiosMixin:
    # -- the radios ---------------------------------------------------------

    def _comms_ready(self) -> bool:
        """Whether COM1 is settled on the frequency it should be on --
        the FO holds an ask across a retune the way a pilot does, and
        only volunteers calls once the dial shows the right number.
        With the radios unmanaged there is nothing the hold defers to.
        """
        return not getattr(self, "_manage_radio", False) \
            or getattr(self, "_comms_settled", True)

    def _fo_say(self, kind: str) -> bool:
        """One transmission by the first officer, through the same speech
        and the same parsing as the pilot's. False where the call was not
        made -- nothing to say, or nobody to say it on, a volunteered
        call the frequency change is not ready for, or a frequency that
        has not been quiet for the beat a crew leaves before keying."""
        self._fo_say_why = ""
        if kind in _VOLUNTEERED and not self._comms_ready():
            self._fo_say_why = "comms not ready"
            return False
        if kind not in _CANNOT_WAIT and not self._unkeyed():
            self._fo_say_why = "frequency busy"
            return False
        crew = getattr(self, "crew", None)
        if crew is None or getattr(crew, "radio_call", None) is None \
                or getattr(crew, "transmit", None) is None:
            self._fo_say_why = "no radio"
            return False
        try:
            text, why = self.crew.radio_call(kind)
        except Exception:
            log.debug("the first officer's %s call failed", kind,
                      exc_info=True)
            self._fo_say_why = "call failed"
            return False
        if not text:
            log.debug("first officer %s call not made: %s", kind, why)
            self._fo_say_why = why or "nothing to say"
            return False
        try:
            self.crew.transmit(text)
        except Exception:
            if not getattr(self, "_transmit_warned", False):
                self._transmit_warned = True
                log.warning("the first officer's radio call failed",
                            exc_info=True)
            self._fo_say_why = "transmit failed"
            return False
        self.state.last_radio_at = time.monotonic()
        # Which station this call went to: the re-ask clocks the asks
        # are held on belong to it, not to whichever frequency was in
        # the radio before it.
        self._call_on = station_key(
            getattr(getattr(self, "session", None), "current_station", None))
        return True

    def _radio_quiet(self) -> bool:
        try:
            busy_for_fo = getattr(self.crew, "fo_radio_busy", None) \
                or getattr(self.crew, "radio_busy", None)
            busy = bool(busy_for_fo and busy_for_fo())
        except Exception:
            log.debug("could not tell whether the frequency is busy",
                      exc_info=True)
            return True
        if busy:
            # Remembered on the way through, so the unkey beat measures
            # the quiet from when the frequency actually let go.
            self._last_busy_at = time.monotonic()
        return not busy

    def _unkeyed(self) -> bool:
        """Whether the frequency has been quiet for the beat a crew
        leaves before keying. Nobody transmits on the same breath the
        last voice lets go on; a call that does is a machine that was
        waiting on the edge of it, and it reads exactly that."""
        return (time.monotonic() - getattr(self, "_last_busy_at", float("-inf"))
                >= UNKEY_BEAT_S)

    def _manage_comms(self, state, now: float) -> None:
        """Work the radios the way the first officer flying would.

        On the ground COM1 belongs to the surface progression -- the
        delivery, ramp, ground and tower positions the phase is worked
        through, each staffed position ahead of a printed one nobody is
        on, and the field's broadcast channel where nobody is worked at
        all. A controller's handoff outranks that default while it is
        still to the surface; a handoff to a radar position is armed on
        the ground and obeyed once the wheels are up, which is how it
        is flown for real. In the air the frequency is the handoff's to
        move and nobody else's.

        The squawk and the altimeter are dialled to the figures the
        controller gave. A readback owed goes out before anything
        volunteered, nothing is keyed while the frequency is busy or
        while a retune is still settling, and nothing at all while the
        radio has no power.
        """
        if not self._manage_radio:
            return
        sim = self.sim
        session = self.session
        if sim is None or not getattr(sim, "connected", False) \
                or session is None:
            return
        if self.state.phase in (AutonomousPhase.INIT,
                                AutonomousPhase.COMPLETE,
                                AutonomousPhase.ERROR):
            return
        from ..radio_power import decide

        powered, _why = decide(state)
        if not powered or not self._radio_quiet():
            return

        # The dials are worked whatever else the frequency is doing: they
        # are knob-turns, not transmissions.
        self._dial_radios(state, now)

        # A readback owed goes before anything the FO would volunteer --
        # a controller who has spoken is answered first.
        pending = getattr(session, "pending", None)
        if pending is not None and pending.readback_required \
                and not pending.read_back:
            if now - self.state.last_radio_at >= 4.0:
                self._fo_say("readback")
            return

        # Who owns COM1, and whether it is already showing the number --
        # a retune still settling is a frequency not to talk on, and the
        # flag is what the phase's own asks (the clearance, the pushback)
        # defer to as well.
        handed = getattr(session, "handoff_pending", None)
        handed = self._handoff_claim(session, handed)
        self._comms_settled = self._work_the_frequency(
            state, session, handed, now)
        dialled_at = float(getattr(self, "_com_dialled_at", 0.0) or 0.0)
        if not self._comms_settled \
                and dialled_at > 0.0 and now - dialled_at > 30.0:
            # A radio that never confirms the dial still carried the
            # write -- keyed anyway after half a minute, or a model
            # that ignores COM writes wedges every call it owns.
            self._comms_settled = True
        if not self._comms_settled:
            return

        # Answered before anything volunteered: "verify altitude" and
        # "say your intentions" are spoken to, and a call made to the
        # aeroplane is one the crew answers.
        self._answer_the_queries(state, session, now)

        # On a broadcast frequency the circuit legs are the calls the
        # traffic is sequenced by -- run before the asks.
        self._work_the_circuit(state, session, now)
        self._work_the_calls(state, session, now)
        self._check_in_once(state, session, now)

    def _answer_the_queries(self, state, session, now: float) -> None:
        """Answer the calls a watch put on the frequency to this
        aeroplane: the deviation watch's "verify altitude/heading/speed",
        and the "say your intentions" its patience ends in. Neither is a
        clearance, so nothing of them is in ``pending`` -- the watch
        stamps the session instead, and this is the ear that hears the
        stamp. A query is answered once, with a report; a fresh call of
        the same kind (a newer stamp) is a fresh question and gets a
        fresh answer.
        """
        if getattr(state, "on_ground", False):
            return
        if now - self.state.last_radio_at < 4.0:
            return
        kind = getattr(session, "deviation_query", "") or ""
        query_at = getattr(session, "deviation_query_at", 0.0) or 0.0
        if kind and query_at \
                and query_at != getattr(self, "_query_answered_at", -1.0):
            said = self._fo_say(f"verify_{kind}")
            if said or now - query_at >= 30.0:
                # Answered, or nobody heard the answer trying to leave
                # for half a minute -- either way the stamp is spent;
                # the watch's next call of the kind writes a new one.
                session.deviation_query = ""
                self._query_answered_at = query_at
            return
        offered = getattr(session, "assistance_offered", None)
        if offered is not None and offered("flight"):
            offered_at = getattr(session, "assist_offered_at", 0.0) or 0.0
            if offered_at != getattr(self, "_intentions_answered_at",
                                     -1.0):
                if self._fo_say("intentions"):
                    self._intentions_answered_at = offered_at
                    session.answer_assistance()
                elif now - offered_at >= 30.0:
                    self._intentions_answered_at = offered_at

    # -- who owns COM1 -------------------------------------------------------

    def _work_the_frequency(self, state, session, handed, now: float) -> bool:
        """Settle COM1 on the station that should have it.

        True when the dial shows the frequency it should -- the asks and
        the check-in are safe to make. False while a retune is owed: the
        FO does not talk across a frequency change it is still making,
        and a ``set_com`` the sim has not landed yet is one of those.

        On the ground a handoff owns the dial only while it points at a
        surface position at this field -- "contact ground" is obeyed
        from the stand; "contact departure" is armed for the air. The
        phase's own position is the answer otherwise, which is what
        keeps a stray radar handoff from leaving COM1 on approach while
        the flight is asking delivery for its clearance.
        """
        if state.on_ground:
            if self._ground_handoff(state, session, handed, now):
                return self._on_channel(state, handed.mhz)
            return self._tune_for_phase(state, session, now)
        cancel_ifr_first = self._ifr_visual_cancellation_needed(state, session)
        broadcast = self._destination_broadcast(state, session)
        if broadcast is not None and not cancel_ifr_first:
            self._choose_broadcast_runway(state, session)
            self._dial_com1(state, float(broadcast.mhz), now, 6.0,
                            getattr(broadcast, "callsign", ""))
            return self._on_channel(state, broadcast.mhz)
        if handed is not None and getattr(handed, "mhz", 0.0):
            self._dial_com1(state, float(handed.mhz), now, 6.0,
                            getattr(handed, "callsign", ""))
            return self._on_channel(state, handed.mhz)
        if cancel_ifr_first:
            # Remain with the radar position until the cancellation has
            # been accepted; the destination broadcast channel is tuned only
            # after the flight is no longer operating under IFR.
            return True
        controlled = self._destination_controlled(state, session)
        if controlled is not None:
            self._dial_com1(state, float(controlled.mhz), now, 6.0,
                            getattr(controlled, "callsign", ""))
            return self._on_channel(state, controlled.mhz)
        released = self._frequency_change_claim(state, session)
        if released is not None:
            self._dial_com1(state, float(released.mhz), now, 6.0,
                            getattr(released, "callsign", ""))
            return self._on_channel(state, released.mhz)
        # In the air with nobody sending the flight anywhere, COM1 is
        # where the last handoff left it -- there is nothing to settle.
        return True

    def _destination_has_terminal_control(self, session) -> bool:
        """Whether the destination publishes approach or tower control."""
        destination = getattr(session, "destination", None)
        if destination is None or not getattr(destination, "ident", ""):
            return False
        try:
            rows = list(self.navdb.stations(destination.ident) or ())
        except Exception:
            return False
        return any(getattr(station, "position", "") in ("APP", "TWR")
                   and getattr(station, "mhz", 0.0)
                   for station in rows)

    def _close_to_destination(self, state, session) -> bool:
        """Close enough that the arrival frequency decision belongs to the dest."""
        if self.state.phase in (AutonomousPhase.APPROACH,
                                AutonomousPhase.LANDING):
            return True
        try:
            distance = self._distance_to_destination_nm(state)
        except Exception:
            distance = None
        return distance is not None and distance <= 20.0

    def _ifr_visual_cancellation_needed(self, state, session) -> bool:
        """Whether the IFR arrival must cancel before a non-controlled field.

        The validation air is visual meteorological conditions. Where the
        destination has no approach or tower position at all, keeping an IFR
        flight on a radar frequency until it is underneath an invented
        procedure clearance is not a lawful completion of the flight; the
        crew cancels IFR in VMC and continues visually, as pilots do where
        no useful instrument procedure or controlled-arrival service exists.
        """
        if getattr(state, "on_ground", True) \
                or not getattr(session, "ifr", False):
            return False
        if self.state.phase not in (AutonomousPhase.CRUISE,
                                    AutonomousPhase.DESCENT,
                                    AutonomousPhase.APPROACH,
                                    AutonomousPhase.LANDING):
            return False
        if getattr(session, "destination", None) is None:
            return False
        return self._close_to_destination(state, session) \
            and not self._destination_has_terminal_control(session)

    def _destination_controlled(self, state, session):
        """The destination's approach or tower frequency once a controlled
        arrival is close.

        A VFR flight is not handed safely down the airway the way an IFR
        one is: departing a non-towered field it can still be sitting on
        the departure CTAF five miles from a controlled destination. A
        real crew calls the destination approach or tower before entering
        its airspace; nobody on that frequency is how the PA28 reached
        the Mulhouse flare without a landing clearance. The handoff claim
        still outranks this default wherever one exists.
        """
        if self.state.phase not in (AutonomousPhase.DESCENT,
                                    AutonomousPhase.APPROACH,
                                    AutonomousPhase.LANDING):
            return None
        destination = getattr(session, "destination", None)
        if destination is None or not getattr(destination, "ident", ""):
            return None
        close = self.state.phase in (AutonomousPhase.APPROACH,
                                     AutonomousPhase.LANDING)
        if not close:
            try:
                distance = self._distance_to_destination_nm(state)
            except Exception:
                distance = None
            close = distance is not None and distance <= 20.0
        if not close:
            return None
        try:
            rows = list(self.navdb.stations(destination.ident) or ())
        except Exception:
            return None
        staffed = getattr(getattr(self, "brain", None), "staffed", None)
        try:
            active = float(getattr(state, "com1_active", 0.0) or 0.0)
        except (TypeError, ValueError):
            active = 0.0
        controlled_rows = [station for station in rows
                           if getattr(station, "position", "") in ("APP", "TWR")
                           and getattr(station, "mhz", 0.0)]
        if active and any(same_channel(active, float(station.mhz))
                          for station in controlled_rows):
            # A handoff already flown is not revised backwards because a
            # newer clearance replaced the handoff as the session's latest
            # instruction. The PA28 was correctly sent to Mulhouse Tower,
            # then this default retuned it to Approach and stole the tower
            # frequency the landing clearance was due on.
            return None
        for position in ("APP", "TWR"):
            candidates = [station for station in rows
                          if getattr(station, "position", "") == position
                          and getattr(station, "mhz", 0.0)]
            if not candidates:
                continue
            if staffed is None:
                return candidates[0]
            for station in candidates:
                try:
                    if staffed(station):
                        return station
                except Exception:
                    continue
        return None

    def _destination_broadcast(self, state, session):
        """The destination's traffic frequency once the arrival is close.

        Nobody hands an arrival off to an uncontrolled field: the radar or
        FIS frequency simply has no further handoff to give. A crew leaves
        it for the field's channel before the circuit, chooses the runway
        itself there, and self-announces. Doing nothing left the no-sim
        EBSH--EBSP leg on Saint Hubert Information forever, still flying
        the departure field's runway 14 at a destination that has only
        05/23.
        """
        if self.state.phase not in (AutonomousPhase.DESCENT,
                                    AutonomousPhase.APPROACH,
                                    AutonomousPhase.LANDING):
            return None
        destination = getattr(session, "destination", None)
        if destination is None or not getattr(destination, "ident", ""):
            return None
        close = self.state.phase in (AutonomousPhase.APPROACH,
                                     AutonomousPhase.LANDING)
        if not close:
            try:
                distance = self._distance_to_destination_nm(state)
            except Exception:
                distance = None
            close = distance is not None and distance <= 20.0
        if not close:
            return None
        try:
            rows = list(self.navdb.stations(destination.ident) or ())
        except Exception:
            return None
        staffed = getattr(getattr(self, "brain", None), "staffed", None)
        for station in rows:
            if getattr(station, "position", "") != "TWR":
                continue
            try:
                towered = staffed(station) if staffed is not None else True
            except Exception:
                towered = True
            if towered:
                return None
        for position in ("CTAF", "INFO", "UNICOM", "AFIS", "RDO"):
            for station in rows:
                if getattr(station, "position", "") == position \
                        and getattr(station, "mhz", 0.0):
                    return station
        return None

    def _choose_broadcast_runway(self, state, session) -> None:
        """Pick the landing runway a pilot picks at a non-towered field.

        A valid assignment already made stands. A stale departure runway
        or an empty one does not: the wind runway is chosen from the
        destination's own rows, with the longest strip as the calm/unknown
        fallback rather than the invented ``01`` the controller helper
        returns when it has no weather at all.
        """
        destination = getattr(session, "destination", None)
        if destination is None:
            return
        from ...navdata.db import normalize_runway
        try:
            rows = list(self.navdb.runways(destination.ident) or ())
        except Exception:
            rows = []
        valid = {normalize_runway(getattr(row, "le_ident", "") or "")
                 for row in rows}
        valid.update(normalize_runway(getattr(row, "he_ident", "") or "")
                     for row in rows)
        valid.discard("")
        current = normalize_runway(
            getattr(session, "arrival_runway", "") or "")
        if current in valid:
            return
        weather = self._field_weather(destination)
        picked = ""
        chooser = getattr(getattr(self, "brain", None), "_arrival_runway", None)
        if chooser is not None:
            try:
                picked = normalize_runway(
                    chooser(destination, weather, allow_ai=False) or "")
            except Exception:
                picked = ""
        if picked not in valid and rows:
            longest = max(rows, key=lambda row: row.length_ft or 0.0)
            picked = normalize_runway(getattr(longest, "le_ident", "") or "")
        if picked:
            session.arrival_runway = picked
            self._emit("info",
                       f"Uncontrolled arrival: runway {picked} selected",
                       "autonomous.arrival.broadcast_runway")

    def _radar_release_key(self, session):
        destination = getattr(session, "destination", None)
        ident = getattr(destination, "ident", "") or ""
        leg = int(getattr(self.state, "chain_flight_index", 0) or 0)
        return (ident, leg)

    def _radar_release_done(self, session) -> bool:
        """Whether this leg's VFR radar-service release was already accepted."""
        return getattr(self, "_radar_release_done_key", None) \
            == self._radar_release_key(session)

    def _frequency_change_claim(self, state, session):
        """The useful frequency a bare "frequency change approved" releases to.

        That transmission carries no target, so ``handoff_pending`` is rightly
        empty; it is a release, not a handoff. It still cannot mean "stay on
        the frequency you were just released from". Pick the station a crew
        would call next: nearby terminal radar first, then the enroute sector,
        then the nearest usable information/traffic channel.

        The choice is latched. Recomputing it after every retune makes the
        old frequency eligible again, which oscillates COM1 between the
        release frequency and the newly chosen one forever.
        """
        last = getattr(session, "last_instruction", None)
        if getattr(last, "kind", "") != "frequency_change":
            return None
        key = (getattr(last, "station_key", ""), getattr(last, "text", ""),
               round(float(getattr(last, "issued_at", 0.0) or 0.0), 3))
        cached = getattr(self, "_frequency_change_choice", None)
        if cached is not None and cached[0] == key:
            return cached[1]
        target = self._released_frequency_target(state)
        self._frequency_change_choice = (key, target)
        self._radar_release_done_key = self._radar_release_key(session)
        return target

    def _released_frequency_target(self, state):
        try:
            active = float(getattr(state, "com1_active", 0.0) or 0.0)
        except (TypeError, ValueError):
            active = 0.0

        def usable(station) -> bool:
            try:
                mhz = float(getattr(station, "mhz", 0.0) or 0.0)
            except (TypeError, ValueError):
                return False
            return bool(mhz) and not (active and same_channel(active, mhz))

        staffed = getattr(getattr(self, "brain", None), "staffed", None)

        def open_station(station) -> bool:
            if staffed is None:
                return True
            try:
                return bool(staffed(station))
            except Exception:
                return False

        try:
            lat = float(getattr(state, "latitude", 0.0) or 0.0)
            lon = float(getattr(state, "longitude", 0.0) or 0.0)
        except (TypeError, ValueError):
            return None
        if not lat and not lon:
            return None
        try:
            nearby = list(self.navdb.nearest_airports(
                lat, lon, limit=12, max_nm=80.0) or ())
        except Exception:
            nearby = []

        def station_rows(ident):
            try:
                return list(self.navdb.stations(ident) or ())
            except Exception:
                return []

        # Terminal radar is the next owner of a departure/low arrival when a
        # nearby field publishes one. A centre is correct enroute, but calling
        # it straight off the tower frequency skips the departure position a
        # crew would be given in the terminal area.
        terminal = None
        for airport, distance in nearby:
            for station in station_rows(getattr(airport, "ident", "")):
                if getattr(station, "position", "") not in ("APP", "DEP") \
                        or not usable(station) or not open_station(station):
                    continue
                if terminal is None or distance < terminal[0]:
                    terminal = (distance, station)
        if terminal is not None:
            return terminal[1]
        try:
            altitude = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        except (TypeError, ValueError):
            altitude = 0.0
        try:
            centre = self.navdb.center_station(lat, lon, altitude)
        except Exception:
            centre = None
        if centre is not None and usable(centre):
            return centre
        for position in ("INFO", "AFIS", "CTAF", "UNICOM", "RDO"):
            for airport, _distance in nearby:
                for station in station_rows(getattr(airport, "ident", "")):
                    if getattr(station, "position", "") == position \
                            and usable(station):
                        return station
        return None

    def _handoff_claim(self, session, handed):
        """The station the last handoff sends the flight to.

        ``handoff_pending`` is the claim normally. Where that marker has
        already been discharged but the read-back handoff is still the
        latest instruction, its frequency is still the frequency the crew
        was sent to: rebuilding the claim keeps COM1 moving instead of
        leaving the flight reading the same handoff back on the old
        frequency forever.
        """
        if handed is not None and getattr(handed, "mhz", 0.0):
            return handed
        last = getattr(session, "last_instruction", None)
        if getattr(last, "kind", "") != "handoff":
            return None
        pending = getattr(session, "pending", None)
        if pending is last and getattr(pending, "readback_required", False)                 and not getattr(pending, "read_back", False):
            return None
        try:
            mhz = float((getattr(last, "values", None) or {}).get(
                "frequency", 0.0) or 0.0)
        except (TypeError, ValueError):
            return None
        if not mhz:
            return None
        airport = self._field_under(session)
        if airport is not None:
            try:
                rows = self.navdb.stations(airport.ident) or ()
            except Exception:
                rows = ()
            for station in rows:
                try:
                    if abs(float(getattr(station, "mhz", 0.0) or 0.0) - mhz)                             <= 0.004:
                        return station
                except (TypeError, ValueError):
                    continue
        from types import SimpleNamespace
        return SimpleNamespace(mhz=mhz, position="", ident="", callsign="")

    def _ground_handoff(self, state, session, handed, now: float) -> bool:
        """Whether the pending handoff owns COM1 on the ground.

        Only a surface position at the field the aeroplane is standing
        at. A handoff to a radar position -- however it got written onto
        the session, an early "contact departure" or a nudge meant for
        an aeroplane that was flying -- is for the air and is left armed
        for liftoff; one to another field's surface is never dialled
        either. Either way the dial is attempted here, so the handoff
        claim is what the phase tuning defers to.
        """
        if handed is None or not getattr(handed, "mhz", 0.0):
            return False
        if getattr(handed, "position", "") not in _GROUND_HANDOFF_POSITIONS:
            return False
        airport = self._field_under(session)
        if airport is not None \
                and getattr(handed, "ident", "") != airport.ident:
            return False
        self._dial_com1(state, float(handed.mhz), now, 6.0,
                        getattr(handed, "callsign", ""))
        return True

    def _tune_for_phase(self, state, session, now: float) -> bool:
        """COM1 on the position the ground phase is worked through.

        True when it already is (or when there is simply nowhere better
        to put it -- calls are still owed on whatever is in the radio).
        """
        positions = _PHASE_POSITIONS.get(self.state.phase)
        if not positions:
            return True
        airport = self._field_under(session)
        if airport is None:
            return True
        station = self._ground_station(airport, positions)
        if station is None:
            return True
        self._dial_com1(state, float(station.mhz), now, 8.0,
                        getattr(station, "callsign", ""))
        return self._on_channel(state, station.mhz)

    def _ground_station(self, airport, positions):
        """The best of the phase's candidates that exists at the field.

        A staffed position is dialled ahead of a senior one that is
        printed but silent -- a delivery nobody is on leaves ground to
        answer, and a tower shut for the night leaves the field on its
        broadcast channel. With nobody worked at all the broadcast
        channel is where the announcements go; and with not even that,
        the first printed candidate is still a better home for COM1
        than whatever the last leg left in the radio.
        """
        staffed = getattr(getattr(self, "brain", None), "staffed", None)
        try:
            rows = [(position, station)
                    for position in tuple(positions) + _BROADCAST_POSITIONS
                    for station in
                    (self.navdb.stations(airport.ident, position) or ())
                    if getattr(station, "mhz", 0.0)]
        except Exception:
            return None
        if staffed is not None:
            for position in positions:
                for row_position, station in rows:
                    if row_position != position:
                        continue
                    try:
                        if staffed(station):
                            return station
                    except Exception:
                        continue
        for position in _BROADCAST_POSITIONS:
            for row_position, station in rows:
                if row_position == position:
                    return station
        for position in positions:
            for row_position, station in rows:
                if row_position == position:
                    return station
        return None

    def _field_under(self, session):
        """The airport the aeroplane is standing at: where it is first,
        then the filed ends -- the departure on the way out and the
        destination on the way in, so taxi-in tunes this field's ground,
        not the one it left hours ago.
        """
        field = self._get_current_airport()
        if field is not None:
            return field
        if self.state.phase in (AutonomousPhase.TAXI_IN,
                                AutonomousPhase.PARKED):
            return getattr(session, "destination", None) \
                or getattr(session, "departure", None)
        return getattr(session, "departure", None) \
            or getattr(session, "destination", None)

    def _dial_com1(self, state, mhz: float, now: float, gap_s: float,
                   callsign: str = "") -> bool:
        """Put COM1 on a frequency, throttled so a dial that does not
        take is retried on a clock rather than every tick. True when the
        set went out or was already there."""
        active = float(getattr(state, "com1_active", 0.0) or 0.0)
        if same_channel(active, mhz):
            return True
        retry_at = getattr(self, "_com_retry_at", float("-inf"))
        if now - retry_at < gap_s:
            return False
        if not self.sim.set_com(mhz, 1):
            return False
        target = carrier_khz(mhz)
        if getattr(self, "_com_dial_target", None) != target:
            self._com_dial_target = target
            self._com_dialled_at = now
        self._com_retry_at = now
        name = f"{callsign} " if callsign else ""
        self._emit("info", f"COM1 to {name}{mhz:.3f}",
                   "autonomous.comms.tune")
        return True

    @staticmethod
    def _on_channel(state, mhz) -> bool:
        """Whether COM1's active already shows the frequency wanted."""
        active = float(getattr(state, "com1_active", 0.0) or 0.0)
        return same_channel(active, float(mhz))

    # -- what gets said on it ------------------------------------------------

    def _work_the_circuit(self, state, session, now: float) -> None:
        """Position reports on a broadcast frequency, in the circuit.

        Where nobody clears anybody -- a CTAF, a unicom, an AFIS that
        only advises -- the calls are the traffic: each leg reported
        once as it is flown. The final call doubles as the landing
        clearance nobody gives, so after it has had its moment on the
        frequency the field is the pilot's to land on. A staffed
        controller sequences instead and hears none of this.
        """
        if not self._manage_radio or getattr(state, "on_ground", False):
            return
        if self.state.phase not in (AutonomousPhase.DESCENT,
                                    AutonomousPhase.APPROACH,
                                    AutonomousPhase.LANDING):
            return
        # The pattern the traffic engine itself uses: a flight at a
        # field where nobody clears announces itself around the circuit,
        # IFR or not. An uncontrolled frequency has nobody to clear an
        # IFR arrival either -- a pilot announces intentions and lands,
        # he does not go around for a clearance nobody gives.
        station = getattr(session, "current_station", None)
        controlled = bool(station is not None
                          and self.brain.issues_clearances(station))
        try:
            circuit = getattr(self.crew, "circuit", None)
            where = circuit() if circuit else None
        except Exception:
            where = None
        if where is None or not getattr(where, "in_circuit", False):
            return
        leg = getattr(where, "leg", "") or ""
        if leg not in ("downwind", "base", "final") \
                or leg == self.state.circuit_said:
            return
        # A staffed tower does not hear the broadcast cadence, but a
        # report it explicitly asked for is owed exactly once, on the
        # leg it named. Without this the final call never came, the
        # landing clearance waited for it, and the aeroplane went
        # around inside the last few hundred feet.
        if controlled and leg != getattr(session, "expected_report", ""):
            return
        if now - self.state.last_radio_at < 6.0 \
                or not self._radio_quiet() or not self._unkeyed():
            return
        if not self._fo_say(leg):
            return
        self.state.circuit_said = leg
        if not controlled and leg == "final" and not session.cleared_landing:
            # The broadcast nobody answers: the call is the clearance.
            session.cleared_landing = True
            self._emit("info", "No landing clearance on this frequency -- "
                       "landing after the final call",
                       "autonomous.circuit.selfclear")

    def _work_the_calls(self, state, session, now: float) -> None:
        """Ask for the thing the phase is waiting on.

        A controller only answers a call that was made: taxi is asked of
        ground once the aeroplane is off the stand, and ready-for-
        departure is asked of the tower at the hold. On a broadcast
        frequency the call is itself the announcement and nobody is
        expected to answer, but the asking is still how the flight's
        intentions get onto the frequency. A call is repeated while it
        goes unanswered -- the frequency can be too busy to have heard
        the first one -- and ``last_radio_at`` is what keeps that a
        request and not a stream.
        """
        phase = self.state.phase
        if not getattr(state, "on_ground", False) \
                and getattr(session, "ifr", False) \
                and not getattr(session, "clearance_issued", False):
            # An IFR leg airborne that never collected a clearance is
            # owed the pop-up pickup -- the leg that filed IFR into
            # cloud on the way, or the one engaged in the air before
            # its clearance ever was. Asked for until somebody issues
            # it; on a frequency that clears nobody the call is the
            # pilot's announcement, made once and not repeated.
            station = getattr(session, "current_station", None)
            if getattr(self, "_pickup_announced", False) and (
                    station is None
                    or not self.brain.issues_clearances(station)):
                return
            kind = "clearance"
        elif phase == AutonomousPhase.TAXI_OUT:
            reask = getattr(self, "_taxi_reask", False)
            kind = ""
            crossing = self._pending_crossing_distance(state)
            at_crossing = False
            if (crossing is not None and not reask
                    and (state.ground_speed_kt or 0.0) <= 1.0):
                crossing_m, half_width_m = crossing
                geom = getattr(self, "_crossing_hold_geometry", None)
                if callable(geom):
                    _hold_m, _stop_m, request_m = geom(
                        state, half_width_m)
                else:
                    from .taxi import crossing_hold_geometry
                    bars = self._bars_stop_m() if hasattr(
                        self, "_bars_stop_m") else 0.0
                    _hold_m, _stop_m, request_m = crossing_hold_geometry(
                        half_width_m, bars,
                        float(getattr(state, "ground_speed_kt", 0.0) or 0.0))
                at_crossing = crossing_m <= request_m
            if at_crossing:
                kind = "cross_runway"
            else:
                if not reask and not getattr(self, "_held_at_split", False) and (
                        session.phase in (Phase.HOLDING_SHORT,
                                          Phase.LINED_UP, Phase.TAKEOFF)
                        or getattr(session, "taxi_path", None)
                        or getattr(session, "taxi_route", None)):
                    # Under a clearance already -- except held at a cut
                    # taxi's split, where the call is the "ready to
                    # continue" that brings the rest of the route, and
                    # except the re-ask a stop off the route wants.
                    # TAXI_OUT alone does not count: the phase flips on
                    # groundspeed without an instruction ever having
                    # landed, and trusting it is how the aeroplane went
                    # off down the apron on no route at all.
                    return
                if (not reask and getattr(self, "_taxi_announced", False)
                        and self._taxi_issuing_position() is None):
                    # Where nobody issues a route the call is the
                    # announcement itself: made once, not repeated to an
                    # empty room.
                    return
                kind = "taxi"
        elif phase == AutonomousPhase.TAXI_IN:
            # Inbound the stand is the ground controller's to name: the
            # aeroplane asks where to park until the instruction or its
            # route arrives, the same ask the outbound one makes.
            if not getattr(self, "_taxi_reask", False) and (
                    session.phase not in (Phase.LANDED, Phase.TAXI_IN)
                    or getattr(session, "taxi_path", None)):
                # A route already given is not asked for again here. But
                # TAXI_IN with no path is not a route at all: it is the
                # invented words ground used when the planner could not
                # reach a stand, and the crew asks again from where it
                # actually stopped rather than silently parking on the
                # movement area.
                return
            if (not getattr(self, "_taxi_reask", False)
                    and getattr(self, "_taxi_in_announced", False)
                    and self._taxi_issuing_position() is None):
                # At an uncontrolled field the first call is the taxi
                # broadcast. Nobody answers it with a stand, so repeating
                # it forever only jams the frequency while the crew already
                # owns the navigation to parking.
                return
            kind = "taxi"
        elif phase == AutonomousPhase.HOLDING_SHORT:
            out, seen = self._engines_out(state)
            if out or not seen:
                # Cold engines are not a ready departure, however close
                # to the runway the quick-start placed the aeroplane.
                return
            if not self._checklist_ready("before_takeoff"):
                # Ready for departure is the cockpit-ready report: the
                # before-takeoff card belongs before it, fixed-wing and
                # rotorcraft alike. A runway quick-start still owes the
                # after-start and taxi cards that configure the bus the
                # departure is about to need.
                return
            if session.lined_up or session.cleared_takeoff \
                    or session.phase in (Phase.LINED_UP, Phase.TAKEOFF):
                return
            if getattr(session, "held_for_landing", ""):
                # Held at the bars for the arrival on final: told to
                # wait, and a pilot told to wait does not ask again --
                # the release comes to the flight, not the other way
                # round.
                return
            crossing_pending = bool(
                getattr(session, "pending_crossing", lambda: "")()
                or getattr(session, "crossing_granted", ""))
            heli_route_missing = bool(
                getattr(self, "_is_helicopter", False)
                and not getattr(session, "taxi_path", None))
            if crossing_pending and not heli_route_missing:
                # The route's next pavement is a runway it is cleared to
                # cross, not the one it is leaving from: "ready for
                # departure" is called from the departure runway's own
                # bars, past every crossing on the way. A rotorcraft in
                # this controller is not taxiing that fixed-wing route at
                # all -- it departs from its pad/spot after tower release --
                # so a crossing on a chart route it never received must not
                # silence the ready call forever.
                return
            if (state.ground_speed_kt or 0.0) > 1.0:
                # Ready-for-departure is called from a stopped aeroplane.
                return
            kind = "ready"
        elif phase in (AutonomousPhase.LINE_UP, AutonomousPhase.TAKEOFF):
            if session.cleared_takeoff or self.state.rejected:
                return
            # TAKEOFF entered without a clearance -- a rescinded one, an
            # abort the tower vacated -- waits for a fresh word from the
            # "wait_clearance" sub, which the phase machine reaches with
            # ``sub`` still empty: an unset sub is that sub there, not a
            # reason to stay silent. LINE_UP's own empty sub is "align",
            # which is nobody's cue to call ready either.
            if self.state.sub not in ("set", "wait_clearance") \
                    and not (phase == AutonomousPhase.TAKEOFF
                             and not self.state.sub):
                return
            if getattr(session, "held_for_landing", ""):
                # Lined up behind the landing traffic -- the wait is
                # already instructed, so the call is not repeated; the
                # tower's release watch clears the flight when the
                # runway frees.
                return
            if (state.ground_speed_kt or 0.0) > 1.0:
                return
            # Lined up and still not released: the call that says so.
            kind = "ready"
        elif not getattr(state, "on_ground", False) \
                and phase in (AutonomousPhase.CRUISE,
                              AutonomousPhase.DESCENT,
                              AutonomousPhase.APPROACH,
                              AutonomousPhase.LANDING):
            # An arrival at a field with no tower and no usable traffic/
            # information channel still has to leave the radar frequency
            # lawfully. Nobody can hand it off to a frequency the destination
            # does not publish. VFR asks for the release; IFR first cancels
            # in the visual conditions the no-weather validation models, then
            # asks for the release as a VFR arrival instead of orbiting the
            # field under a stale radar vector forever.
            destination = getattr(session, "destination", None)
            if destination is None:
                return
            try:
                distance = self._distance_to_destination_nm(state)
            except Exception:
                distance = None
            close = phase in (AutonomousPhase.APPROACH,
                              AutonomousPhase.LANDING) \
                or (distance is not None and distance <= 20.0)
            already_released = self._radar_release_done(session)
            current = getattr(session, "current_station", None)
            controlled_position = getattr(current, "position", "") in {
                "APP", "DEP", "CTR", "TWR", "INFO", "CTAF"}
            terminal_control = self._destination_has_terminal_control(session)
            broadcast = self._destination_broadcast(state, session)
            if close and not already_released and controlled_position \
                    and not terminal_control:
                if getattr(session, "ifr", False):
                    kind = "cancel_ifr"
                elif broadcast is None:
                    kind = "frequency_change"
                else:
                    return
            else:
                return
        else:
            return
        # The clocks belong to the station the last call was made on: a
        # "ready" already heard by ground is not the tower's call made,
        # and a "standby" from ground is not the tower's to wait out.
        # On a new station the first ask goes at the unkeyed beat --
        # which is what the handoff's check-in was waiting for when it
        # never came.
        current = getattr(session, "current_station", None)
        fresh = bool(current) \
            and station_key(current) != getattr(self, "_call_on", "")
        tried = getattr(self, "_call_tried_at", float("-inf"))
        if not fresh \
                and now - getattr(session, "told_to_wait_at", float("-inf")) \
                < READY_REASK_S:
            # The last word the frequency had for this flight was
            # "standby"/"hold position": it is on the list and the
            # callback is owed to it. A crew that keeps asking anyway
            # is the one that gets the second telling-off, whatever
            # the ask was for.
            return
        # A ready call answered with "standby"/"hold position" is asked
        # again a minute and a half on, not on the next quiet patch: the
        # tower knows the aeroplane is there, and the crew that waits a
        # stretch is the one that does not get a second telling-off.
        interval = READY_REASK_S if kind == "ready" else 25.0
        if not self._unkeyed():
            return
        if kind == "ready":
            # A readback or a taxi request on this same frequency is not a
            # ready call already made. Only the ready call itself starts the
            # ninety seconds of patience; otherwise every surface readback
            # silences the crew for a minute and a half at the bars.
            ready_on = getattr(self, "_ready_asked_on", "")
            ready_at = getattr(self, "_ready_asked_at", float("-inf"))
            if ready_on == station_key(current) \
                    and now - ready_at < READY_REASK_S:
                return
        elif not fresh \
                and now - max(self.state.last_radio_at, tried) < interval:
            return
        self._call_tried_at = now
        if not self._fo_say(kind):
            return
        if kind == "ready":
            self._ready_asked_at = now
            self._ready_asked_on = station_key(current)
        if kind == "taxi":
            # The taxi call went out: on an unanswered frequency it is
            # the announcement, not something to keep asking for.
            if phase == AutonomousPhase.TAXI_IN:
                self._taxi_in_announced = True
            else:
                self._taxi_announced = True
            self._taxi_reask = False
        elif kind == "clearance":
            self._pickup_announced = True

    def _check_in_once(self, state, session, now: float) -> None:
        """The first call on a new airborne station: the level, and
        whether it is being climbed or descended to.

        Never on the ground -- there the calls that ask for things are
        the establishment, and an altitude check-in to the tower at the
        holding point is not a call a tower is waiting for. A station
        the flight is already established with needs nothing either.
        """
        if state.on_ground:
            return
        current = getattr(session, "current_station", None)
        if current is None \
                or getattr(current, "position", "") in ("DEL", "GND"):
            return
        if session.established_with(current):
            return
        key = station_key(current)
        fresh = key != self.state.checked_in_with
        try:
            controlled = self.brain.issues_clearances(current)
        except Exception:
            controlled = True
        if controlled and self._radar_release_done(session) \
                and not self._destination_has_terminal_control(session):
            # A bare VFR frequency-change release is the end of the radar
            # service, not an implicit request for the next controlled
            # sector to identify the flight and start a new one. Monitor the
            # chosen frequency silently until the destination broadcast
            # channel (if any) owns the arrival.
            return
        if not controlled and not fresh:
            # Nobody establishes a CTAF caller by answering it. Repeating the
            # first call every minute because no answer arrived is exactly the
            # altitude-only stream a traffic frequency must not carry; the
            # circuit legs and the initial position/intention report are the
            # broadcasts that belong there.
            return
        if (fresh or (controlled and now - self.state.last_radio_at >= 60.0)) \
                and now - self.state.last_radio_at >= 4.0 \
                and self._fo_say("check_in"):
            self.state.checked_in_with = key

    def _dial_radios(self, state, now: float) -> None:
        """Squawk and altimeter as the controller gave them, dialled once --
        and only once the readback that carries them has gone out. A figure
        the controller has not heard back is a figure the flight has not
        agreed to: dialling it anyway is acting on a clearance nobody
        acknowledged, which is the order a crew does not work in.
        """
        session = self.session
        pending = getattr(session, "pending", None)
        owed = (getattr(pending, "values", None) or {}
                if pending is not None
                and getattr(pending, "readback_required", True)
                and not getattr(pending, "read_back", False)
                else {})
        want = "".join(c for c in str(getattr(session, "squawk", "") or "")
                       if c.isdigit())[:4]
        if "squawk" not in owed and want and want != self.state.squawk_dialled:
            have = "".join(
                c for c in str(getattr(state, "transponder_code", ""))
                if c.isdigit())[:4]
            if have == want:
                self.state.squawk_dialled = want
            elif now - self._dialled_at >= 5.0 \
                    and self.sim.set_squawk(want):
                self._dialled_at = now
        alt = self._altimeter_hpa(getattr(session, "altimeter", 0.0))
        if "altimeter" not in owed and alt > 0.0 \
                and abs(alt - self.state.altimeter_dialled) > 0.2:
            have = float(getattr(state, "kohlsman_hpa", 0.0) or 0.0)
            if have > 0.0 and abs(have - alt) <= 0.5:
                self.state.altimeter_dialled = alt
            elif now - self._dialled_at >= 5.0:
                self.director.kohlsman(alt)
                self._dialled_at = now
