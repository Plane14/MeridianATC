from __future__ import annotations

from ...logs import timed
from ._shared import (
    Call,
    Flight,
    _runway_key,
    same_channel,
)


class PilotPollMixin:
    # ------------------------------------------------------------------
    # what the pilot hears
    # ------------------------------------------------------------------

    @property
    def quiet(self) -> bool:
        """Whether there is nothing here to run at all.

        The density says how much to *invent*, not whether the frequency is
        worked. A pilot running FSLTL with the invented traffic turned right
        down has a full airport and a silent radio otherwise -- which was the
        first thing that went wrong when the two sources were put together.
        """
        if not self.field.ident:
            return True
        # One the pilot put there by hand is worked whatever the density:
        # turning the invented traffic off is not asking for that one to
        # stand frozen on the runway.
        return (self.density <= 0 and not self.observed_count
                and not self.flights and not self._asked_for
                and not self._materialising)

    def advance(self, now: float) -> None:
        """Move everybody along without collecting what they said.

        For when there is nothing to hear it on: the aeroplanes are still
        there, still taxiing and still landing, and whatever they transmit
        waits in the queue until somebody tunes in or it goes stale.
        """
        if self.quiet:
            return
        self._spawn(now)
        self._advance(now)
        self.pending = [c for c in self.pending if c.at > now]
        for flight in self.flights:
            if flight.done:
                self._release_held(flight)
        self.flights = [f for f in self.flights if not f.done]

    def poll(self, now: float, listening_on: str = "",
             mhz: float = 0.0) -> list[Call]:
        """Advance every flight and return what is due on this frequency.

        ``listening_on`` is the position the user is tuned to. Transmissions on
        any other frequency still happen -- the flights keep moving -- but the
        user does not hear them, exactly as on a real radio.

        ``mhz`` is the channel tuned, when known, and then decides instead:
        a call is heard when it is said on the same channel. Ground and
        Tower sharing one are both heard; a field's second Approach
        frequency does not hear the first's.
        """
        if self.quiet:
            return []

        if self._first_poll is None:
            self._first_poll = now
        with timed("tick.traffic.poll.spawn", warn_over_ms=200):
            self._spawn(now)
        with timed("tick.traffic.poll.advance", warn_over_ms=200):
            self._advance(now)

        due: list[Call] = []
        keep: list[Call] = []
        for call in self.pending:
            if call.at > now:
                keep.append(call)
            elif (not call.urgent and not call.exchange
                  and (now - call.at) > 30.0):
                # Drop stale routine check-ins queued > 30 s under heavy congestion.
                continue
            elif self._heard_on(call, listening_on, mhz):
                due.append(call)
            # A call on another frequency is simply dropped: it happened, the
            # user was not listening to it.
        due.sort(key=lambda c: (not (c.urgent or bool(c.exchange)), c.at))
        self.pending = keep
        for flight in self.flights:
            if flight.done:
                self._release_held(flight)
        self.flights = [f for f in self.flights if not f.done]
        return due

    def _heard_on(self, call: Call, listening_on: str, mhz: float) -> bool:
        if not listening_on and not mhz:
            return True
        if not call.mhz:
            call.mhz = self._freq(call.position)
        if mhz and call.mhz:
            return same_channel(call.mhz, mhz, 0)
        return not listening_on or call.position == listening_on

    def traffic_ahead(self, arriving: bool = True) -> list[Flight]:
        """The flights in front of the user, nearest first.

        Used by the controller to sequence the user into the stream: "number
        two, follow the Airbus on a four mile final" is only honest if there is
        an Airbus on a four mile final.
        """
        if arriving:
            found = [f for f in self.flights
                     if f.arriving and not f.stuck
                     and f.phase in ("inbound", "final")]
            found.sort(key=lambda f: f.distance_nm)
        else:
            found = [f for f in self.flights
                     if not f.arriving and not f.stuck
                     and f.phase in ("holding", "ready", "waiting", "lineup")]
            found.sort(key=lambda f: f.sequence)
        return found

    def _runway_free_at(self, runway: str) -> float:
        """When the strip this runway is on next goes free, as the clock
        sees it; 0 when nobody is booked on it."""
        return self._runway_free.get(_runway_key(runway), 0.0)

    def _hold_runway(self, runway: str, now: float, seconds: float) -> None:
        """Take the runway's strip until then; whoever needs it longer
        wins."""
        key = _runway_key(runway)
        self._runway_free[key] = max(self._runway_free.get(key, 0.0),
                                     now + seconds)

    def _release_runway(self, runway: str, now: float) -> None:
        """Give a strip's booking back early: whatever it was taken for
        is not happening."""
        key = _runway_key(runway)
        self._runway_free[key] = min(self._runway_free.get(key, 0.0), now)

    def runway_is_busy(self, now: float, runway: str = "") -> bool:
        """Whether somebody is on the runway right now. ``runway`` names
        the strip; without one, the field's active runways are what is
        asked about."""
        keys = {_runway_key(runway)} if runway else {
            _runway_key(r) for r in self._in_use()}
        return any(now < self._runway_free.get(key, 0.0) for key in keys)

