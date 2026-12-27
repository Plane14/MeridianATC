"""MSFS pushback tug control, isolated from the SimConnect transport.

The stock pushback is a toggle, while directional steering is the tug's own
absolute-heading key event. Keeping that state machine in one place avoids
the failure modes the ad-hoc path kept re-learning: a second
``TOGGLE_PUSHBACK`` is a cancel, not a hurry-up; ``KEY_TUG_HEADING`` is not
a "finish on this heading" bug; and forgetting which mechanism started a
push makes the release unsafe.
"""

from __future__ import annotations

import time
from collections.abc import Callable


class MsfsPushback:
    """Start, guide and stop MSFS's pushback without duplicate toggles.

    ``send`` is the source's event transmission hook. SimConnect event
    transmission is fire-and-forget: a True answer means the event was sent,
    not that the simulator recognised it. Asynchronous refusals are therefore
    reported back through :meth:`note_refused` when the pump sees them.

    The motion actuator is the ordinary pushback toggle. ``KEY_TUG_SPEED``
    is deliberately not relied on: in MSFS it has never been the dependable
    part of the interface, while the stock pushback already supplies the
    backwards motion. The part that does steer is ``KEY_TUG_HEADING`` -- but
    contrary to the event table's terse wording, that value is the tug's
    instantaneous world heading, not the aircraft heading to finish on. A
    fixed encoded target therefore turns the wrong way and keeps winding.
    Directional pushes here are closed-loop: the tug heading is recomputed
    from the aeroplane's heading as the push turns, and washed out into the
    capture.
    """

    PUSH_ASK_S = 150.0
    GUIDE_INTERVAL_S = 0.5
    GUIDE_MIN_DELTA_DEG = 0.75
    TUG_TURN_MAX_DEG = 45.0
    TUG_CAPTURE_DEG = 2.0
    # Positive activity can momentarily disappear between a slow batch and
    # a pausing tug. It is not hours either: once the push has been seen,
    # its disappearance means the user or the simulator ended it, and the
    # next heading event must not quietly start it again.
    ACTIVITY_TIMEOUT_S = 3.0

    # SimConnect's historical name first; the input-profile alias second.
    # Only one is transmitted at a time because either one toggles.
    TOGGLE_EVENTS = (b"TOGGLE_PUSHBACK", b"KEY_PUSHBACK_SET")
    # The community SimConnect spelling first, the gauge alias second.
    HEADING_EVENTS = (b"KEY_TUG_HEADING", b"TUG_HEADING")
    # "tug" is the pre-refactor spelling kept only so a compatibility
    # embedding that reconstructs the source's historical fields is still
    # recognised as an owned push.
    OWNED_MODES = ("guided", "toggle", "tug")

    def __init__(self, send: Callable[[bytes, int], bool], *,
                 clock: Callable[[], float] = time.monotonic,
                 sent_at: float = float("-inf"), mode: str = "",
                 mode_tracked: bool = True):
        self._send = send
        self._clock = clock
        self.sent_at = float(sent_at)
        # "guided" for a toggle-driven push steered through KEY_TUG_HEADING,
        # "toggle" for the unguided stock push. Empty means this object has
        # not started a push, and -- critically -- it must not guess that
        # somebody else's GSX push is the stock toggle.
        self.mode = mode
        self.mode_tracked = bool(mode_tracked)
        self.direction = "straight"
        self.target_heading: float | None = None
        # Conventional gear has no nosewheel for the stock tug's guided
        # heading geometry to pivot on; policy is a straight push.
        self.tailwheel = False
        self._guide_at = 0.0
        self._guide_heading: float | None = None
        self._select_sent = False
        self._active_seen = False
        self._activity_at = 0.0
        # Whether the commanded turn has entered its capture cone. Before
        # that the explicit nose-left/nose-right brief owns the sign (even
        # when that is the long way round); after it the shortest signed
        # error owns it, so a one-degree overshoot is corrected back rather
        # than wound through another nearly full circle.
        self._capture_armed = False
        self._refused_toggles: set[bytes] = set()
        self._refused_headings: set[bytes] = set()
        # The stop is fire-and-forget too. Remember which mechanism it was
        # meant for after the public mode has been cleared, so a refused
        # toggle can be answered with its alias rather than lost silently.
        self._stop_mode = ""
        self._stop_pending = False

    @staticmethod
    def _norm(heading: float) -> float:
        return float(heading) % 360.0

    @staticmethod
    def _signed_error(target: float, current: float) -> float:
        """Shortest signed degrees from current to target, + right."""
        return ((float(target) - float(current) + 540.0) % 360.0) - 180.0

    @staticmethod
    def tug_heading_value(heading: float) -> int | None:
        """Encode a compass heading as the tug's 32-bit circle fraction."""
        try:
            fraction = (float(heading) % 360.0) / 360.0
            return int(round(fraction * 0xFFFFFFFF)) & 0xFFFFFFFF
        except (TypeError, ValueError, OverflowError):
            return None

    def _send_any(self, names: tuple[bytes, ...], value: int,
                  *, refused: set[bytes] | None = None) -> bool:
        """Send the first alias neither refused nor rejected locally.

        A local False is remembered with the asynchronous refusals. Without
        that, an alias the transport never mapped is invisible to the
        last-resort selection logic when the other alias is the one the
        pump later refuses.
        """
        refused = refused if refused is not None else set()
        for name in names:
            if name in refused:
                continue
            if self._send(name, value):
                return True
            refused.add(name)
        return False

    def _send_toggle(self) -> bool:
        """One pushback toggle through an alias not already refused."""
        return self._send_any(self.TOGGLE_EVENTS, 0,
                              refused=self._refused_toggles)

    def _send_heading(self, encoded: int) -> bool:
        """One tug-heading write through an alias not already refused."""
        return self._send_any(self.HEADING_EVENTS, encoded,
                              refused=self._refused_headings)

    def _mark_started(self, mode: str, now: float) -> None:
        self.sent_at = now
        self.mode = mode
        # Once this object has started a push, even a compatibility object
        # built without the newer bookkeeping owns the matching stop mode.
        self.mode_tracked = True
        self._select_sent = False
        self._active_seen = False
        self._activity_at = 0.0
        self._capture_armed = False
        self._stop_mode = ""
        self._stop_pending = False

    def _mark_stopped(self) -> None:
        self.sent_at = float("-inf")
        self.mode = ""
        self.direction = "straight"
        self.target_heading = None
        self.tailwheel = False
        self._guide_heading = None
        self._active_seen = False
        self._activity_at = 0.0
        self._capture_armed = False

    def _remaining_turn(self, current_heading: float) -> float:
        """Signed degrees of nose rotation still owed, honouring the brief.

        Positive is a nose-right turn. The explicit direction, not merely
        the shortest arc, decides the sign while the turn is still large: a
        crew briefed "tail right" is not free to spin the long way round the
        other side merely because the target is a degree nearer that way.
        Once the commanded arc has been flown down into the capture cone,
        however, the target is an ordinary feedback target: a small overshoot
        must reverse the correction instead of being read as nearly another
        full turn in the briefed direction.
        """
        if self.target_heading is None:
            return 0.0
        current = self._norm(current_heading)
        target = self._norm(self.target_heading)
        shortest = self._signed_error(target, current)
        if self.direction == "nose_right":
            commanded = (target - current) % 360.0
        elif self.direction == "nose_left":
            commanded = -((current - target) % 360.0)
        else:
            return shortest
        if not self._capture_armed \
                and abs(commanded) <= self.TUG_TURN_MAX_DEG:
            self._capture_armed = True
        return shortest if self._capture_armed else commanded

    def guided_tug_heading(self, current_heading: float) -> float:
        """The instantaneous world heading the tug should be steered at.

        With the nose gear pushed backwards, a tug pointing left of the
        aeroplane's nose pulls the nose right (and vice versa). The feedback
        is therefore deliberately inverse: the proportional share of the
        remaining nose error is subtracted from the aircraft heading. As the
        capture closes the share washes out to zero, leaving a straight push
        instead of a fixed tug heading that keeps winding past the brief.
        """
        current = self._norm(current_heading)
        if self.direction not in ("nose_left", "nose_right") \
                or self.target_heading is None:
            return current
        remaining = self._remaining_turn(current)
        if abs(remaining) <= self.TUG_CAPTURE_DEG:
            return current
        share = max(-self.TUG_TURN_MAX_DEG,
                    min(self.TUG_TURN_MAX_DEG, remaining))
        return (current - share) % 360.0

    def note_activity(self, active: bool) -> None:
        """Reconcile ownership with fresh evidence that the push is alive.

        This is tracked for straight as well as guided pushes. A straight
        push has no steering correction to withhold, but the same evidence
        is what keeps a later release from being sent after the user or the
        simulator has already ended the push -- where the toggle would start
        it again rather than finish it.
        """
        if self.mode not in self.OWNED_MODES:
            return
        now = self._clock()
        if active:
            self._active_seen = True
            self._activity_at = now
        elif self._active_seen \
                and now - self._activity_at > self.ACTIVITY_TIMEOUT_S:
            # Positive evidence existed and has gone. That is an external
            # end, not a command this object sent; clear ownership rather
            # than retriggering the tug with the next correction or release.
            self._mark_stopped()

    def guide(self, current_heading: float, *, active: bool = False) -> bool:
        """Refresh the directional tug's instantaneous heading.

        The source calls this from telemetry while a guided push is owned.
        Positive pushback activity is required after the first evidence: a
        heading event is documented to trigger the tug, so continuing to
        send it after the user or simulator has ended the push would restart
        the very motion the cancellation just stopped.
        """
        self.note_activity(active)
        if self.mode != "guided" or self.target_heading is None \
                or self.direction not in ("nose_left", "nose_right"):
            return False
        if not active or not self._active_seen:
            return False
        now = self._clock()
        try:
            desired = self.guided_tug_heading(float(current_heading))
        except (TypeError, ValueError, OverflowError):
            return False
        if now - self._guide_at < self.GUIDE_INTERVAL_S:
            return True
        if self._guide_heading is not None:
            change = abs(self._signed_error(desired, self._guide_heading))
            if change < self.GUIDE_MIN_DELTA_DEG:
                return True
        encoded = self.tug_heading_value(desired)
        if encoded is None or not self._send_heading(encoded):
            return False
        self._guide_at = now
        self._guide_heading = desired
        return True

    def _send_direction_select(self) -> bool:
        """Best-effort legacy tail-left/right selection, once per push."""
        if self._select_sent or self.direction not in ("nose_left", "nose_right"):
            return False
        self._select_sent = True
        # MSFS/FSX's classic 1/2 selection is tail-first: nose right is
        # tail left (1), nose left is tail right (2). It is context-sensitive
        # in the stock ATC menu, which is why it is only the fallback.
        return bool(self._send(b"SELECT_1" if self.direction == "nose_right"
                               else b"SELECT_2", 0))

    def start(self, direction: str = "straight", heading: float | None = None,
              *, current_heading: float | None = None,
              wait: bool = False, attached: bool = False,
              active: bool = False, tailwheel: bool = False) -> bool:
        """Start a straight or directional push, or report one already in hand.

        ``heading`` is the aircraft heading the push is briefed to finish on,
        not the value to write blindly into ``KEY_TUG_HEADING``. A repeat ask
        while a tug is coming, attached or physically pushing sends nothing.
        This is not an error: the caller asked for a push and one is owed.

        ``tailwheel`` selects the conventional-gear policy: the stock tug's
        guided heading assumes a nose-gear pivot and its sign is not valid
        at the tail, so a taildragger is pushed straight, without
        ``KEY_TUG_HEADING`` or the tail-first menu selection.
        """
        if wait or attached or active:
            self.tailwheel = bool(tailwheel)
            return True
        now = self._clock()
        if now - self.sent_at < self.PUSH_ASK_S:
            self.tailwheel = bool(tailwheel)
            return True

        # Motion first. KEY_TUG_HEADING is itself documented to trigger the
        # tug; sending it before the single owned toggle could make the
        # toggle cancel the very push the heading started.
        if not self._send_toggle():
            return False

        self.tailwheel = bool(tailwheel)
        directional = direction in ("nose_left", "nose_right") \
            and not self.tailwheel
        self.direction = direction if directional else "straight"
        self.target_heading = (self._norm(heading)
                               if heading is not None and not self.tailwheel
                               else None)
        mode = "toggle"
        guide_heading = None
        if directional and heading is not None:
            # A source without a current heading cannot do better than the
            # old one-shot value; positive activity then lets the telemetry
            # correction take over. With live telemetry this is already the
            # correct relative tug angle rather than the release heading.
            reference = (self.target_heading if current_heading is None
                         else self._norm(current_heading))
            guide_heading = self.guided_tug_heading(reference)
            encoded = self.tug_heading_value(guide_heading)
            if encoded is not None and self._send_heading(encoded):
                mode = "guided"

        self._mark_started(mode, now)
        if mode == "guided":
            self._guide_at = now
            self._guide_heading = guide_heading
        elif directional:
            self._send_direction_select()
        return True

    def stop(self, *, wait: bool = False, attached: bool = False) -> bool:
        """Stop the mechanism this object started, never somebody else's push.

        The compatibility path is for objects reconstructed without the mode
        bookkeeping (the tests' lightweight sources and older embedding code):
        physical evidence plus no tracked mode preserves the historic stop.
        A normally constructed source never takes that path, so a GSX tug is
        not cancelled by a stock ``TOGGLE_PUSHBACK``.
        """
        owned = self.mode in self.OWNED_MODES
        recent = self._clock() - self.sent_at < self.PUSH_ASK_S
        legacy_compatible = (not self.mode_tracked
                             and (attached or wait or recent))
        if not (owned or legacy_compatible):
            return False
        self._stop_mode = self.mode or "toggle"
        self._stop_pending = True
        stopped = self._send_toggle()
        if stopped:
            self._mark_stopped()
            # ``_stop_mode`` survives the public mode reset on purpose: the
            # asynchronous refusal may still be on its way back.
            self._stop_mode = "toggle"
        else:
            self._stop_pending = False
            self._stop_mode = ""
        return bool(stopped)

    def note_refused(self, event: bytes) -> None:
        """Reconcile optimistic state with an asynchronous event refusal.

        Toggle refusals are retried through the input-profile alias. Whether
        the refusal was for a start or a stop is unambiguous here because a
        stop clears the public mode and leaves ``_stop_pending`` behind. A
        refused heading event is not a start failure -- the toggle already
        owns the motion -- but neither is it something to leave until the
        airframe happens to turn: the current correction is re-sent at once
        through the other spelling, with the legacy menu selection as the
        last resort.
        """
        if event in self.TOGGLE_EVENTS:
            self._refused_toggles.add(event)
            if self._stop_pending:
                # Whether the alias itself ultimately lands is fire-and-forget
                # too; what must not survive is a stale "stopping" latch that
                # makes a later start's refusal look like this stop's.
                self._send_toggle()
                self._stop_pending = False
                self._stop_mode = ""
                return
            if self.mode in self.OWNED_MODES and not self._send_toggle():
                self.sent_at = float("-inf")
                self.mode = ""
            return

        if event in self.HEADING_EVENTS:
            self._refused_headings.add(event)
            if self.mode != "guided":
                return
            resent = False
            if self._guide_heading is not None:
                encoded = self.tug_heading_value(self._guide_heading)
                if encoded is not None:
                    resent = self._send_heading(encoded)
            if not resent and all(name in self._refused_headings
                                  for name in self.HEADING_EVENTS):
                self._send_direction_select()
