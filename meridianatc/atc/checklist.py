"""A checklist run with the pilot, challenge and response.

The first officer used to recite: "taxi checklist complete, flaps set",
whatever the flaps were, and nobody had asked. A real one reads an item,
waits for the answer, and looks at the aeroplane: "landing light... I show
it off". This is that conversation, item by item, for the checklists in
:mod:`meridianatc.atc.checklist_files`.

What it does with an answer
---------------------------

An answer is a kind ("set", "on", "three green", a figure) from
:mod:`meridianatc.atc.interphone`. "Check" is accepted for any item; any other
kind the item does not accept ("off" to "landing light") gets the expected
response back as a question, once. Where the item names a variable, the
answer is checked against the simulator: first against the state the
situation loop already has, and only if that disagrees, against the
variable read again on its own -- the slow rotation is three seconds round,
and a switch thrown just before the answer is still off in it. In strict
verification a missing simulator answer is unverified rather than agreement:
it is objected to once and, if the crew carries on, left open. A clean card
is therefore one with no open items, not merely one whose last line was read.
A disagreement is said once; the pilot may put it right (the first officer
sees it and moves on), answer again, or say "continue", which leaves the
item open, and the checklist ends with how many are.

What it does with silence
-------------------------

The wait for an answer starts when the item has been *heard*, not when it
was queued: intercom checklist lines wait for the cabin player rather than
the ATC radio, and a pilot cannot answer what is still in the queue. No
answer in :data:`ANSWER_WAIT_S` gets the item once more, then "holding the
checklist", and "continue" picks it up. An item interrupted while the cabin
speaker is busy is read again once it has been quiet a moment, which is not
the one repeat: it was never heard.

When it offers
--------------

At the phase a checklist belongs to, once a flight, never within
:data:`OFFER_EVERY_S` of another offer, never on short final or below
:data:`OFFER_FLOOR_AGL` in the air, and never over the radio. A checklist
done or declined is not offered again.

Every line, every answer, and every silence is a ``checklist`` row in
``logs crew``.
"""

from __future__ import annotations

import logging
import re
import threading
import time
from dataclasses import dataclass, field

from ..logs import CREW
from ..sim.state import engine_vars as _engine_vars
from . import interphone as ip
from .checklist_files import STANDARD_CHECKLISTS, Book, Check, Checklist, Item
from .crew_lines import CHECKLIST_DIGITS, CHECKLIST_STATES, CHECKLIST_WORDS
from .session import Phase

log = logging.getLogger(__name__)

# How long the first officer waits for an answer before reading the item
# again, and again before holding the checklist. A pilot answering a
# challenge takes a second or two; one finding the switch first, longer.
# UNVERIFIED: chosen, not measured.
ANSWER_WAIT_S = 8.0
# How long the frequency has to have been quiet before an item it talked
# over is read again. The pilot who has just let go of the button may have
# been answering, and their words are still being recognised.
RESUME_AFTER_S = 1.5
# Offers: at most one in this long, an offer stands this long, and none in
# this long after the pilot last spoke to the first officer.
OFFER_EVERY_S = 120.0
OFFER_ANSWER_S = 30.0
OFFER_AFTER_TALK_S = 30.0
# Never an offer below this in the air, nor on short final.
OFFER_FLOOR_AGL = 500.0
# Nor in the first moments of a flight: the pilot has just sat down, and the
# cabin has its own first things to say.
OFFER_SETTLE_S = 20.0
# How long level in the cruise before the cruise checklist is offered.
LEVEL_FOR_CRUISE_S = 60.0

# How long an advisor's checklist pick stands before the same set of
# fitting checklists is asked about again.
CHECKLIST_REASK_S = 30.0

# Hectopascals in an inch of mercury, for an altimeter set in inches.
HPA_PER_INHG = 33.8639

# Where a run is: its item queued to be said, said and waiting for the
# answer, or held.
QUEUED, WAITING, HELD = "queued", "waiting", "held"


@dataclass
class _Run:
    checklist: Checklist
    items: tuple[Item, ...]
    index: int = 0
    state: str = QUEUED
    since: float = 0.0
    # The one repeat after no answer has been used.
    repeated: bool = False
    # This item has had its one objection; and that objection was the
    # simulator disagreeing, so putting the switch right moves it on.
    objected: bool = False
    disagreed: bool = False
    # The radio was live while the item waited, and since when it is quiet.
    interrupted: bool = False
    quiet_since: float = 0.0
    # The items left open, by their English challenge, plus their exact
    # row indices: duplicate challenges (an ignition switch first ON and
    # later OFF) cannot be reconciled by the label alone.
    open: list[str] = field(default_factory=list)
    open_indices: list[int] = field(default_factory=list)
    # Only a disagreement the pilot later puts right can reconcile itself;
    # a skipped or waved-off line remains a procedural omission.
    open_reconcile: list[bool] = field(default_factory=list)

    @property
    def item(self) -> Item:
        return self.items[self.index]


def _hpa(value: float) -> float:
    """An altimeter setting in hectopascals, whichever unit it came in."""
    value = float(value)
    if value < 100.0:
        return value * HPA_PER_INHG
    if 2000.0 < value < 3300.0:
        return value / 100.0 * HPA_PER_INHG
    return value


def _same(var: str, actual, expected, tolerance: float) -> bool:
    if isinstance(expected, (list, tuple, set, frozenset)):
        return any(_same(var, actual, one, tolerance) for one in expected)
    if var == "transponder_code":
        try:
            return int(float(str(actual))) == int(float(str(expected)))
        except (TypeError, ValueError):
            return str(actual).strip() == str(expected).strip()
    if isinstance(expected, bool) or isinstance(actual, bool):
        return bool(actual) == bool(expected)
    if var == "kohlsman_hpa":
        try:
            return abs(_hpa(actual) - _hpa(expected)) <= max(tolerance, 0.5)
        except (TypeError, ValueError):
            return str(actual).strip().lower() == str(expected).strip().lower()
    if var.startswith("com"):
        try:
            return abs(float(actual) - float(expected)) <= max(tolerance, 0.003)
        except (TypeError, ValueError):
            return str(actual).strip().lower() == str(expected).strip().lower()
    try:
        return abs(float(actual) - float(expected)) <= max(tolerance, 0.01)
    except (TypeError, ValueError):
        return str(actual).strip().lower() == str(expected).strip().lower()


def holds(check: Check, actual, expected) -> bool:
    """Whether the aeroplane agrees with the check. An unknown is agreement:
    it is never a reason to object."""
    if actual is None or expected is None:
        return True
    var, op, tol = check.var, check.op, check.tolerance
    if op == "eq":
        return _same(var, actual, expected, tol)
    if op == "ne":
        return not _same(var, actual, expected, tol)
    if op == "in":
        if not isinstance(expected, (list, tuple, set, frozenset)):
            return False
        return _same(var, actual, list(expected), tol)
    if op == "near":
        return _same(var, actual, expected, tol)
    try:
        a = _hpa(actual) if var == "kohlsman_hpa" else float(actual)
        e = _hpa(expected) if var == "kohlsman_hpa" else float(expected)
    except (TypeError, ValueError):
        return False
    if op == "min":
        return a >= e - tol
    if op == "max":
        return a <= e + tol
    return True


def _engine_slot(var: str, engine: int) -> str:
    """The state field for one engine of ``var``."""
    if var == "engines_running" or var.endswith("_combustion"):
        return "engines_running" if engine == 1 else f"eng{engine}_combustion"
    # Checklist data may carry either the scalar control name or the
    # indexed eng2_.../eng16_... field; never double the prefix.
    indexed = re.match(r"^eng(?:[2-9]|1[0-6])_(.+)$", var)
    if indexed:
        stem = indexed.group(1)
        if stem == "combustion":
            stem = "engines_running"
        var = stem
    if engine == 1:
        return var
    stem = var[4:] if var.startswith("eng_") else var
    return f"eng{engine}_{stem}"


def _reported_slots(state, var: str, engine: int | None = None) -> list[str]:
    """The engine slots this airframe should report for a check.

    State carries optional eng2…eng16 fields for many variables, but an
    aircraft with one engine is not missing engine two. ``engine_count``
    is authoritative where the simulator publishes it. Without it, the
    scalar is required and an extra slot only joins the evidence when it
    is actually publishing a value.
    """
    unavailable = tuple(getattr(state, "unavailable", ()) or ())
    if engine is not None:
        name = _engine_slot(var, engine)
        return [name] if name not in unavailable and hasattr(state, name) else []
    if re.match(r"^eng(?:[2-9]|1[0-6])_.+$", var):
        return [var] if var not in unavailable and hasattr(state, var) else []
    try:
        count = int(getattr(state, "engine_count", 0) or 0)
    except (TypeError, ValueError):
        count = 0
    count = max(0, min(16, count))
    engines = range(1, count + 1) if count else (1,)
    slots = []
    for engine in engines:
        name = _engine_slot(var, engine)
        if name not in unavailable and hasattr(state, name):
            slots.append(name)
    if not count:
        for engine in range(2, 17):
            name = _engine_slot(var, engine)
            if name in unavailable or not hasattr(state, name):
                continue
            if getattr(state, name, None) is not None:
                slots.append(name)
    return slots


def _engine_check(state, check: Check, expected):
    """(all reported engines hold, the value that disagreed first).

    Every slot the simulator reports is checked: engine one's scalar
    first, then the eng2_.../eng16_ fields where the aircraft has
    them. An unpublished slot holds by the unknown-is-agreement rule,
    so a single answers on engine one alone, the way it always did.
    """
    unavailable = tuple(getattr(state, "unavailable", ()) or ())
    actual = None if check.var in unavailable else getattr(state, check.var, None)
    if getattr(check, "engine", None) is not None:
        name = _engine_slot(check.var, check.engine)
        value = None if name in unavailable else getattr(state, name, None)
        return holds(check, value, expected), value
    for name in _engine_vars(check.var):
        if name in unavailable:
            continue
        value = getattr(state, name, None)
        if not holds(check, value, expected):
            return False, value
        if value is not None and actual is None:
            actual = value
    return True, actual


class ChecklistRunner:
    """The first officer's side of the checklists, for one flight.

    ``say`` queues one line in the first officer's voice; ``quiet`` is
    whether everything said has been heard and the frequency is free;
    ``fresh`` reads one variable now (None for no answer); ``references``
    resolves ``$qnh`` and the rest (:data:`checklist_files.REFERENCES`),
    with the figure the pilot said for ``$said``. :meth:`hear` and
    :meth:`start` may be called from any thread; everything happens on
    :meth:`tick`, on the situation loop, which is also the only thread
    that reads the simulator.
    """

    def __init__(self, say, quiet=None, fresh=None, references=None,
                 clock=time.monotonic, free=None, settle_s: float = 0.0,
                 on_clear=None):
        self.say_line = say
        self.quiet = quiet or (lambda: True)
        # Whether an unprompted offer may be made: nobody else in the
        # aeroplane has anything still to say. An offer yields to all of
        # it, where a checklist the pilot asked for only waits its turn.
        self.free = free or self.quiet
        self.settle_s = settle_s
        self._on_clear = on_clear
        # The timing, the module's figures until configure() is handed the
        # settings (immersion.first_officer).
        self.answer_wait_s = ANSWER_WAIT_S
        self.resume_after_s = RESUME_AFTER_S
        self.offer_every_s = OFFER_EVERY_S
        self.offer_answer_s = OFFER_ANSWER_S
        self.offer_after_talk_s = OFFER_AFTER_TALK_S
        self.offer_floor_agl = OFFER_FLOOR_AGL
        # Whether offers are made at all: not while the pilot has asked for
        # a quiet cockpit, or callouts only.
        self.offers = True
        # Strict verification means an expected control the simulator does
        # not answer is unverified, not agreement. It may still be left
        # open after the objection flow; it is never silently passed.
        self.strict_verification = True
        # The model advisor (meridianatc.llm.decisions): which fitting
        # checklist to offer, or none yet. It proposes among the ones the
        # fits table already named; it cannot offer one that does not fit.
        self.advisor = None
        # The simulator's title for the aeroplane, for the mismatch rows a
        # study-level add-on's type file is built from.
        self.aircraft_title = ""
        self.fresh = fresh
        self.references = references or (lambda name, said=None: None)
        self.clock = clock
        self._lock = threading.RLock()
        self._inbox: list[tuple[str, object]] = []
        self.begin(None)

    # ------------------------------------------------------------------
    # the flight
    # ------------------------------------------------------------------

    def _notify_clear(self) -> None:
        cb = self._on_clear
        if cb is not None:
            try:
                cb()
            except Exception:
                log.debug("checklist clear callback failed", exc_info=True)

    def begin(self, book: Book | None, rules: str = "vfr",
              language: str = "en", advisor=None) -> None:
        """A new flight: nothing done, nothing offered."""
        with self._lock:
            self.book = book
            self.rules = rules
            self.language = language if language in CHECKLIST_WORDS else "en"
            self.advisor = advisor
            self.done: set[str] = set()
            # The items left open when each card ended. Gates use this to
            # distinguish a clean completion from one the crew carried on
            # through or skipped.
            self.open_items: dict[str, list[str]] = {}
            self.open_item_refs: dict[str, list[int]] = {}
            self.open_item_reconcile: dict[str, list[bool]] = {}
            self._run: _Run | None = None
            self._manual_run = False
            self._state = None
            self._offered: set[str] = set()
            self._offer: tuple[str, float] | None = None
            self._last_offer: float | None = None
            self._talked_at: float | None = None
            self._withheld: set[tuple[str, str]] = set()
            self._checklist_pick: tuple | None = None
            self._level_since = 0.0
            self._paused_at: float | None = None
            self._begun_at = self.clock()
            self._inbox.clear()

    def use(self, book: Book | None, rules: str | None = None,
            language: str | None = None) -> None:
        """The same flight with the files read again, a rules change (a VFR
        flight picking up an IFR clearance), or the crew's language."""
        with self._lock:
            new_rules = rules or self.rules
            invalid: set[str] = set()
            if book is not self.book or new_rules != self.rules:
                old = self.book.for_rules(self.rules) if self.book else {}
                new = book.for_rules(new_rules) if book else {}
                invalid = {name for name in old if name not in new or old[name] != new[name]
                           or old[name].for_rules(self.rules) != new[name].for_rules(new_rules)}
            self.book = book
            self.rules = new_rules
            if language in CHECKLIST_WORDS:
                self.language = language
        if invalid:
            self.invalidate(invalid)

    def invalidate(self, names: set[str]) -> None:
        """Retire obsolete cards and their queued work, keeping all other history."""
        if not names:
            return
        cleared = False
        with self._lock:
            self.done.difference_update(names)
            for name in names:
                self.open_items.pop(name, None)
                self.open_item_refs.pop(name, None)
                self.open_item_reconcile.pop(name, None)
            self._offered.difference_update(names)
            if self._offer and self._offer[0] in names:
                self._offer = None
            obsolete = self.running in names
            if obsolete:
                self._run = None
                self._manual_run = False
                cleared = True
            self._inbox = [
                (kind, value) for kind, value in self._inbox
                if not (kind in ('start', 'manual_start') and value in names)
                and not (obsolete and kind in ('fo_answer', 'heard'))
            ]
        if cleared:
            self._notify_clear()

    def configure(self, settings) -> None:
        """Take the timing from ``immersion.first_officer``."""
        with self._lock:
            for name, attr in (("answer_wait_s", "answer_wait_s"),
                               ("resume_after_s", "resume_after_s"),
                               ("offer_every_s", "offer_every_s"),
                               ("offer_answer_s", "offer_answer_s"),
                               ("offer_after_talk_s", "offer_after_talk_s"),
                               ("offer_settle_s", "settle_s"),
                               ("offer_floor_agl_ft", "offer_floor_agl")):
                value = getattr(settings, name, None)
                if value is not None:
                    setattr(self, attr, float(value))
            strict = getattr(settings, "strict_verification", None)
            if strict is not None:
                self.strict_verification = bool(strict)

    @property
    def current_item(self) -> str:
        """The English challenge of the item waiting, or ""."""
        with self._lock:
            run = self._run
            if run is None or run.index >= len(run.items):
                return ""
            return run.item.challenge_in("en")

    def pending(self):
        """(item, run state) of what the checklist is on, for a flying FO.

        The autonomous first officer does the item itself rather than wait
        for a pilot who is not there: ``item`` is whose check it is (None
        with no run), the state is ``queued``/``waiting``/``held`` --
        queued is still being said, held is a checklist that stalled on an
        objection or a silence and wants a "continue".
        """
        with self._lock:
            run = self._run
            if run is None or run.index >= len(run.items):
                return None, ""
            return run.item, run.state

    def fo_answer(self, value: float | None = None) -> bool:
        """Answer the item as the first officer flying would.

        The answer kinds are the item's own accept list, so the runner's
        verification is exactly what a pilot's spoken answer gets: the
        simulator is asked, a disagreement is objected to, and an item the
        aeroplane cannot satisfy is left open -- never waved through.
        ``value`` is the figure a ``$said`` check resolves, where one is
        wanted. False when nothing is running.
        """
        with self._lock:
            run = self._run
            if run is None:
                return False
            idx = run.index
            if idx >= len(run.items):
                return False
            said = ip.Said(who=ip.FIRST_OFFICER, what=ip.ANSWER,
                           answers=tuple(run.items[idx].accept), value=value)
            self._inbox.append(('fo_answer', (run, idx, said)))
            return True

    def drop(self) -> None:
        """Stop the checklist in hand without a word."""
        with self._lock:
            had_run = self._run is not None
            if had_run:
                self._note("dropped", self._run)
            self._run = None
            self._offer = None
            self._manual_run = False
            self._inbox.clear()
        if had_run:
            self._notify_clear()

    @property
    def has_work(self) -> bool:
        """True when a checklist is active or a start command is queued."""
        with self._lock:
            return self._run is not None or bool(self._inbox)

    def pause(self) -> None:
        """The simulator is paused: the wait for an answer stops with it."""
        with self._lock:
            if self._paused_at is None:
                self._paused_at = self.clock()

    @property
    def running(self) -> str:
        with self._lock:
            return self._run.checklist.name if self._run else ""

    @property
    def waiting(self) -> bool:
        """Whether the first officer is waiting for the pilot."""
        with self._lock:
            return self._run is not None

    @property
    def offering(self) -> str:
        """The checklist just offered and not yet answered, or ""."""
        with self._lock:
            if self._offer is None or self._run is not None:
                return ""
            name, at = self._offer
            return name if self.clock() - at < self.offer_answer_s else ""

    def titles(self) -> dict[str, tuple[str, ...]]:
        """Every checklist's titles, for the interphone to match names on."""
        with self._lock:
            if self.book is None:
                return {}
            return {name: tuple(c.title.values()) for name, c in
                    self.book.for_rules(self.rules).items()}

    # ------------------------------------------------------------------
    # what the pilot says / REST API controls
    # ------------------------------------------------------------------

    def spoken_to(self) -> None:
        """The pilot spoke to the first officer about something else."""
        with self._lock:
            self._talked_at = self.clock()

    @property
    def manual_run(self) -> bool:
        with self._lock:
            return self._manual_run or any(kind == 'manual_start' for kind, _ in self._inbox)

    def start(self, name: str, *, manual: bool = False) -> None:
        with self._lock:
            self._inbox.append(('manual_start' if manual else 'start', name))

    def confirm(self, value: float | None = None) -> bool:
        """Advance or confirm the current checklist item from UI/API."""
        with self._lock:
            run = self._run
            if run is None:
                return False
            if run.state == HELD:
                self._inbox.append(("heard", ip.Said(who=ip.FIRST_OFFICER, what=ip.CONTINUE)))
                return True
            idx = run.index
            if idx >= len(run.items):
                return False
            self._inbox.append(("heard", ip.Said(
                who=ip.FIRST_OFFICER, what=ip.ANSWER,
                answers=tuple(run.items[idx].accept), value=value)))
            return True

    def skip(self) -> bool:
        """Skip the current checklist item from UI/API."""
        with self._lock:
            if self._run is None:
                return False
            self._inbox.append(("heard", ip.Said(who=ip.FIRST_OFFICER, what=ip.SKIP)))
            return True

    def cancel(self) -> bool:
        """Cancel the running checklist cleanly."""
        was_active = self.has_work
        self.drop()
        return was_active

    def reset(self) -> None:
        """Drop any running checklist and clear completed/offered history."""
        with self._lock:
            self.done.clear()
            self.open_items.clear()
            self.open_item_refs.clear()
            self.open_item_reconcile.clear()
            self._offered.clear()
            self._withheld.clear()
            self._last_offer = None
            self._talked_at = None
            self._checklist_pick = None
            self._level_since = 0.0
        self.drop()

    def snapshot(self, state=None) -> dict:
        """Serializable view of loaded checklists, live check status, and active run."""
        with self._lock:
            probe_state = state if state is not None else self._state
            book = self.book
            cards = book.for_rules(self.rules) if book is not None else {}
            ordered = [name for name in STANDARD_CHECKLISTS if name in cards] + [
                name for name in cards if name not in STANDARD_CHECKLISTS
            ]
            checklists_out = []
            for name in ordered:
                cl = cards[name]
                items_out = []
                for item in cl.for_rules(self.rules):
                    checks_out = []
                    verified = None
                    if item.checks:
                        all_ok = True
                        any_checked = False
                        unavailable = tuple(getattr(probe_state, "unavailable", ()) or ())
                        for chk in item.checks:
                            expected = self._expected(chk)
                            ok = None
                            actual = None
                            slots = [slot for slot in _engine_vars(chk.var)
                                     if slot not in unavailable]
                            if (probe_state is not None
                                    and expected is not None
                                    and slots):
                                ok, actual = _engine_check(probe_state, chk, expected)
                                if any(getattr(probe_state, slot, None) is not None for slot in slots):
                                    any_checked = True
                                    if not ok:
                                        all_ok = False
                            checks_out.append({
                                "var": chk.var,
                                "op": chk.op,
                                "value": chk.value,
                                "expected": expected,
                                "actual": actual,
                                "ok": ok,
                            })
                        verified = all_ok if any_checked else None
                    items_out.append({
                        "challenge": item.challenge_in(self.language),
                        "response": item.response_in(self.language),
                        "accept": list(item.accept),
                        "rules": item.rules,
                        "checks": checks_out,
                        "verified": verified,
                        "note": item.note,
                        "execution": item.execution,
                    })
                checklists_out.append({
                    "name": name,
                    "title": cl.title_in(self.language),
                    "origin": cl.origin,
                    "done": name in self.done,
                    "open": list(self.open_items.get(name, ())),
                    "active": self._run is not None and self._run.checklist.name == name,
                    "items": items_out,
                })

            run = self._run
            active_out = None
            if run is not None:
                idx = run.index
                cur = run.items[idx] if idx < len(run.items) else None
                active_out = {
                    "name": run.checklist.name,
                    "title": run.checklist.title_in(self.language),
                    "state": run.state,
                    "index": idx,
                    "total": len(run.items),
                    "open": list(run.open),
                    "disagreed": bool(run.disagreed),
                    "objected": bool(run.objected),
                    "challenge": cur.challenge_in(self.language) if cur else "",
                    "response": cur.response_in(self.language) if cur else "",
                }

            return {
                "rules": self.rules,
                "language": self.language,
                "book_class": book.aircraft_class if book else "",
                "book_type": book.type_code if book else "",
                "files": list(book.files) if book else [],
                "unchecked": sorted(book.unchecked) if book else [],
                "done": sorted(self.done),
                "open_items": {name: list(items)
                               for name, items in self.open_items.items()},
                "offering": self.offering,
                "active": active_out,
                "checklists": checklists_out,
            }

    def hear(self, said) -> bool:
        """Something the pilot said to the first officer. False for an
        address the checklists have nothing to do with, which the crew
        answer on their own ("go ahead")."""
        with self._lock:
            if said.what == ip.ATTENTION and self._run is None:
                return False
            self._inbox.append(("heard", said))
            return True

    # ------------------------------------------------------------------
    # one pass of the situation loop
    # ------------------------------------------------------------------

    def tick(self, state, session=None, phase: Phase | None = None,
             height_ft: float | None = None) -> None:
        with self._lock:
            now = self.clock()
            self._state = state
            self._reconcile_open_items()
            if self._paused_at is not None:
                gap = now - self._paused_at
                self._paused_at = None
                if self._run is not None:
                    self._run.since += gap
                    if self._run.quiet_since:
                        self._run.quiet_since += gap
                # Every checklist clock is aeroplane time, not wall-clock time:
                # an offer answered after a ten-minute menu pause has not been
                # standing unanswered for ten minutes, nor has the cruise been
                # level while nothing was flying.
                for attr in ("_last_offer", "_talked_at", "_begun_at",
                             "_level_since"):
                    value = getattr(self, attr, None)
                    # ``_level_since`` uses 0 as its empty sentinel; the others
                    # use None, where 0 is still a legitimate test/manual clock.
                    should_shift = bool(value) if attr == "_level_since" \
                        else value is not None
                    if should_shift:
                        setattr(self, attr, value + gap)
                if self._offer is not None:
                    self._offer = (self._offer[0], self._offer[1] + gap)
                if self._checklist_pick is not None:
                    signature, picked, picked_at = self._checklist_pick
                    self._checklist_pick = (signature, picked, picked_at + gap)
            inbox, self._inbox = self._inbox, []
            for kind, what in inbox:
                if kind in ('start', 'manual_start'):
                    self._talked_at = now
                    self._start(str(what or ''), now, manual=kind == 'manual_start')
                elif kind == 'fo_answer':
                    target, index, said = what
                    if target is self._run and target.index == index and not self._manual_run:
                        self._talked_at = now
                        self._heard(said, now)
                else:
                    self._talked_at = now
                    self._heard(what, now)

            run = self._run
            if run is None:
                phase = phase or getattr(session, "phase", None)
                if phase is not None:
                    height = (height_ft if height_ft is not None
                              else getattr(state, "altitude_agl_ft", 0.0))
                    self._maybe_offer(state, phase, height or 0.0,
                                      getattr(session, "pattern_leg", ""), now)
                return
            self._step(run, now)
            # What was said on this pass and has already been heard starts its
            # wait now, not on the next pass.
            run = self._run
            if run is not None and run.state == QUEUED and self._is_quiet():
                self._heard_it(run, now)

    @staticmethod
    def _heard_it(run: _Run, now: float) -> None:
        run.state, run.since = WAITING, now
        run.interrupted, run.quiet_since = False, 0.0

    def _step(self, run: _Run, now: float) -> None:
        if run.state == HELD:
            return
        quiet = self._is_quiet()
        if run.state == QUEUED:
            if not quiet:
                return
            self._heard_it(run, now)
        if run.disagreed and self._agrees_now(run.item):
            self._note("put right", run)
            self._advance(run, now)
            return
        if not quiet:
            if not run.interrupted:
                self._note("interrupted", run, why="the frequency or the "
                           "cabin speaker is busy")
            run.interrupted, run.quiet_since = True, 0.0
            return
        if run.interrupted:
            if not run.quiet_since:
                run.quiet_since = now
                return
            if now - run.quiet_since < self.resume_after_s:
                return
            run.interrupted = False
            self._read(run, why="read again after the radio")
            return
        if now - run.since >= self.answer_wait_s:
            if not run.repeated and not run.objected:
                run.repeated = True
                self._read(run, why="no answer")
            else:
                self._hold(run, "no answer")

    # ------------------------------------------------------------------

    def _is_quiet(self) -> bool:
        try:
            return bool(self.quiet())
        except Exception:
            log.debug("could not tell whether the radio is quiet",
                      exc_info=True)
            return True

    def _words(self) -> dict[str, str]:
        return CHECKLIST_WORDS.get(self.language, CHECKLIST_WORDS["en"])

    def _title(self, checklist_or_name) -> tuple[str, str]:
        if isinstance(checklist_or_name, Checklist):
            title = checklist_or_name.title_in(self.language)
        else:
            title = str(checklist_or_name).replace("_", " ")
        return title, title[:1].upper() + title[1:]

    def _say(self, key: str, **values) -> None:
        text = self._words()[key].format(**values)
        try:
            self.say_line(text)
        except Exception:
            log.debug("the first officer could not say %r", text,
                      exc_info=True)

    def _note(self, event: str, run: _Run | None = None, **fields) -> None:
        if run is not None:
            fields.setdefault("checklist", run.checklist.name)
            if run.index < len(run.items):
                fields.setdefault("item", run.item.challenge_in("en"))
        CREW.write("checklist", event=event, **fields)

    # -- starting, reading, moving on ------------------------------------

    def _start(self, name: str, now: float, *, manual: bool = False) -> None:
        book = self.book.for_rules(self.rules) if self.book else {}
        if not name:
            self._say("which")
            self._note("unknown", why="no checklist named")
            return
        checklist = book.get(name)
        if checklist is None:
            title, Title = self._title(name)
            self._say("none", title=title, Title=Title)
            self._note("unknown", checklist=name,
                       why=f"this aeroplane's {self.rules.upper()} "
                           "checklists have none by that name")
            return
        if self._run is not None and self._run.checklist.name != name:
            self._note("abandoned", self._run, why=f"{name} was asked for")
        self._manual_run = manual
        self.done.discard(name)
        self._offered.add(name)
        self._offer = None
        title, Title = self._title(checklist)
        self._say("start", title=title, Title=Title)
        items = checklist.for_rules(self.rules)
        self._run = _Run(checklist, items)
        self._note("start", self._run, rules=self.rules,
                   items=len(items), origin=checklist.origin)
        if not items:
            self._complete(self._run)
            return
        self._read(self._run, why="the first item")

    def _read(self, run: _Run, why: str) -> None:
        text = run.item.challenge_in(self.language).strip()
        if text[-1:] not in ".?!":
            text += "."
        try:
            self.say_line(text)
        except Exception:
            log.debug("the first officer could not say %r", text,
                      exc_info=True)
        run.state = QUEUED
        self._note("read", run, why=why, index=run.index + 1)

    def _advance(self, run: _Run, now: float) -> None:
        run.index += 1
        run.repeated = run.objected = run.disagreed = False
        run.interrupted = False
        if run.index >= len(run.items):
            self._complete(run)
        else:
            self._read(run, why="the next item")

    def _complete(self, run: _Run) -> None:
        title, Title = self._title(run.checklist)
        n = len(run.open)
        if n:
            words = self._words()
            spoken = (words["open_one"] if n == 1 else words["open_many"]
                      .format(n=self._digits(n) if n > 9 else
                              self._count(n)))
            self._say("complete_open", title=title, Title=Title, open=spoken)
        else:
            self._say("complete", title=title, Title=Title)
        self.done.add(run.checklist.name)
        if run.open:
            self.open_items[run.checklist.name] = list(run.open)
            self.open_item_refs[run.checklist.name] = list(run.open_indices)
            self.open_item_reconcile[run.checklist.name] = list(run.open_reconcile)
        else:
            self.open_items.pop(run.checklist.name, None)
            self.open_item_refs.pop(run.checklist.name, None)
            self.open_item_reconcile.pop(run.checklist.name, None)
        self._note("complete", run, open=list(run.open))
        self._run = None
        self._manual_run = False

    def _hold(self, run: _Run, why: str) -> None:
        self._say("holding")
        run.state = HELD
        self._note("held", run, why=why)

    def _open(self, run: _Run, why: str) -> None:
        run.open.append(run.item.challenge_in("en"))
        run.open_indices.append(run.index)
        run.open_reconcile.append(why == "the aeroplane still disagrees")
        self._note("open", run, why=why)

    # -- what was heard ----------------------------------------------------

    def _heard(self, said, now: float) -> None:
        what = said.what
        self._note("heard", self._run, what=what,
                   answers=list(getattr(said, "answers", ()) or ()),
                   value=getattr(said, "value", None),
                   text=getattr(said, "text", ""))
        if what == ip.ACCEPT:
            if self.offering:
                self._start(self.offering, now, manual=True)
            return
        if what == ip.DECLINE:
            if self._offer is not None:
                self._note("declined", checklist=self._offer[0])
            self._offer = None
            return
        if what == ip.CHECKLIST:
            self._start(getattr(said, "checklist", ""), now, manual=True)
            return
        run = self._run
        if run is None:
            if what != ip.ATTENTION:
                self._say("not_running")
            return
        if what == ip.HOLD:
            self._hold(run, "the pilot asked")
        elif what == ip.CONTINUE:
            if run.state == HELD:
                run.repeated = False
                self._note("resumed", run)
                self._read(run, why="continued")
            else:
                self._open(run, "the pilot carried on")
                self._advance(run, now)
        elif what == ip.SKIP:
            self._open(run, "skipped")
            self._advance(run, now)
        elif what in (ip.SAY_AGAIN, ip.ATTENTION):
            self._read(run, why="the pilot asked again")
        elif what == ip.FROM_THE_TOP:
            run.index, run.open = 0, []
            run.open_indices, run.open_reconcile = [], []
            run.repeated = run.objected = run.disagreed = False
            self._read(run, why="from the top")
        elif what == ip.ANSWER:
            self._answer(run, said, now)

    def _answer(self, run: _Run, said, now: float) -> None:
        item = run.item
        kinds = tuple(getattr(said, "answers", ()) or ())
        if run.state == HELD:
            run.state = WAITING
        accepted = "check" in kinds or any(k in item.accept for k in kinds)
        if not accepted:
            if run.objected:
                self._open(run, f"answered {', '.join(kinds)}")
                self._advance(run, now)
                return
            run.objected = True
            challenge = item.challenge_in(self.language).rstrip(".!? ")
            self._say("expected", challenge=challenge,
                      response=item.response_in(self.language))
            run.state = QUEUED
            self._note("objected", run, why="not the response",
                       answers=list(kinds),
                       expected=item.response_in("en"))
            return
        verdict, actual, expected, fresh, check = self._verify(item, said)
        if verdict is False:
            # Every one, objected to or not: the list of what a study-level
            # add-on does not publish grows from these
            # (meridianatc/atc/checklists/types/).
            self._note("mismatch", run, var=check.var, read=actual,
                       expected=expected, answer=list(kinds),
                       value=getattr(said, "value", None),
                       title=self.aircraft_title)
            if run.objected:
                self._open(run, "the aeroplane still disagrees")
                self._advance(run, now)
                return
            run.objected = run.disagreed = True
            self._say_disagreement(item, check, actual, expected)
            run.state = QUEUED
            self._note("objected", run, var=check.var, actual=actual,
                       expected=expected, fresh=fresh)
            return
        self._note("accepted", run, verified=verdict,
                   actual=actual if verdict is not None else None)
        self._advance(run, now)

    # -- the aeroplane -------------------------------------------------

    def _expected(self, check: Check, said_value=None):
        value = check.value
        if isinstance(value, str) and value.startswith("$"):
            try:
                return self.references(value, said_value)
            except Exception:
                log.debug("could not resolve %s", value, exc_info=True)
                return None
        return value

    def _verify(self, item: Item, said):
        """(agrees, actual, expected, read again, check): agrees is None
        when nothing could be checked. In strict verification an absent
        simulator answer is not agreement: the item disagrees until the
        objection flow leaves it open. Every condition of a multi-switch
        item must hold on every engine the aircraft should report."""
        said_value = getattr(said, "value", None)
        unavailable = tuple(getattr(self._state, "unavailable", ()) or ())
        verified = False
        strict = bool(getattr(self, "strict_verification", False))
        for check in item.checks:
            expected = self._expected(check, said_value)
            if expected is None:
                self._note("unchecked", self._run, var=check.var,
                           why=f"nothing to check {check.value} against")
                if strict and not getattr(check, "optional_reference", False):
                    return False, None, expected, False, check
                continue
            if strict:
                slots = _reported_slots(self._state, check.var,
                                        getattr(check, "engine", None))
                if not slots:
                    self._note("unchecked", self._run, var=check.var,
                               why="the simulator does not report this variable")
                    return False, None, expected, False, check
                re_read_any = False
                bad = (None, None)
                for name in slots:
                    value = getattr(self._state, name, None)
                    if value is None or not holds(check, value, expected):
                        fresh_value = None
                        if self.fresh is not None:
                            try:
                                fresh_value = self.fresh(name)
                            except Exception:
                                log.debug("could not read %s again", name,
                                          exc_info=True)
                                fresh_value = None
                        if fresh_value is not None:
                            re_read_any = True
                            value = fresh_value
                    if value is None or not holds(check, value, expected):
                        bad = (name, value)
                        break
                if bad[0] is not None:
                    return False, bad[1], expected, re_read_any, check
                verified = True
                continue
            slots = [name for name in _engine_vars(check.var)
                     if name not in unavailable]
            if not slots:
                self._note("unchecked", self._run, var=check.var,
                           why="the simulator does not report this variable")
                continue
            ok, actual = _engine_check(self._state, check, expected)
            if ok:
                if any(getattr(self._state, name, None) is not None for name in slots):
                    verified = True
                else:
                    self._note("unchecked", self._run, var=check.var,
                               why="the simulator does not report this variable")
                continue
            # The state disagrees somewhere. Before saying so, re-read every
            # reported slot on its own so a missing/None read on engine 2+
            # never gets cleared by engine 1 passing.
            failed_slots = [
                (name, getattr(self._state, name, None))
                for name in slots
                if not holds(check, getattr(self._state, name, None), expected)
            ]
            fresh_failed = []
            re_read_any = False
            if self.fresh is not None:
                for name, stale_val in failed_slots:
                    if stale_val is None:
                        continue
                    try:
                        value = self.fresh(name)
                    except Exception:
                        log.debug("could not read %s again", name,
                                  exc_info=True)
                        value = None
                    if value is not None:
                        re_read_any = True
                        if not holds(check, value, expected):
                            fresh_failed.append(value)
                    else:
                        fresh_failed.append(stale_val)
            if fresh_failed:
                return False, fresh_failed[0], expected, re_read_any, check
            if not re_read_any:
                if actual is not None:
                    return False, actual, expected, False, check
                self._note("unchecked", self._run, var=check.var, stale=actual,
                           why="the simulator gave no answer when read again")
                continue
            # The re-read cleared every failed slot; the rest still stand.
            verified = True
        return (True if verified else None), None, None, False, None

    def _agrees_now(self, item: Item) -> bool:
        unavailable = tuple(getattr(self._state, "unavailable", ()) or ())
        strict = bool(getattr(self, "strict_verification", False))
        verified = False
        for check in item.checks:
            expected = self._expected(check)
            if expected is None:
                continue
            if strict:
                slots = _reported_slots(self._state, check.var,
                                        getattr(check, "engine", None))
                if not slots:
                    return False
                for name in slots:
                    value = getattr(self._state, name, None)
                    if value is None or not holds(check, value, expected):
                        return False
                verified = True
                continue
            slots = [name for name in _engine_vars(check.var)
                     if name not in unavailable]
            if not slots:
                continue
            ok, actual = _engine_check(self._state, check, expected)
            if actual is None:
                continue
            if not ok:
                return False
            verified = True
        return verified

    def _reconcile_open_items(self) -> None:
        """Close completed-card items once the aeroplane physically agrees.

        A procedural switch can be correct only later in the card (ignition
        ON, then OFF at starter cut). The open entry therefore keeps the
        exact row index; checking every same-named row would mistake the
        earlier transient position for the later one. Only rows left open
        because the aeroplane disagreed can reconcile this way; skipped or
        waved-off rows and rows with no verifiable check stay open rather
        than being wished away.
        """
        if not self.open_items or self._state is None or self.book is None:
            return
        try:
            cards = self.book.for_rules(self.rules)
        except Exception:
            return
        for name, labels in list(self.open_items.items()):
            refs = list(self.open_item_refs.get(name, ()))
            reconcile = list(self.open_item_reconcile.get(name, ()))
            checklist = cards.get(name)
            if checklist is None or len(refs) != len(labels) \
                    or len(reconcile) != len(labels):
                continue
            items = checklist.for_rules(self.rules)
            keep_labels: list[str] = []
            keep_refs: list[int] = []
            keep_reconcile: list[bool] = []
            for label, index, may_reconcile in zip(
                    labels, refs, reconcile, strict=False):
                if may_reconcile and 0 <= index < len(items) \
                        and self._agrees_now(items[index]):
                    CREW.write("checklist", event="open_put_right",
                               checklist=name, item=label, index=index + 1)
                    continue
                keep_labels.append(label)
                keep_refs.append(index)
                keep_reconcile.append(may_reconcile)
            if keep_labels:
                self.open_items[name] = keep_labels
                self.open_item_refs[name] = keep_refs
                self.open_item_reconcile[name] = keep_reconcile
            else:
                self.open_items.pop(name, None)
                self.open_item_refs.pop(name, None)
                self.open_item_reconcile.pop(name, None)

    def _digits(self, value) -> str:
        table = CHECKLIST_DIGITS.get(self.language, CHECKLIST_DIGITS["en"])
        out = []
        for ch in str(value):
            if ch.isdigit():
                out.append(table[int(ch)])
            elif ch == ".":
                out.append(self._words()["decimal"])
        return " ".join(out)

    def _count(self, n: int) -> str:
        return CHECKLIST_DIGITS.get(self.language, CHECKLIST_DIGITS["en"])[n]

    def _say_disagreement(self, item: Item, check, actual, expected) -> None:
        var = check.var
        challenge = item.challenge_in(self.language).rstrip(".!? ")
        states = CHECKLIST_STATES.get(self.language, CHECKLIST_STATES["en"])
        if var == "flaps_index":
            try:
                flaps = int(round(float(actual)))
            except (TypeError, ValueError):
                self._say("show_value", challenge=challenge, value=str(actual))
                return
            if flaps == 0:
                self._say("flaps_up", challenge=challenge)
            else:
                self._say("flaps_at", challenge=challenge,
                          value=self._digits(flaps))
            return
        if var == "transponder_state":
            names = states.get("transponder_state",
                               CHECKLIST_STATES["en"]["transponder_state"])
            try:
                index = int(actual)
            except (TypeError, ValueError):
                index = -1
            spoken = names[index] if 0 <= index < len(names) else str(actual)
            self._say("show_value", challenge=challenge, value=spoken)
            return
        if var == "fuel_selector":
            try:
                on = float(actual) != 0.0
            except (TypeError, ValueError):
                on = str(actual).strip().lower() not in ("", "0", "off", "none")
            pair = states.get(var) or states["switch"]
            self._say("show_state", challenge=challenge,
                      state=pair[0 if on else 1])
            return
        if isinstance(actual, bool):
            pair = states.get(var) or states["switch"]
            self._say("show_state", challenge=challenge,
                      state=pair[0 if actual else 1])
            return
        if var == "kohlsman_hpa":
            try:
                inches = isinstance(expected, (int, float)) and (
                    float(expected) < 100.0 or float(expected) > 2000.0)
                figure = (round(float(actual) / HPA_PER_INHG * 100) if inches
                          else round(float(actual)))
                self._say("show_value", challenge=challenge,
                          value=self._digits(figure))
            except (TypeError, ValueError):
                self._say("show_value", challenge=challenge, value=str(actual))
            return
        if var == "mixture_pct":
            try:
                spoken = self._words()["percent"].format(
                    value=self._digits(int(round(float(actual)))))
            except (TypeError, ValueError):
                spoken = str(actual)
            self._say("show_value", challenge=challenge, value=spoken)
            return
        if var.startswith("com"):
            try:
                figure = f"{float(actual):.3f}".rstrip("0").rstrip(".")
                spoken = self._digits(figure)
            except (TypeError, ValueError):
                spoken = str(actual)
            self._say("show_value", challenge=challenge, value=spoken)
            return
        if var == "transponder_code":
            try:
                code_str = str(int(round(float(actual))))
            except (TypeError, ValueError):
                code_str = str(actual).strip()
            self._say("show_value", challenge=challenge,
                      value=self._digits(code_str.zfill(4)))
            return
        try:
            figure = int(round(float(actual)))
            spoken = self._digits(figure)
        except (TypeError, ValueError):
            spoken = str(actual)
        self._say("show_value", challenge=challenge, value=spoken)

    # -- offers ----------------------------------------------------------

    def _fitting(self, state, phase: Phase, height: float, leg: str) -> list:
        """Every checklist this moment belongs to, in standard order."""
        speed = getattr(state, "ground_speed_kt", 0.0) or 0.0
        engines = bool(getattr(state, "engines_running", False))
        level = abs(getattr(state, "vertical_speed_fpm", 0.0) or 0.0) < 300
        now = self.clock()
        if phase is Phase.ENROUTE and level:
            self._level_since = self._level_since or now
        else:
            self._level_since = 0.0
        fits = {
            "preflight": phase in (Phase.PREFLIGHT, Phase.CLEARED)
            and not engines,
            "before_start": phase in (Phase.PREFLIGHT, Phase.CLEARED)
            and not engines,
            "engine_start": phase in (Phase.PREFLIGHT, Phase.CLEARED,
                                      Phase.PUSHBACK)
            and not engines,
            "after_start": phase in (Phase.PREFLIGHT, Phase.CLEARED,
                                     Phase.PUSHBACK, Phase.TAXI_OUT)
            and engines and speed < 1.0,
            "taxi": phase is Phase.TAXI_OUT and speed > 3.0,
            "before_takeoff": phase is Phase.HOLDING_SHORT,
            "takeoff": phase in (Phase.LINED_UP, Phase.TAKEOFF)
            and height < 1000.0,
            # A fast climber is through TAKEOFF and DEPARTURE and into
            # ENROUTE inside a thousand feet; the after-takeoff items are
            # still the ones this moment belongs to.
            "after_takeoff": (phase in (Phase.TAKEOFF, Phase.DEPARTURE)
                              and height >= 1000.0)
            or (phase is Phase.ENROUTE and height < 3000.0),
            "cruise": bool(self._level_since)
            and now - self._level_since >= LEVEL_FOR_CRUISE_S,
            "descent": phase is Phase.DESCENT,
            "approach": phase is Phase.APPROACH and height >= 2000.0,
            "before_landing": (phase is Phase.APPROACH and height < 2000.0)
            or (leg or "").lower() == "downwind",
            "landing": phase is Phase.LANDING,
            "after_landing": phase is Phase.TAXI_IN,
            "shutdown": phase is Phase.PARKED,
        }
        have = self.book.for_rules(self.rules) if self.book else {}
        return [name for name in STANDARD_CHECKLISTS
                if (fits.get(name) and name in have
                    and name not in self.done
                    and name not in self._offered)]

    def _fits(self, state, phase: Phase, height: float, leg: str) -> str:
        """The first fitting checklist this moment belongs to, if one does."""
        fitting = self._fitting(state, phase, height, leg)
        return fitting[0] if fitting else ""

    def _advised_checklist(self, names: list[str], phase: Phase,
                           height: float, now: float) -> str:
        """Which of the fitting checklists to offer, or "" to hold off.

        The fits table enumerates what the moment belongs to; an advisor
        may pick among them, or say none are worth offering yet. Without
        one -- or whenever it has no answer -- the first in order is
        offered, as it always was.
        """
        if self.advisor is None:
            return names[0]
        if not getattr(self.advisor, "model_available", True):
            # The provider is failing: the first fitting, not a decline
            # cached while it still answered.
            return names[0]
        signature = tuple(names)
        cached = self._checklist_pick
        if (cached is not None and cached[0] == signature
                and now - cached[2] < CHECKLIST_REASK_S):
            picked = cached[1]
        else:
            options = [self._title(self.book.checklists[name])[0]
                       for name in names]
            picked = self.advisor.pick(
                "fo_checklist",
                "You are the first officer; the aeroplane is "
                f"{phase.name.lower()}, {int(height)} feet up. Which of "
                "these checklists, if any, do you offer the captain now?",
                options, allow_none=True, default=None, wait_s=1.0)
            self._checklist_pick = (signature, picked, now)
        if picked is None:
            # Model absent, slow, or shadowing: the first fitting, as ever.
            return names[0]
        if picked < 0:
            return ""
        if picked >= len(names):
            # A model index outside the options is no answer at all; it must
            # not crash the checklist offer pass or invent a checklist.
            self._note("advisor_invalid", picked=picked,
                       options=list(names))
            return names[0]
        return names[picked]

    def _withhold(self, name: str, why: str) -> None:
        if (name, why) in self._withheld:
            return
        self._withheld.add((name, why))
        self._note("offer_withheld", checklist=name, why=why)

    def _maybe_offer(self, state, phase: Phase, height: float, leg: str,
                     now: float) -> None:
        if (self.book is None or not self.offers
                or now - self._begun_at < self.settle_s):
            return
        if (self._last_offer is not None
                and now - self._last_offer < self.offer_every_s):
            return
        if (self._talked_at is not None
                and now - self._talked_at < self.offer_after_talk_s):
            return
        names = self._fitting(state, phase, height, leg)
        if not names:
            return
        if phase is Phase.LANDING or (not phase.on_ground
                                      and height < self.offer_floor_agl):
            self._withhold(names[0], "short final, or below "
                                     f"{self.offer_floor_agl:.0f} ft")
            return
        try:
            free = bool(self.free())
        except Exception:
            free = False
        if not free:
            self._withhold(names[0], "the frequency is busy, or somebody "
                                     "else in the aeroplane has something "
                                     "to say")
            return
        name = self._advised_checklist(names, phase, height, now)
        if not name:
            # The advisor said none are worth offering yet: hold off and
            # reconsider no sooner than the next offer's turn.
            self._last_offer = now
            self._note("offer_declined", options=list(names),
                       phase=phase.value)
            return
        title, Title = self._title(self.book.checklists[name])
        self._say("offer", title=title, Title=Title)
        self._offer = (name, now)
        self._offered.add(name)
        self._last_offer = now
        self._note("offered", checklist=name, phase=phase.value,
                   height_ft=round(height))


__all__ = ["ANSWER_WAIT_S", "ChecklistRunner", "OFFER_EVERY_S",
           "OFFER_FLOOR_AGL", "OFFER_SETTLE_S", "RESUME_AFTER_S", "holds"]
