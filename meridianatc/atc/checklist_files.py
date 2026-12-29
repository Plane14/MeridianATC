"""The first officer's checklists, as files a pilot can write.

The flows for each class of aeroplane (``aircraft_class.CLASSES``) ship in
``meridianatc/atc/checklists/<class>.json``. A pilot's own go in the data root,
``data/checklists/<ICAO type>.json`` for one aeroplane ("C172.json") or
``data/checklists/<class>.json`` for every aeroplane of a class. The format
is documented in ``meridianatc/atc/checklists/README.md``.

What wins, from the bottom up: the shipped class file, the pilot's class
file, the pilot's type file. A file replaces a checklist it names, whole,
and leaves the others alone, so a type file can hold one checklist and still
fly with the class's other ten; a checklist set to ``null`` is removed.
Replacing item by item was the alternative, and a pilot reading their own
file could not then tell what the first officer would actually say.

A study-level add-on drives its own switches rather than the simulator's,
so on a Fenix A320 the landing light can be on in the cockpit and off in
LIGHT LANDING. Those add-ons ship a file in ``checklists/types/``, matched
on the simulator's title (``"match"``, any of the fragments), whose
``"no_check"`` takes the checks off the shipped items for the variables
the add-on does not publish. A pilot's own files come after and may check
them again. Between the shipped class file and the pilot's, so: shipped
class, matched add-on, own class, own type.

The files are read again whenever one has changed (by modification time),
so a file saved in the middle of a session counts at the next checklist,
without a restart. A mistake in a file is reported, never fatal: an item
whose check names a variable the program does not read keeps its words and
loses only its check, and a file that is not JSON is skipped whole -- in
both cases a ``checklist_file`` row in ``logs crew`` says what and where.
"""

from __future__ import annotations

import dataclasses
import json
import logging
import math
import re
import threading
from dataclasses import dataclass, field
from pathlib import Path

from ..paths import data_root
from ..sim.state import AircraftState
from .aircraft_class import CLASSES, canonical_type

log = logging.getLogger(__name__)

SHIPPED = Path(__file__).with_name("checklists")
# The study-level add-ons' files, matched on the simulator's title.
TYPES = SHIPPED / "types"

#: The checklists every class with checklists ships, in the order a flight
#: meets them. A file may add others, which are started by name.
STANDARD_CHECKLISTS = ("preflight", "before_start", "engine_start",
                       "after_start", "taxi", "before_takeoff", "takeoff",
                       "after_takeoff", "cruise", "descent", "approach",
                       "before_landing", "landing", "after_landing",
                       "shutdown")

#: Which flight a checklist or an item belongs to.
RULES = ("any", "vfr", "ifr")

#: How an item's check compares the variable with what it expects.
#:   eq / ne   equal / not equal to ``value``
#:   in        one of the list ``value``
#:   min / max at least / at most ``value``
#:   near      within ``tolerance`` of ``value``
OPERATORS = ("eq", "ne", "in", "min", "max", "near")

#: What ``value`` may name instead of a number: what the controller gave,
#: or what the pilot just answered.
REFERENCES = ("$qnh", "$squawk", "$altitude", "$heading", "$frequency",
              "$runway", "$said")

#: The kinds of answer an item may accept (Phase 1 parses them).
ANSWERS = ("check", "set", "on", "off", "up", "down", "green", "complete",
           "value")

#: The variables a check may name: every field of the aircraft state.
VARIABLES = frozenset(f.name for f in dataclasses.fields(AircraftState))


def own_folder() -> Path:
    return data_root() / "checklists"


@dataclass(frozen=True)
class Check:
    var: str
    op: str = "eq"
    value: object = True
    tolerance: float = 0.0
    #: One engine-side line's engine, or None for an all-engines condition.
    engine: int | None = None
    #: A reference that is simply not applicable when nothing was issued.
    optional_reference: bool = False


@dataclass(frozen=True)
class Item:
    #: What the first officer reads, by language; "en" is the fallback.
    challenge: dict
    #: What a pilot says back, by language: the words the first officer
    #: expects, and what it says itself when the pilot asks for it.
    response: dict
    accept: tuple[str, ...] = ("check",)
    rules: str = "any"
    #: The conditions the aeroplane must agree with; one challenge can
    #: name several switches ("APU generator and bleed"), so the check
    #: is a conjunction. An empty tuple is an answer-only item.
    checks: tuple[Check, ...] = ()
    #: Controls the first officer may move even where the add-on does not
    #: publish the state needed to verify them. These never make an item
    #: pass by themselves; they only keep execution physical rather than
    #: narrated.
    actions: tuple[Check, ...] = ()
    #: Why the item is there, or why it is not sure it belongs.
    note: str = ""
    #: ``verified`` items name simulator state and the first officer may
    #: move the control behind them; ``manual`` items are observational,
    #: outside the simulator's published state, or executable only through
    #: an unverified action rather than a verified switch movement.
    execution: str = "manual"

    @property
    def check(self) -> Check | None:
        """The first condition, or None -- for the callers that only
        need to name a variable (notes, disagreement phrasing)."""
        return self.checks[0] if self.checks else None

    def challenge_in(self, language: str) -> str:
        return _in(self.challenge, language)

    def response_in(self, language: str) -> str:
        return _in(self.response, language)


@dataclass(frozen=True)
class Checklist:
    name: str
    title: dict
    items: tuple[Item, ...]
    rules: str = "any"
    #: The file it came from.
    origin: str = ""

    def title_in(self, language: str) -> str:
        return _in(self.title, language) or self.name.replace("_", " ")

    def for_rules(self, rules: str) -> tuple[Item, ...]:
        """The items for a VFR or an IFR flight."""
        return tuple(i for i in self.items if i.rules in ("any", rules))


@dataclass
class Book:
    """Every checklist for one aeroplane, after the files are merged."""

    aircraft_class: str
    type_code: str
    checklists: dict[str, Checklist] = field(default_factory=dict)
    #: The files that were read, lowest first.
    files: list[str] = field(default_factory=list)
    #: What was wrong in them, one sentence each.
    problems: list[str] = field(default_factory=list)
    #: The variables an add-on's file took the checks off.
    unchecked: frozenset = frozenset()

    def for_rules(self, rules: str) -> dict[str, Checklist]:
        return {name: c for name, c in self.checklists.items()
                if c.rules in ("any", rules)}


def _in(words, language: str) -> str:
    if isinstance(words, str):
        return words
    words = words or {}
    return words.get((language or "en")[:2]) or words.get("en") or ""


def _words(value) -> dict:
    if isinstance(value, str):
        text = value.strip()
        return {"en": text} if text else {}
    if isinstance(value, dict):
        return {k[:2]: v.strip() for k, v in value.items()
                if isinstance(k, str) and k.strip()
                and isinstance(v, str) and v.strip()}
    return {}


def _checks(raw, where: str, problems: list[str]) -> tuple[Check, ...]:
    """One check dict, or a list of them for a step that names several
    switches -- every condition must hold for the item to pass."""
    if raw is None:
        return ()
    if isinstance(raw, list):
        return tuple(c for c in (
            _check(e, f"{where} check {i + 1}", problems)
            for i, e in enumerate(raw)) if c is not None)
    check = _check(raw, where, problems)
    return (check,) if check is not None else ()


def _check(raw, where: str, problems: list[str]) -> Check | None:
    if not isinstance(raw, dict) or "var" not in raw:
        problems.append(f"{where}: a check needs a \"var\"")
        return None
    var, op = str(raw["var"]), str(raw.get("op", "eq"))
    if var not in VARIABLES:
        problems.append(f"{where}: \"{var}\" is not a variable the program "
                        "reads; the item is kept without its check")
        return None
    if op not in OPERATORS:
        problems.append(f"{where}: \"{op}\" is not one of {', '.join(OPERATORS)}")
        return None
    value = raw.get("value", True)
    if isinstance(value, str) and value.startswith("$") \
            and value not in REFERENCES:
        problems.append(f"{where}: \"{value}\" is not one of "
                        f"{', '.join(REFERENCES)}")
        return None
    try:
        tolerance = float(raw.get("tolerance", 0.0))
        if not math.isfinite(tolerance) or tolerance < 0:
            raise ValueError
    except (TypeError, ValueError):
        problems.append(f"{where}: the tolerance must be finite and nonnegative; the check is skipped")
        return None
    if op == "in" and (not isinstance(value, list) or not value
                       or any(isinstance(v, (list, dict)) or v is None
                              for v in value)):
        problems.append(
            f"{where}: an in check needs a nonempty list of simple values")
        return None
    if (op in ("min", "max", "near")
            and not (isinstance(value, str) and value in REFERENCES)
            and (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value))):
        problems.append(f"{where}: {op} needs a finite numeric value or reference")
        return None
    engine = raw.get("engine")
    if engine is not None:
        try:
            engine = int(engine)
            if not 1 <= engine <= 16:
                raise ValueError
        except (TypeError, ValueError):
            problems.append(f"{where}: engine must be an integer from 1 to 16")
            return None
    return Check(var=var, op=op, value=value, tolerance=tolerance,
                 engine=engine,
                 optional_reference=bool(raw.get("optional_reference", False)))


def _rules(value, where: str, problems: list[str]) -> str:
    rules = str(value or "any").lower()
    if rules not in RULES:
        problems.append(f"{where}: rules \"{rules}\" is not any, vfr or ifr")
        return "any"
    return rules


def _item(raw, where: str, problems: list[str]) -> Item | None:
    if not isinstance(raw, dict) or not raw.get("challenge"):
        problems.append(f"{where}: an item needs a \"challenge\"")
        return None
    accept = raw.get("accept") or ["check"]
    if isinstance(accept, str):
        accept = [accept]
    if not isinstance(accept, list) or not all(isinstance(a, str) for a in accept):
        problems.append(f"{where}: accept must be a list of answer names")
        accept = ["check"]
    unknown = [a for a in accept if a not in ANSWERS]
    if unknown:
        problems.append(f"{where}: {', '.join(unknown)} is not an answer "
                        f"({', '.join(ANSWERS)})")
        accept = [a for a in accept if a in ANSWERS] or ["check"]
    challenge, response = _words(raw["challenge"]), _words(raw.get("response", "check"))
    if not challenge.get("en") or not response.get("en"):
        problems.append(f"{where}: challenge and response need English fallback text")
        return None
    checks = _checks(raw.get("check"), where, problems)
    transponder_mode = response.get("en", "").strip().lower()
    # Transponder ON (program state 3) is not ALT reporting (state 4).
    # Older cards accepted both, which let a pre-start ON write satisfy
    # the runway-time ALT item. "ALT OFF" is its own panel position --
    # active without altitude reporting -- not the ALT response.
    if "alt off" in transponder_mode:
        checks = tuple(Check(c.var, "eq", 3, c.tolerance)
                       if c.var == "transponder_state" else c
                       for c in checks)
    elif re.search(r"\balt\b|\baltitude\b|\bmode c\b|\bmode charlie\b|\bta\s*/\s*ra\b|\bta\s+ra\b",
                   transponder_mode):
        checks = tuple(Check(c.var, "eq", 4, c.tolerance)
                       if c.var == "transponder_state" else c
                       for c in checks)
    elif re.search(r"\bon\b|operating", transponder_mode):
        checks = tuple(Check(c.var, "eq", 3, c.tolerance)
                       if c.var == "transponder_state" else c
                       for c in checks)
    elif re.search(r"\bstandby\b|\bstby\b", transponder_mode):
        checks = tuple(Check(c.var, "eq", 1, c.tolerance)
                       if c.var == "transponder_state" else c
                       for c in checks)
    execution = str(raw.get("execution") or "").strip().lower()
    if execution not in {"verified", "manual"}:
        execution = "verified" if checks else "manual"
    return Item(challenge=challenge,
                response=response,
                accept=tuple(accept),
                rules=_rules(raw.get("rules"), where, problems),
                checks=checks,
                actions=_checks(raw.get("action"), where, problems),
                note=str(raw.get("note", "")),
                execution=execution)


def _checklist(name: str, raw, origin: str,
               problems: list[str]) -> Checklist | None:
    where = f"{Path(origin).name}, {name}"
    if not isinstance(raw, dict) or not isinstance(raw.get("items"), list):
        problems.append(f"{where}: a checklist needs a list of \"items\"")
        return None
    items = []
    for n, one in enumerate(raw["items"], 1):
        item = _item(one, f"{where}, item {n}", problems)
        if item is not None:
            items.append(item)
    return Checklist(name=name, title=_words(raw.get("title", "")),
                     items=tuple(items),
                     rules=_rules(raw.get("rules"), where, problems),
                     origin=origin)


def _read(path: Path, problems: list[str]) -> dict | None:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    except OSError:
        problems.append(f"{path.name}: cannot read file; check permissions")
        return None
    except ValueError as exc:
        problems.append(f"{path.name}: not JSON ({exc}); the file is skipped")
        return None
    if path.parent == TYPES and isinstance(data, dict):
        # An add-on's file need not carry checklists of its own.
        data.setdefault("checklists", {})
    if not isinstance(data, dict) or not isinstance(data.get("checklists"), dict):
        problems.append(f"{path.name}: no \"checklists\" in it; the file is skipped")
        return None
    matches = data.get("match", [])
    if not isinstance(matches, list) or not all(isinstance(m, str) and m.strip() for m in matches):
        problems.append(f"{path.name}: match must be a list of nonempty title fragments; the file is skipped")
        return None
    unchecked = data.get("no_check", [])
    if not isinstance(unchecked, list) or not all(isinstance(v, str) for v in unchecked):
        problems.append(f"{path.name}: no_check must be a list of variable names")
        data["no_check"] = []
    else:
        unknown = [v for v in unchecked if v not in VARIABLES]
        if unknown:
            problems.append(
                f"{path.name}: no_check names unknown variables "
                f"({', '.join(unknown)}); ignored")
            data["no_check"] = [v for v in unchecked if v in VARIABLES]
    return data


def _compact_key(text: str) -> str:
    """Aircraft title text with punctuation and spacing removed."""
    return "".join(ch for ch in (text or "").lower() if ch.isalnum())


# Fragments too broad to identify one aircraft or add-on. The generated
# type files carry every token of a package title; manufacturer names and
# words such as "flight" otherwise make a Citation, a Caravan and a C172
# all wear the same POH card.
_GENERIC_MATCHES = frozenset({
    "a2a", "aerosoft", "air", "airbus", "asobo", "beechcraft", "bell",
    "black", "boeing", "cessna", "cirrus", "diamond", "douglas", "embraer",
    "fenix", "flight", "flightsim", "flybywire", "fsreborn", "grumman",
    "ifly", "inibuilds", "jets", "just", "king", "leonardo", "mcdonnell",
    "microsoft", "nemeth", "piper", "pmdg", "robinson", "square", "studio",
    "taog", "toliss", "xplane", "super", "g1000", "nxi",
    "preflight", "pilatus", "daher", "avro", "piaggio", "honda",
    "dornier", "eurocopter", "fokker",
})

# Vendor names are evidence that a vendor edition is present, never evidence
# of which aircraft that edition is. Model-family words shared by distinct
# aircraft are likewise too broad on their own. One table feeds both the
# fragment filter and the stem/vendor detection so a new add-on cannot be
# classified one way in one place and another way in another.
_VENDOR_NAMES = (
    "blacksquare", "flightfx", "pmdg", "fenix", "flybywire", "ifly",
    "a2a", "fsreborn", "inibuilds", "toliss", "aerosoft", "nemeth",
    "taog", "justflight", "flightsimstudio", "carenado",
    "synaptic", "devinci", "leonardo", "zibo",
)
_VENDOR_MATCHES = frozenset(_VENDOR_NAMES)
_FAMILY_MATCHES = frozenset({"citation"})


def _canonical_code(type_code: str = "") -> str:
    code = (type_code or "").strip().upper()
    return canonical_type(code) if code else ""


def _same_type_code(fragment: str, code_key: str) -> bool:
    if not code_key:
        return False
    key = _compact_key(fragment)
    if key == code_key:
        return True
    return _compact_key(canonical_type(fragment.strip().upper())) == code_key


_SHORT_MODEL_CODE_RE = re.compile(r"^[a-z]\d{3}$")


def _match_fragment(fragment: str, title_key: str, code_key: str,
                    strict_variants: bool = False,
                    title_tokens: frozenset[str] = frozenset(),
                    bare_families: frozenset[str] = frozenset()) -> bool:
    """Whether one declared fragment is specific evidence for this aircraft."""
    key = _compact_key(fragment)
    if not key or key in _GENERIC_MATCHES \
            or key in _VENDOR_MATCHES or key in _FAMILY_MATCHES:
        return False
    if not title_key and _same_type_code(fragment, code_key):
        # The ICAO type is exact evidence even when it is short -- no
        # substring matching, so C172 does not pull in every "172" title.
        # Aliases (B58/BE58, G2CA/CBRI) are compared canonically. With a
        # title present, the title itself must name the variant, so a
        # family code (A320) cannot pull the A320neo card onto an A320-200.
        return True
    # Title fragments need enough of the model name to mean one aircraft:
    # bare numbers such as 172/737/600 and one-letter abbreviations were
    # matching across whole manufacturers. Four alphanumeric characters
    # keeps SR22, H125 and C172 while discarding those collisions.
    if len(key) < 4:
        return False
    # A variant-specific file (e.g. a320-neo, a330-900neo) must not match on
    # its bare family token (a320, a330) when a title is present, or it leaks
    # onto CEO/other variants (FenixA320, Airbus A320ceo, Airbus A330-300).
    if title_key and strict_variants and key in bare_families:
        return False
    # A 4-char letter+3-digit code like "a310" must not match inside an
    # unrelated manufacturer+model concatenation like "cessna310r".
    if title_tokens and _SHORT_MODEL_CODE_RE.match(key):
        return any(tok == key or (
            tok.startswith(key) and (len(tok) == len(key) or not tok[len(key)].isdigit())
        ) for tok in title_tokens)
    at = title_key.find(key)
    while at >= 0:
        end = at + len(key)
        # A family fragment is not a variant: ``a330`` inside
        # ``a330-900neo`` must not put the A330-300's POH on the -900.
        # Compact text loses the hyphen, so a digit immediately after the
        # fragment is the variant boundary.
        if end >= len(title_key) or not strict_variants \
                or not key[-1].isdigit() or not title_key[end].isdigit():
            return True
        at = title_key.find(key, at + 1)
    return False


def _vendors_required(matches: list[str]) -> frozenset[str]:
    """The add-on vendors a file's own match list declares, normalized.

    Vendor editions share the aircraft type and much of the model name with
    the stock aircraft. A Black Square Baron is still "BE58", so the type
    code alone can never distinguish it from the X-Plane Baron; applying
    its preflight card to the stock aeroplane is exactly the wrong POH.
    Where the file declares vendors, one of them must appear in the
    simulator's title before any of its model fragments count. Several
    vendors mean the file documents several editions, as the A340-600 card
    does for Aerosoft and ToLiss.
    """
    keys = {_compact_key(fragment) for fragment in matches}
    vendors = {vendor for vendor in _VENDOR_NAMES
               if any(key == vendor or key.startswith(vendor)
                      for key in keys)}
    if {"just", "flight"} <= keys:
        vendors.add("justflight")
    if {"flightsim", "studio"} <= keys:
        vendors.add("flightsimstudio")
    return frozenset(vendors)


def _vendor_from_stem(stem: str) -> str:
    """The vendor declared by the type file's own filename.

    Several MSFS add-on files name the vendor only there (``nemeth_…``,
    ``taog_…``); their match fragments name just the helicopter, so the
    match-list test alone still put the add-on's unchecked-variable card
    on the simulator's stock aircraft.
    """
    key = _compact_key(stem)
    for vendor in _VENDOR_NAMES:
        if key.startswith(vendor):
            return vendor
    return ""


_MSFS_ONLY_VENDORS = frozenset({
    "pmdg", "fenix", "flybywire", "ifly", "blacksquare", "a2a",
    "fsreborn", "taog", "nemeth", "flightfx", "leonardo",
})
_XPLANE_ONLY_VENDORS = frozenset({"toliss", "zibo"})


def _simulator_allows(stem: str, simulator: str, declared_sim: str = "",
                      vendors: frozenset[str] = frozenset(),
                      title_key: str = "") -> bool:
    """Whether a checklist file belongs to the running simulator."""
    sim = (simulator or "").strip().lower()
    if not sim:
        return True
    key = _compact_key(stem)
    sim_key = _compact_key(simulator)
    msfs = sim_key.startswith(("msfs", "simconnect"))
    xplane = sim_key.startswith(("xplane", "xp"))
    decl = _compact_key(declared_sim)
    if decl.startswith(("xplane", "xp")):
        return not msfs
    if decl.startswith(("msfs", "simconnect")):
        return not xplane
    if decl == "both":
        return True
    if msfs and key.startswith("xplane"):
        return False
    if xplane and key.startswith("asobo"):
        return False
    # For multi-vendor files (e.g. Aerosoft / ToLiss A340-600), check the
    # vendor(s) that actually appeared in the title when known.
    active = ({v for v in vendors if v in title_key} if title_key else set()) or set(vendors)
    if xplane and active and active <= _MSFS_ONLY_VENDORS:
        return False
    if xplane and (vendors & _XPLANE_ONLY_VENDORS) and not (active & _XPLANE_ONLY_VENDORS):
        return False
    if xplane and (vendors & _MSFS_ONLY_VENDORS) and not (active - _MSFS_ONLY_VENDORS):
        return False
    return not (msfs and vendors == _XPLANE_ONLY_VENDORS)


_ADDON_INDEX_LOCK = threading.Lock()
_ADDON_INDEX_STAMP: tuple | None = None
_ADDON_INDEX: list[tuple[Path, bool, list[str] | None, frozenset[str], str, bool, str, bool]] = []


def _addon_catalog() -> list[tuple[Path, bool, list[str] | None, frozenset[str], str, bool, str, bool]]:
    """Cached metadata for every file in ``TYPES``, refreshed only on stat change."""
    global _ADDON_INDEX_STAMP, _ADDON_INDEX
    if not TYPES.is_dir():
        return []
    paths = sorted(TYPES.glob("*.json"))
    stamp_list = []
    for path in paths:
        try:
            st = path.stat()
            stamp_list.append((path.name, st.st_mtime_ns, st.st_size))
        except OSError:
            stamp_list.append((path.name, None, None))
    stamp = tuple(stamp_list)
    with _ADDON_INDEX_LOCK:
        if stamp == _ADDON_INDEX_STAMP:
            return _ADDON_INDEX
    entries: list[tuple[Path, bool, list[str] | None, frozenset[str], str, bool, str, bool]] = []
    for path in paths:
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            entries.append((path, True, None, frozenset(), "", False, "", True))
            continue
        if not isinstance(data, dict):
            entries.append((path, True, None, frozenset(), "", False, "", True))
            continue
        matches = data.get("match", [])
        if not isinstance(matches, list) or not all(
                isinstance(m, str) and m.strip() for m in matches):
            entries.append((path, True, None, frozenset(), "", False, "", True))
            continue
        vendors = set(_vendors_required(matches))
        stem_vendor = _vendor_from_stem(path.stem)
        if stem_vendor:
            vendors.add(stem_vendor)
        # A file documenting a specific variant (A330-900neo, A320neo,
        # 737 MAX) must not let its family fragment (A330, A320, 737)
        # swallow another variant's title. Detect both numeric and
        # alphanumeric variant suffixes.
        strict_variants = any(
            len(re.findall(r"\d+", fragment)) >= 2
            or re.search(r"\d+[- ]?[a-z]{2,}", fragment.lower())
            for fragment in matches)
        declared_sim = str(data.get("simulator") or "").strip().lower()
        require_vendor = bool(data.get("require_vendor", True))
        entries.append((
            path, False, list(matches), frozenset(vendors),
            path.stem, strict_variants, declared_sim, require_vendor))
    with _ADDON_INDEX_LOCK:
        _ADDON_INDEX_STAMP = stamp
        _ADDON_INDEX = entries
    return entries


def _add_ons(title: str, type_code: str = "",
             simulator: str = "") -> list[Path]:
    """The add-on files whose specific fragments name this aircraft, sorted generic -> most specific."""
    title_key = _compact_key(title)
    title_tokens = frozenset(re.findall(r"[a-z0-9]+", (title or "").lower()))
    code_key = _compact_key(_canonical_code(type_code))
    sim_key = _compact_key(simulator)
    xplane = sim_key.startswith(("xplane", "xp"))
    msfs = sim_key.startswith(("msfs", "simconnect"))
    bad_files: list[Path] = []
    ranked: list[tuple[tuple[int, int, int, int, int, str], Path]] = []
    for path, bad, matches, vendors, stem, strict_variants, declared_sim, require_vendor in _addon_catalog():
        if bad:
            bad_files.append(path)        # read again, and reported, by _merge
            continue
        if not _simulator_allows(stem, simulator, declared_sim, vendors, title_key):
            continue
        if vendors and require_vendor \
                and not any(vendor in title_key for vendor in vendors):
            continue
        compact_matches = [_compact_key(m) for m in (matches or ())]
        bare_families = frozenset(
            k for k in compact_matches
            if strict_variants and k and k[-1].isdigit()
            and any(other != k and other.startswith(k) for other in compact_matches)
        )
        matched_lens = [
            len(_compact_key(m))
            for m in (matches or ())
            if _match_fragment(m, title_key, code_key, strict_variants,
                               title_tokens=title_tokens,
                               bare_families=bare_families)
        ]
        if matched_lens:
            stem_key = _compact_key(stem)
            decl_key = _compact_key(declared_sim)
            sim_match = 1 if (
                (xplane and (decl_key.startswith(("xplane", "xp")) or stem_key.startswith("xplane")))
                or (msfs and (decl_key.startswith(("msfs", "simconnect")) or stem_key.startswith("asobo")))
            ) else 0
            vendor_hit = 1 if vendors and (
                not require_vendor
                or any(vendor in title_key for vendor in vendors)) else 0
            # A dedicated POH card overrides a plain type marker for the
            # same model when both match at the same specificity.
            poh = 1 if stem_key.endswith("poh") else 0
            # Match specificity decides before vendor identity: a vendor
            # marker such as "just" or "flight" is weaker evidence than the
            # exact Turbo Arrow model name. Vendor identity breaks otherwise
            # equal stock/add-on matches (the Zibo sorting case).
            score = (sim_match, max(matched_lens), len(matched_lens),
                     vendor_hit, poh, path.name)
            ranked.append((score, path))
    ranked.sort(key=lambda pair: pair[0])
    return bad_files + [path for _score, path in ranked]


def _files(aircraft_class: str, type_code: str,
           own: Path | None = None, title: str = "",
           simulator: str = "") -> list[Path]:
    own = own if own is not None else own_folder()
    files = [SHIPPED / f"{aircraft_class}.json",
             *_add_ons(title, type_code, simulator),
             own / f"{aircraft_class}.json"]
    raw = (type_code or "").strip().upper()
    code = _canonical_code(raw)
    if raw and raw != code and raw.lower() not in CLASSES:
        files.append(own / f"{raw}.json")
    if code and code.lower() not in CLASSES:
        files.append(own / f"{code}.json")
    return [p for p in files if p.is_file()]


def _merge(aircraft_class: str, type_code: str, files: list[Path]) -> Book:
    book = Book(aircraft_class=aircraft_class,
                type_code=_canonical_code(type_code))
    unchecked: set[str] = set()
    shipped_done = False
    for path in files:
        if not shipped_done and path.parent not in (TYPES, SHIPPED):
            # The pilot's own files from here. What an add-on's file takes
            # off is what shipped; a pilot's file may check it again.
            _uncheck(book, unchecked)
            shipped_done = True
        data = _read(path, book.problems)
        if data is None:
            continue
        book.files.append(str(path))
        if path.parent == TYPES:
            for var in data.get("no_check") or ():
                if var in VARIABLES:
                    unchecked.add(var)
                else:
                    book.problems.append(
                        f"{path.name}: \"{var}\" in no_check is not a "
                        "variable the program reads")
        for name, raw in data["checklists"].items():
            if name.startswith("_"):
                continue
            if raw is None:
                book.checklists.pop(name, None)
                continue
            checklist = _checklist(name, raw, str(path), book.problems)
            if checklist is not None:
                book.checklists[name] = checklist
    if not shipped_done:
        _uncheck(book, unchecked)
    book.unchecked = frozenset(unchecked)
    return book


def _uncheck(book: Book, variables: set[str]) -> None:
    """Take the checks on ``variables`` off every checklist in ``book``."""
    for name, checklist in list(book.checklists.items()):
        items = []
        for item in checklist.items:
            remaining = tuple(c for c in item.checks
                              if c.var not in variables)
            if len(remaining) == len(item.checks):
                items.append(item)
                continue
            removed = tuple(c for c in item.checks
                            if c.var in variables)
            items.append(dataclasses.replace(
                item, checks=remaining,
                actions=item.actions + removed,
                execution="verified" if remaining else "manual",
                note=(item.note + "; " if item.note else "")
                + "unchecked: the add-on does not publish it"))
        book.checklists[name] = dataclasses.replace(
            checklist, items=tuple(items))


_cache: dict[tuple, tuple[tuple, Book]] = {}
_lock = threading.Lock()


def load(aircraft_class: str, type_code: str = "",
         own: Path | None = None, title: str = "",
         simulator: str = "") -> Book:
    """Every checklist for this aeroplane, read again if a file changed.

    ``title`` is the simulator's title for the model, which an add-on's
    file is matched on. ``simulator`` is the state source (``simconnect``
    or ``xplane``) where known, so a manual written for one simulator's own
    model is not applied to the same aircraft in the other simulator."""
    if aircraft_class not in CLASSES:
        raise ValueError(f"{aircraft_class!r} is not a class of aeroplane")
    files = _files(aircraft_class, type_code, own, title, simulator)
    stamp = []
    for path in files:
        try:
            stat = path.stat()
            stamp.append((str(path), stat.st_mtime_ns, stat.st_size))
        except OSError:
            stamp.append((str(path), None, None))
    stamp = tuple(stamp)
    key = (aircraft_class, _canonical_code(type_code), str(own),
           simulator, tuple(str(p) for p in files))
    with _lock:
        cached = _cache.get(key)
        if cached is not None and cached[0] == stamp:
            return cached[1]
    book = _merge(aircraft_class, type_code, files)
    with _lock:
        _cache[key] = (stamp, book)
    if book.problems:
        from ..logs import CREW

        for problem in book.problems:
            CREW.write("checklist_file", problem=problem,
                       aircraft_class=aircraft_class, type=book.type_code)
        log.warning("checklist files for %s %s: %s", aircraft_class,
                    book.type_code, "; ".join(book.problems))
    return book


__all__ = ["ANSWERS", "Book", "Check", "Checklist", "Item", "OPERATORS",
           "STANDARD_CHECKLISTS",
           "REFERENCES", "RULES", "SHIPPED", "VARIABLES", "load", "own_folder"]
