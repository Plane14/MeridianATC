"""Per-aircraft control profiles: how this add-on's switches are actually moved.

Ported from LocalTC (github.com/duckiest428/LocalTC, AGPLv3 -- the same license
as MeridianATC), crew/profiles.py, adapted to MeridianATC's adapter layer. A
profile is a TOML file in ``sim/adapters/profiles/``: matched on the simulator's
aircraft title or model, its ``actions`` say how each control is written when
the sim's standard events do not move it (an add-on's own L:vars, input events,
encoders turned a click at a time, clickspots).
"""

from __future__ import annotations

import logging
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

log = logging.getLogger(__name__)

SHIPPED = Path(__file__).with_name("profiles")


@dataclass(frozen=True)
class Write:
    """One action sent another way than the stock sim event."""

    event: str = ""
    value: int | None = None
    lvar: str = ""
    input: str = ""
    on: float = 1.0
    off: float = 0.0
    encoder: bool = False
    step: float = 1.0
    var: str = ""
    stop: float = 0.0
    low: float = 0.0


@dataclass(frozen=True)
class Profile:
    """One aircraft's control bindings and placard numbers."""

    name: str
    match: tuple[str, ...]
    reads_autopilot: bool = True
    detents: tuple[str, ...] = ()
    vfe: tuple[float, ...] = ()
    gear_extend_kt: float = 0.0
    gear_retract_kt: float = 0.0
    vmo_kt: float = 0.0
    ceiling_ft: float = 0.0
    spoilers: bool = False
    reversers: bool = False
    cannot: frozenset = frozenset()
    reads: dict = field(default_factory=dict)
    actions: dict = field(default_factory=dict)  # name -> Write

    def write_for(self, action: str) -> Write | None:
        return self.actions.get(action)


def _write(raw: dict) -> Write:
    return Write(
        event=str(raw.get("event", "")),
        value=raw.get("value"),
        lvar=str(raw.get("lvar", "")),
        input=str(raw.get("input", "")),
        on=float(raw.get("on", 1.0)),
        off=float(raw.get("off", 0.0)),
        encoder=bool(raw.get("encoder", False)),
        step=float(raw.get("step", 1.0)),
        var=str(raw.get("var", "")),
        stop=float(raw.get("stop", 0.0)),
        low=float(raw.get("low", 0.0)))


def load_profile(path: Path) -> Profile | None:
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        log.info("profile %s not read: %s", path.name, exc)
        return None
    aircraft = data.get("aircraft", {})
    actions = {}
    for key, raw in data.get("actions", {}).items():
        if isinstance(raw, dict):
            actions[key] = _write(raw)
    return Profile(
        name=str(aircraft.get("name", path.stem)),
        match=tuple(str(m) for m in aircraft.get("match", ())),
        reads_autopilot=bool(aircraft.get("reads_autopilot", True)),
        detents=tuple(str(d) for d in aircraft.get("detents", ())),
        vfe=tuple(float(v) for v in aircraft.get("vfe", ())),
        gear_extend_kt=float(aircraft.get("gear_extend_kt", 0.0)),
        gear_retract_kt=float(aircraft.get("gear_retract_kt", 0.0)),
        vmo_kt=float(aircraft.get("vmo_kt", 0.0)),
        ceiling_ft=float(aircraft.get("ceiling_ft", 0.0)),
        spoilers=bool(aircraft.get("spoilers", False)),
        reversers=bool(aircraft.get("reversers", False)),
        cannot=frozenset(aircraft.get("cannot", ())),
        reads=dict(data.get("reads", {})),
        actions=actions)


_cache: dict[str, tuple[float, Profile | None]] = {}


def all_profiles() -> list[Profile]:
    """Every shipped profile, re-read when a file changes."""
    out = []
    try:
        files = sorted(SHIPPED.glob("*.toml"))
    except OSError:
        return out
    for path in files:
        try:
            mtime = path.stat().st_mtime
        except OSError:
            continue
        key = str(path)
        held = _cache.get(key)
        if held is None or held[0] != mtime:
            _cache[key] = (mtime, load_profile(path))
        if _cache[key][1] is not None:
            out.append(_cache[key][1])
    return out


def profile_for(title: str, model: str = "") -> Profile | None:
    """The profile whose match fragments the aircraft's title or model carries.

    ``stock`` is the fallback every aircraft gets: its matches are the empty
    string's, so it is only returned when nothing more specific matched.
    """
    text = f"{title} {model}".lower()
    best = None
    for profile in all_profiles():
        if profile.name.lower() == "stock":
            continue
        if any(fragment.lower() in text for fragment in profile.match if fragment):
            if best is None or len(profile.match[0]) > len(best.match[0]):
                best = profile
    if best is not None:
        return best
    for profile in all_profiles():
        if profile.name.lower() == "stock":
            return profile
    return None
