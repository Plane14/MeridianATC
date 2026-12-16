"""MSFS 2024 aircraft-provided engine-start procedures.

MSFS 2024 aircraft increasingly publish their own cockpit procedures as
``B:`` input events, or wire them into the modular systems autostart
context. The legacy variables the older start path writes are often
read-only there, while the aircraft's own procedure sequences the correct
switches one engine at a time.
"""

from __future__ import annotations

import logging
import time

log = logging.getLogger(__name__)

AUTOSTART_INPUT_EVENT = "PROCEDURE_AUTOSTART"
AUTOSTART_RETRY_S = 35.0


def input_event_bridge(director):
    """The attached MSFS input-event bridge, when this simulator has one."""
    sim = getattr(director, "sim", None)
    bridge = getattr(sim, "_input_event_bridge", None)
    if bridge is None or not getattr(bridge, "available", False):
        return None
    return bridge


def input_event_name(director, name: str) -> str:
    """The aircraft's exact input-event spelling, or an empty string.

    The standard procedure template spells its name ``Autostart`` while
    aircraft such as the C90 enumerate it upper-case. SimConnect hashes are
    exact strings, so the write needs the spelling the aircraft published.
    """
    bridge = input_event_bridge(director)
    if bridge is None:
        return ""
    try:
        has = getattr(bridge, "has", None)
        if callable(has) and has(name):
            return name
        hashes = getattr(bridge, "_hashes", None)
        if isinstance(hashes, dict):
            lock = getattr(bridge, "_lock", None)
            if lock is None:
                keys = list(hashes)
            else:
                with lock:
                    keys = list(hashes)
            folded = name.casefold()
            for key in keys:
                if str(key).casefold() == folded:
                    return str(key)
    except Exception:
        return ""
    return ""


def has_input_event(director, name: str) -> bool:
    """Whether the loaded aircraft publishes one input event."""
    return bool(input_event_name(director, name))


def any_engine_lit(state) -> bool:
    """Whether any combustion flag is already up.

    A type the simulator does not fully describe is not treated as running;
    only an explicit true flag suppresses the whole-aircraft procedure.
    """
    if state is None:
        return False
    if bool(getattr(state, "engines_running", False)):
        return True
    for index in range(2, 9):
        if bool(getattr(state, f"eng{index}_combustion", False)):
            return True
    return False


def procedure_autostart(director, state) -> bool:
    """Run the aircraft's own MSFS start procedure.

    The procedure is a whole-aircraft sequence, so a fresh press is used
    only when no engine is lit; a partly running twin later belongs to the
    individual starter retry path. Once pressed, though, the whole sequence
    owns the start for its full duration: the first engine lights several
    seconds before the second has finished, and the generic writes must not
    resume in the middle of that sequence.
    """
    now = time.monotonic()
    try:
        sent_at = float(getattr(director, "_input_event_autostart_at", 0.0) or 0.0)
    except (TypeError, ValueError):
        sent_at = 0.0
    if sent_at and now - sent_at < AUTOSTART_RETRY_S:
        title = str(getattr(state, "title", "") or "")
        armed_title = str(getattr(director, "_input_event_autostart_title", "") or "")
        if not title or not armed_title or title == armed_title:
            return True
    if any_engine_lit(state):
        return False
    event = input_event_name(director, AUTOSTART_INPUT_EVENT)
    if event:
        if not director.write("B:" + event, 1.0):
            return False
    elif input_event_bridge(director) is not None \
            and bool(getattr(state, "new_fuel_system", False)):
        # A 2024 modular-system aircraft can keep the procedure inside
        # systems.cfg rather than enumerate it as a cockpit input event.
        # There ENGINE_AUTO_START is the aircraft's own sequence too; the
        # twin-starter splitting problem this path avoids elsewhere belongs
        # to legacy/manual cranking, not to the 2024 procedure runner.
        event = "ENGINE_AUTO_START"
        if not director.send(b"ENGINE_AUTO_START", 1):
            return False
    else:
        return False
    director._input_event_autostart_at = now
    director._input_event_autostart_title = str(getattr(state, "title", "") or "")
    log.info("engine start through MSFS aircraft autostart procedure %s", event)
    return True


__all__ = [
    "AUTOSTART_INPUT_EVENT",
    "AUTOSTART_RETRY_S",
    "any_engine_lit",
    "has_input_event",
    "input_event_bridge",
    "input_event_name",
    "procedure_autostart",
]
