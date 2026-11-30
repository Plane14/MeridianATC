"""Colimata Concorde FXP model-specific automation.

The Colimata Concorde FXP is the X-Plane add-on whose systems surface is
documented in ``docs/colimata-concorde-reverse-engineering.md``. The
decisive integration point is the Virtual Flight Engineer (VFE): it
already sequences the 187-switch fuel-CG system, the cold-and-dark
power-up, and the shutdown in the correct order, so the FO commands it
and monitors the result rather than hand-sequencing pumps it cannot see.

Every command path carries its doubled namespace segment exactly as the
plugin publishes it: ``Colimata/Concorde_FXP/VFE/VFE/ACF_startup`` is
the real name, not the single-segment shorthand the documentation uses
inside its own family sections.

Concorde has no flaps. The performance profile's flap numbers are nose
positions: visor up / nose up in cruise, visor down / nose 5° at takeoff,
nose 12.5° on final. The lever is stepped, so the nose is driven against
the measured angle (``con_nose_deg``) rather than a counted number of
presses: each call presses toward the target once per five degrees of
error, and the configuration schedules call often enough to converge.
"""

from __future__ import annotations

import logging

log = logging.getLogger(__name__)

_PREFIX = "Colimata/Concorde_FXP"

# -- VFE commands -----------------------------------------------------------

VFE_STARTUP = f"{_PREFIX}/VFE/VFE/ACF_startup"
VFE_SHUTDOWN = f"{_PREFIX}/VFE/VFE/ACF_shutdown"

_TRIM_BY_PHASE = {
    "preflight": "GROUND",
    "pushback": "GROUND",
    "request_clearance": "GROUND",
    "taxi_out": "GROUND",
    "holding_short": "GROUND",
    "line_up": "TAKEOFF",
    "takeoff": "TAKEOFF",
    "departure": "TAKEOFF",
    "climb": "FLIGHT",
    "cruise": "FLIGHT",
    "descent": "DESCENT",
    "approach": "LANDING",
    "landing": "LANDING",
    "go_around": "TAKEOFF",
    "rollout": "LANDING",
    "taxi_in": "GROUND",
    "parked": "GROUND",
    "shutdown": "GROUND",
}

# The nose positions the flap fraction means on this airframe: 0
# retracted is visor up / nose up, the takeoff detent is nose 5°, the
# landing detent nose 12.5°.
_NOSE_TARGET_BY_POSITION = [
    (0.0, 0.0),
    (0.25, 5.0),
    (0.5, 5.0),
    (0.75, 12.5),
    (1.0, 12.5),
]


def is_colimata(director) -> bool:
    """Whether the aircraft under the director is the Colimata Concorde."""
    return getattr(director, "_model", "") == "colimata_concorde"


def _send(director, command: str) -> bool:
    sender = getattr(director.sim, "_command", None)
    if not callable(sender):
        return False
    try:
        return bool(sender(command))
    except Exception:
        log.debug("colimata: command %s failed", command, exc_info=True)
        return False


def startup(director) -> bool:
    """Cold-and-dark power-up through the VFE, in its documented order.

    The VFE runs the whole sequence — batteries, generators, hydraulics,
    fuel pumps — faster and more reliably than the FO can click
    individual switches, and hand-sequencing the fuel system is neither
    necessary nor wise where the VFE is on.
    """
    if _send(director, VFE_STARTUP):
        log.info("colimata: VFE startup commanded")
        return True
    return False


def shutdown(director) -> bool:
    """Parking power-down through the VFE."""
    if _send(director, VFE_SHUTDOWN):
        log.info("colimata: VFE shutdown commanded")
        return True
    return False


def trim_for_phase(director, phase: str) -> bool:
    """Command the VFE fuel-CG trim mode matching the flight phase.

    ``Trim_to_GROUND|TAKEOFF|FLIGHT|DESCENT|LANDING`` mirrors the state
    machine a hand-rolled implementation would walk; the VFE already
    knows the pump order and the CG targets, so the FO commands the mode
    and monitors the transfer rather than opening valves it cannot see.
    """
    mode = _TRIM_BY_PHASE.get(phase, "").strip()
    if not mode:
        return False
    if _send(director, f"{_PREFIX}/VFE/VFE/Trim_to_{mode}"):
        log.info("colimata: trim mode %s for phase %s", mode, phase)
        return True
    return False


def align_ins(director) -> bool:
    """Quick-align the triple CIVA INS before taxi.

    The AP's INS mode is dead without it; the FO commands quickalign on
    each unit early enough that the alignment is finished before the
    taxi clearance.
    """
    ok = False
    for unit in (1, 2, 3):
        if _send(director, f"{_PREFIX}/EGNER/EGNER/INS{unit}_quickalign"):
            ok = True
    if ok:
        log.info("colimata: INS quickalign commanded")
    return ok


def _nose_target(position: float) -> float:
    position = max(0.0, min(1.0, position))
    best = min(_NOSE_TARGET_BY_POSITION, key=lambda row: abs(row[0] - position))
    return best[1]


def nose_for_flap_position(director, position: float) -> bool:
    """Nose/visor steps in place of a flap-lever movement.

    The lever is stepped and the plugin publishes no direct position
    command, so the FO drives it against the measured nose angle: each
    call presses UP or DOWN once per five degrees of error, which
    converges in one or two calls without overshooting past a detent
    the angle feedback can still correct on the next tick.
    """
    target = _nose_target(position)
    current = None
    value = getattr(director, "_xp_alias", lambda attr: None)("con_nose_deg")
    if value is not None:
        try:
            current = float(value)
        except (TypeError, ValueError):
            current = None
    if current is None:
        # Unknown is not licence to pulse the lever blind: one press in
        # the direction the position implies, remembered or not, is the
        # most a blind call may ask.
        presses = 1
        direction_down = target > 0.0
    else:
        error = target - current
        if abs(error) <= 1.0:
            return True
        direction_down = error > 0.0
        presses = max(1, min(4, round(abs(error) / 5.0)))
    command = (f"{_PREFIX}/SW/SW/nose_visor_1_DOWN" if direction_down
               else f"{_PREFIX}/SW/SW/nose_visor_1_UP")
    ok = False
    for _ in range(presses):
        ok = _send(director, command) or ok
    if ok:
        log.info("colimata: nose toward %.1f° for flap %.2f (measured %s)",
                 target, position,
                 f"{current:.1f}" if current is not None else "unknown")
    return ok


def reheat(director, on: bool) -> bool:
    """Reheat (afterburner) for takeoff and the transonic acceleration.

    The command is a toggle, so the FO reads the reheat lamps before
    pressing: pressing a lit reheat would put it out. Where the lamps
    are not readable the remembered state decides, the same discipline
    the autopilot toggles already use.
    """
    wanted = bool(on)
    sent = getattr(director, "_colimata_sent", {})
    if sent.get("reheat") == wanted and "reheat" in sent:
        # A press already made is not made again: the lamps lag the
        # command by a tick or two, and a toggle pulsed against a
        # lagging lamp would flicker the reheat for the whole roll.
        return True
    current = getattr(director, "_xp_alias", lambda attr: None)("con_reheat1")
    if current is not None and bool(current) == wanted:
        return True
    if _send(director, f"{_PREFIX}/ENG/ENG/reheat_toggle"):
        sent["reheat"] = wanted
        log.info("colimata: reheat %s", "on" if wanted else "off")
        return True
    return False


def reversers(director, open_reversers: bool) -> bool:
    """Thrust reversers on landing rollout, stowed before the taxi turn.

    The commands are explicit open/close rather than a toggle, so no
    read-then-press discipline is needed.
    """
    command = (f"{_PREFIX}/ENG/ENG/reverser_open" if open_reversers
               else f"{_PREFIX}/ENG/ENG/reverser_close")
    if _send(director, command):
        log.info("colimata: reversers %s",
                 "open" if open_reversers else "stowed")
        return True
    return False


def wheelbrakes(director, setting: str) -> bool:
    """Carbon-brake selector: FULL for takeoff, HALF for landing, OPEN
    for taxi. The selector is a three-position switch, not a toggle."""
    setting = setting.strip().upper()
    if setting not in ("FULL", "HALF", "OPEN"):
        return False
    if _send(director, f"{_PREFIX}/SW/SW/Wheelbrakes_{setting}"):
        log.info("colimata: wheelbrakes %s", setting)
        return True
    return False


def start_engines(director) -> bool:
    """Manual per-engine start sequence, in the documented order.

    Feed pumps first, then start air, the crank, the HP cock, and
    continuous ignition; automatic ignition stays off until all four
    run, which the checklist's own items cover. The switches latch, so
    the burst order is what matters — the plugin's own start logic
    spools each engine once its air, fuel, and ignition are all present.
    """
    ok = False
    for n in (1, 2, 3, 4):
        steps = (
            f"{_PREFIX}/EGNER/EGNER/ENG_{n}_fuel_pumps_to",
            f"{_PREFIX}/EGNER/EGNER/ENG_{n}_bleed_to",
            f"{_PREFIX}/EGNER/EGNER/ENG_{n}_cross_bleed_to",
            f"{_PREFIX}/ENG/ENG/Eng_{n}_starter_TOGGLE",
            f"{_PREFIX}/ENG/ENG/Eng_{n}_HP_TOGGLE",
            f"{_PREFIX}/ENG/ENG/Eng_{n}_CTY_TOGGLE",
        )
        for command in steps:
            ok = _send(director, command) or ok
    if ok:
        log.info("colimata: manual engine start sequence commanded")
    return ok


def gear(director, down: bool) -> bool:
    """Landing gear through the explicit up/down commands.

    The stock gear events reach most models, but the plugin publishes
    its own explicit commands, which cannot be misread as a toggle.
    """
    command = (f"{_PREFIX}/SW/SW/Landing_gear_down" if down
               else f"{_PREFIX}/SW/SW/Landing_gear_up")
    if _send(director, command):
        log.info("colimata: gear %s", "down" if down else "up")
        return True
    return False
