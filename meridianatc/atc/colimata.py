"""Colimata Concorde FXP model-specific automation.

The Colimata Concorde FXP is the X-Plane add-on whose systems surface is
documented in ``docs/colimata-concorde-reverse-engineering.md``. The
decisive integration point is the Virtual Flight Engineer (VFE): it
already sequences the 187-switch fuel-CG system, the cold-and-dark
power-up, and the shutdown in the correct order, so the FO commands it
and monitors the result rather than hand-sequencing pumps it cannot see.

Command paths are the names the running plugin publishes, verified against
X-Plane's Web API command catalogue:
``Colimata/Concorde_FXP/VFE/ACF_startup``. The family heading is part of
the name only once; doubling it (``VFE/VFE``) produces a command X-Plane
does not have, and the UDP command datagram accepts that mistake silently.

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

VFE_STARTUP = f"{_PREFIX}/VFE/ACF_startup"
VFE_SHUTDOWN = f"{_PREFIX}/VFE/ACF_shutdown"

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
    if _send(director, f"{_PREFIX}/VFE/Trim_to_{mode}"):
        log.info("colimata: trim mode %s for phase %s", mode, phase)
        return True
    return False


def _write(director, path: str, value: float) -> bool:
    """Write one writable Colimata dataref through the active source."""
    writer = getattr(director.sim, "_dref", None)
    if not callable(writer):
        return False
    try:
        return bool(writer(path, float(value)))
    except Exception:
        log.debug("colimata: dataref write %s failed", path, exc_info=True)
        return False


def _write_value(director, attr: str, path: str, value: float) -> bool:
    """Idempotently write a scalar switch position.

    UDP DREF writes are fire-and-forget, so the subscribed position is the
    authority. While it has not answered yet, the remembered value prevents
    a write every control tick; once it answers, an externally moved switch
    is corrected instead of trusted blindly.
    """
    current = getattr(director, "_xp_alias", lambda name: None)(attr)
    wanted = float(value)
    if current is not None:
        try:
            if float(current) == wanted:
                return True
        except (TypeError, ValueError):
            pass
    key = f"write:{path}"
    sent = getattr(director, "_colimata_sent", {})
    if current is None and sent.get(key) == wanted:
        return True
    if _write(director, path, wanted):
        sent[key] = wanted
        return True
    return False


def align_ins(director) -> bool:
    """Select ALIGN on the triple CIVA INS, once per unit.

    The former implementation pulsed ``INSx_quickalign`` on every control
    tick. Besides using a nonexistent command name, a pulse is not the
    vendor procedure: quick align is a pushbutton that must be held for
    seconds, which the fire-and-forget UDP command transport cannot express.
    Normal ALIGN is available as a writable mode selector, however, and the
    preflight/start/pushback sequence gives the units the minutes they need.
    Mode 2 is ALIGN and mode 3 is NAV in the plugin's selector.
    """
    ok = True
    changed = False
    for unit in (1, 2, 3):
        mode = getattr(director, "_xp_alias", lambda name: None)(
            f"con_ins{unit}_mode")
        try:
            mode_value = int(mode) if mode is not None else None
        except (TypeError, ValueError):
            mode_value = None
        if mode_value in (2, 3):
            continue
        path = f"Colimata/CON_CC_INS{unit}_sw_MAIN_mode_i"
        if _write_value(director, f"con_ins{unit}_mode", path, 2):
            changed = True
        else:
            ok = False
    if changed:
        log.info("colimata: INS alignment selected")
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
    command = (f"{_PREFIX}/SW/nose_visor_1_DOWN" if direction_down
               else f"{_PREFIX}/SW/nose_visor_1_UP")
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
    current = getattr(director, "_xp_alias", lambda attr: None)("con_reheat1")
    if current is not None and bool(current) == wanted:
        sent["reheat"] = wanted
        sent["reheat_confirmed"] = wanted
        return True
    if sent.get("reheat") == wanted and "reheat" in sent and (
            current is None or sent.get("reheat_confirmed") != wanted):
        # A press already made is not made again while its lamp has not
        # yet confirmed it: the lamps lag the command by a tick or two,
        # and a toggle pulsed against that lag would flicker the reheat
        # for the whole roll. Once the lamp has confirmed the state,
        # though, a contradictory live lamp is a hand on the switch --
        # not lag -- and the memory must not override it.
        return True
    if _send(director, f"{_PREFIX}/ENG/reheat_toggle"):
        sent["reheat"] = wanted
        log.info("colimata: reheat %s", "on" if wanted else "off")
        return True
    return False


def reversers(director, open_reversers: bool) -> bool:
    """Thrust reversers on landing rollout, stowed before the taxi turn.

    The commands are explicit open/close rather than a toggle, so no
    read-then-press discipline is needed.
    """
    command = (f"{_PREFIX}/ENG/reverser_open" if open_reversers
               else f"{_PREFIX}/ENG/reverser_close")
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
    if _send(director, f"{_PREFIX}/SW/Wheelbrakes_{setting}"):
        log.info("colimata: wheelbrakes %s", setting)
        return True
    return False


def start_engines(director, state=None) -> bool:
    """Manual engine start, state-aware and in the documented 2-3-1-4 order.

    The positions below were verified against the running model rather than
    inferred as booleans: feed pumps and engine bleed valves are ON/OPEN at
    detent 0, crossbleeds are OPEN at 1 and SHUT at 0, the start valve is
    OPEN at 2, and the HP cock is OPEN at 1. The stock N2 dataref is a
    ratio-like residual on this aircraft, so the plugin's own percent gauge
    is preferred whenever the alias subscription has answered.
    """
    ok = True

    def n2_and_combustion(n: int):
        alias = getattr(director, "_xp_alias", lambda name: None)(
            f"con_n2_{n}")
        if alias is not None:
            n2 = alias
        elif state is None:
            n2 = None
        elif n == 1:
            n2 = getattr(state, "eng_n2_pct", None)
        else:
            n2 = getattr(state, f"eng{n}_n2_pct", None)
        if state is None or n == 1:
            # state.engines_running is the any-engine aggregate in the
            # X-Plane reader, not engine one's combustion flag. Engine
            # one's own N2 gauge is the reliable self-sustaining test.
            combustion = None
        else:
            combustion = getattr(state, f"eng{n}_combustion", None)
        try:
            n2_value = float(n2) if n2 is not None else None
        except (TypeError, ValueError):
            n2_value = None
        if n2_value is not None and 0.0 < n2_value <= 1.5:
            # Some X-Plane turbine arrays answer 0..1 while the checklist
            # speaks in per-cent. Values this small cannot affect the 12%
            # decision either way, so normalising the fallback is harmless.
            n2_value *= 100.0
        running = bool(combustion) or (n2_value is not None and n2_value >= 55.0)
        return n2_value, running

    status = {n: n2_and_combustion(n) for n in (1, 2, 3, 4)}
    all_running = all(running for _n2, running in status.values())
    order = (2, 3, 1, 4)
    starting = next((n for n in order if not status[n][1]), None)

    # Concorde has no APU. Until two engines are running, the ground power
    # unit is both the electrical source and the high-pressure bleed-air
    # source; without it the start valve can be open for ever and N2 will
    # never rise. Once all four are self-sustaining the same unit is
    # disconnected and deselected: leaving external power connected for
    # pushback is both unrealistic and keeps the aircraft tied to a
    # service vehicle that has physically gone.
    gpu = 0.0 if all_running else 1.0
    ok = _write_value(director, "con_gpu_loaded",
                      "Colimata/CON_VEH_sw_load_gpu_i", gpu) and ok
    ok = _write_value(director, "con_ground_power",
                      "Colimata/CON_EG_ELEC_sw_ground_power_i", gpu) and ok
    for n in order:
        n2_value, running = status[n]
        crossbleed = 0.0 if all_running else 1.0
        steps = (
            (f"con_feed_pump{n}a", f"Colimata/CON_EG_TANK_sw_eng{n}_pump_1_i", 0.0),
            (f"con_feed_pump{n}b", f"Colimata/CON_EG_TANK_sw_eng{n}_pump_2_i", 0.0),
            (f"con_crossbleed{n}", f"Colimata/CON_EG_BLEED_sw_cross_bleed_{n}_i", crossbleed),
            (f"eng{n}_bleed_air_on" if n > 1 else "bleed_air_on",
             f"Colimata/CON_EG_BLEED_sw_bleed_valve_{n}_i", 0.0),
        )
        for attr, path, value in steps:
            ok = _write_value(director, attr, path, value) and ok

        start_path = f"Colimata/CON_EG_LL_sw_eng{n}_start_valve_i"
        hp_path = f"Colimata/CON_RP_ENG_sw_hp_eng_{n}_i"
        if running:
            ok = _write_value(director, f"con_hp{n}", hp_path, 1.0) and ok
            ok = _write_value(director, f"con_start_valve{n}", start_path, 0.0) and ok
            continue

        if n != starting:
            # The checklist is explicit: repeat the start for each engine.
            # Cranking all four at once divides the ground unit's bleed air
            # and can leave every engine below the 12% HP-cock threshold.
            ok = _write_value(director, f"con_hp{n}", hp_path, 0.0) and ok
            ok = _write_value(director, f"con_start_valve{n}", start_path, 0.0) and ok
            continue

        ok = _write_value(director, f"con_start_valve{n}", start_path, 2.0) and ok
        if n2_value is None or n2_value >= 12.0:
            ok = _write_value(director, f"con_hp{n}", hp_path, 1.0) and ok
    return ok


def gear(director, down: bool) -> bool:
    """Landing gear through the explicit up/down commands.

    The stock gear events reach most models, but the plugin publishes
    its own explicit commands, which cannot be misread as a toggle.
    """
    command = (f"{_PREFIX}/SW/Landing_gear_down" if down
               else f"{_PREFIX}/SW/Landing_gear_up")
    if _send(director, command):
        log.info("colimata: gear %s", "down" if down else "up")
        return True
    return False
