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

from .colimata_surface import CONTROL_KINDS, SCALAR_TYPES, resolve

log = logging.getLogger(__name__)

COMMAND_PREFIX = "Colimata/Concorde_FXP"
_PREFIX = COMMAND_PREFIX

_ENGINES = (1, 2, 3, 4)
_START_ORDER = (2, 3, 1, 4)
_HYD_PUMPS_BY_ENGINE = {
    1: ("pump_1_green",),
    2: ("pump_2_green", "pump_2_yellow"),
    3: ("pump_3_blue",),
    4: ("pump_4_yellow", "pump_4_blue"),
}
_HYD_PUMPS_ALL = (
    "pump_1_green", "pump_2_green", "pump_2_yellow",
    "pump_4_yellow", "pump_3_blue", "pump_4_blue",
)

# Vendor start thresholds: the HP fuel cock opens once the engine is above
# 12% N2, and 55% N2 is self-sustaining even without a combustion answer.
_N2_HP_COCK_MIN_PCT = 12.0
_N2_RUNNING_PCT = 55.0
_N2_RATIO_MAX = 1.5


def _alias(director, attr: str):
    """Read a subscribed model alias, tolerating a director without one."""
    getter = getattr(director, "_xp_alias", None)
    if not callable(getter):
        return None
    try:
        return getter(attr)
    except Exception:
        return None


def _sent(director) -> dict:
    """The director's remembered model state, when it keeps one."""
    sent = getattr(director, "_colimata_sent", None)
    return sent if isinstance(sent, dict) else {}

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
    sent = _sent(director)
    trimming = _alias(director, "con_trim_active")
    if sent.get("trim_mode") == mode:
        return True
    if trimming:
        return True
    if _send(director, f"{_PREFIX}/VFE/Trim_to_{mode}"):
        if isinstance(sent, dict):
            sent["trim_mode"] = mode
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
    current = _alias(director, attr)
    wanted = float(value)
    if current is not None:
        try:
            if float(current) == wanted:
                return True
        except (TypeError, ValueError):
            pass
    key = f"write:{path}"
    sent = _sent(director)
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
        mode = _alias(director, f"con_ins{unit}_mode")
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
    value = _alias(director, "con_nose_deg")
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
    sent = _sent(director)
    lamps = [v for i in _ENGINES if (v := _alias(director, f"con_reheat{i}")) is not None]
    current = any(bool(v) for v in lamps) if lamps else None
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


def parking_brake(director, on: bool) -> bool:
    """The parking-brake lever: detent 2 parked, detent 0 released.

    X-Plane's stock park-brake commands move the stock ratio but not this
    lever. The plugin keeps its hydraulic brake pressure applied while the
    lever is at 2, so the takeoff roll cannot start until the panel lever
    itself is moved.
    """
    return _write_value(
        director, "parking_brake", "Colimata/CON_CC_BRAKES_lever_i",
        2.0 if on else 0.0)


def throttles(director, position: float) -> bool:
    """The four throttle levers, 0..1 of travel, on the panel itself.

    The stock X-Plane throttle actuator is not the authoritative cockpit
    lever on this aircraft: the plugin can keep its own quadrant at idle
    while the stock ``ENGN_thro_use`` channel is being written. Moving the
    panel levers as well keeps the physical quadrant, reheat logic and
    engine model in step. Their positions are per-cent, not ratios.
    """
    position = max(0.0, min(1.0, float(position)))
    pct = position * 100.0
    ok = True
    for engine in _ENGINES:
        ok = _write_value(
            director, f"con_throttle{engine}",
            f"Colimata/CON_CC_THRO_position_eng{engine}_pct_f", pct) and ok
    return _write_value(
        director, "con_throttle",
        "Colimata/CON_CC_THRO_position_pct_f", pct) and ok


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
        alias = _alias(director, f"con_n2_{n}")
        if alias is not None:
            n2 = alias
        elif state is None:
            n2 = None
        elif n == 1:
            n2 = getattr(state, "eng_n2_pct", None)
        else:
            n2 = getattr(state, f"eng{n}_n2_pct", None)
        if state is None:
            combustion = None
        elif n == 1:
            # Under the cross-sim state contract engines_running is engine
            # one's own combustion flag (GENERAL ENG COMBUSTION:1), not an
            # any-engine summary.
            combustion = getattr(state, "engines_running", None)
        else:
            combustion = getattr(state, f"eng{n}_combustion", None)
        try:
            n2_value = float(n2) if n2 is not None else None
        except (TypeError, ValueError):
            n2_value = None
        if alias is None and n2_value is not None and 0.0 < n2_value <= _N2_RATIO_MAX:
            # Some X-Plane turbine arrays answer 0..1 while the checklist
            # speaks in per-cent. Only scale the stock fallback -- the
            # plugin's con_n2_* alias is already in percent, so 0.6% during
            # light-off must not be promoted to 60% ("running").
            n2_value *= 100.0
        running = bool(combustion) or (
            n2_value is not None and n2_value >= _N2_RUNNING_PCT)
        return n2_value, running

    status = {n: n2_and_combustion(n) for n in _ENGINES}
    all_running = all(running for _n2, running in status.values())
    starting = next((n for n in _START_ORDER if not status[n][1]), None)

    # Concorde has no APU. Until the engines are self-sustaining the ground
    # power unit is both the electrical source and the high-pressure bleed-air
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
    crossbleed = 0.0 if all_running else 1.0
    for n in _START_ORDER:
        n2_value, running = status[n]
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
            # Once the engine is self-sustaining it also takes over its
            # normal aircraft-system duties: bleed to the cabin, hydraulic
            # pressure, AC generation and DC conversion.
            ok = _write_value(director, f"con_generator{n}",
                              f"Colimata/CON_EG_ELEC_sw_gen_sel_{n}_i", 1.0) and ok
            ok = _write_value(director, f"con_tru{n}",
                              f"Colimata/CON_EG_ELEC2_sw_tru_{n}_i", 0.0) and ok
            ok = _write_value(director, f"con_cond_valve{n}",
                              f"Colimata/CON_EG_BLEED_sw_cond_valve_{n}_i", 1.0) and ok
            for hyd in _HYD_PUMPS_BY_ENGINE[n]:
                ok = _write_value(director, f"con_hyd_{hyd}",
                                  f"Colimata/CON_EG_HYD_sw_{hyd}_i", 2.0) and ok
            continue

        if n != starting:
            # The checklist is explicit: repeat the start for each engine.
            # Cranking all four at once divides the ground unit's bleed air
            # and can leave every engine below the 12% HP-cock threshold.
            ok = _write_value(director, f"con_hp{n}", hp_path, 0.0) and ok
            ok = _write_value(director, f"con_start_valve{n}", start_path, 0.0) and ok
            continue

        ok = _write_value(director, f"con_start_valve{n}", start_path, 2.0) and ok
        if n2_value is None or n2_value >= _N2_HP_COCK_MIN_PCT:
            ok = _write_value(director, f"con_hp{n}", hp_path, 1.0) and ok
    return ok


def panel_control(director, selector: str, position: float) -> bool:
    """Write any catalogued scalar Colimata cockpit control by path or key.

    This is the complement to the high-rate alias table: all 2,269 published
    datarefs are catalogued, but subscribing every lamp, animation and gauge
    would flood the UDP channel. The FO subscribes the operational state it
    continuously monitors and uses this resolver for the remaining cockpit
    switches, selectors, rotary controls and guarded/test controls. Unknown
    names and non-scalar presentation/internal datarefs are refused rather
    than written blindly.
    """
    entry = resolve(selector)
    if entry is None:
        log.debug("colimata: unknown panel control %s", selector)
        return False
    if entry.kind not in CONTROL_KINDS or entry.value_type not in SCALAR_TYPES:
        log.debug("colimata: %s is not an operable scalar control", selector)
        return False
    try:
        value = float(position)
    except (TypeError, ValueError):
        return False
    return _write_value(director, entry.key, entry.path, value)


# -- Direct systems operation ----------------------------------------------
#
# The VFE remains the primary flight engineer, but a first officer also has
# to be able to reach the cockpit system controls directly: normal checklist
# items, controls the generic simulator interface cannot operate on this
# aircraft, and abnormal/emergency controls when automation is not enough.
# These helpers write the plugin's own switch-position datarefs rather than
# stock X-Plane actuators. Positions below were verified on the installed
# aircraft where a normal powered-up state was available; the documented
# non-boolean detents (batteries, bleed valves, feed pumps and HP/start
# valves) use their physical positions.


def _write_many(director, writes) -> bool:
    """Write a group of panel positions, returning False if any is refused."""
    ok = True
    for attr, path, position in writes:
        ok = _write_value(director, attr, path, float(position)) and ok
    return ok


def batteries(director, on: bool) -> bool:
    """Both main batteries; Colimata's physical detents are 0=ON, 2=OFF."""
    position = 0.0 if on else 2.0
    return _write_many(director, (
        ("battery_master", "Colimata/CON_EG_ELEC2_sw_BATTERY_1_i", position),
        ("con_battery2", "Colimata/CON_EG_ELEC2_sw_BATTERY_2_i", position),
    ))


def ground_power(director, on: bool) -> bool:
    """Load/select the GPU that supplies both electrics and bleed air."""
    position = 1.0 if on else 0.0
    return _write_many(director, (
        ("con_gpu_loaded", "Colimata/CON_VEH_sw_load_gpu_i", position),
        ("con_ground_power", "Colimata/CON_EG_ELEC_sw_ground_power_i", position),
    ))


def generators(director, on: bool) -> bool:
    """All four engine generators and their TRUs in the normal position.

    The VFE turnaround state live-verifies generator selector detent 1 as
    CONNECT and TRU detent 0 as NORM.
    """
    generator_position = 1.0 if on else 0.0
    tru_position = 0.0 if on else 1.0
    writes = []
    for n in _ENGINES:
        writes.extend((
            (f"con_generator{n}", f"Colimata/CON_EG_ELEC_sw_gen_sel_{n}_i", generator_position),
            (f"con_tru{n}", f"Colimata/CON_EG_ELEC2_sw_tru_{n}_i", tru_position),
        ))
    return _write_many(director, writes)


def hydraulic_pumps(director, on: bool) -> bool:
    """Engine-driven hydraulic pumps in the green/yellow/blue layout.

    The VFE turnaround state live-verifies pump selector detent 2 as the
    normal engaged position; 0 is the shutdown/off position.
    """
    position = 2.0 if on else 0.0
    return _write_many(director, tuple(
        (f"con_hyd_{name}", f"Colimata/CON_EG_HYD_sw_{name}_i", position)
        for name in _HYD_PUMPS_ALL
    ))


def engine_anti_ice(director, on: bool) -> bool:
    """Engine inlet-guide-vane anti-ice on all four engines."""
    position = 1.0 if on else 0.0
    return _write_many(director, tuple(
        (f"con_eng{n}_anti_ice", f"Colimata/CON_RP_ICE_sw_eng{n}_IGV_i", position)
        for n in _ENGINES
    ))


def probe_heat(director, on: bool) -> bool:
    """Air-data/probe heat and the drain/mast heaters used in cold air."""
    position = 1.0 if on else 0.0
    return _write_many(director, (
        ("con_probe_heat1", "Colimata/CON_RP_ROOF_sw_press_heat_1_i", position),
        ("con_probe_heat2", "Colimata/CON_RP_ROOF_sw_press_heat_2_i", position),
        ("con_drain_heat", "Colimata/CON_RP_ROOF_sw_drain_i", position),
        ("con_mast_heat", "Colimata/CON_RP_ROOF_sw_mast_i", position),
        ("con_heater_master", "Colimata/CON_RP_ROOF_sw_htrs_i", position),
    ))


def window_heat(director, on: bool) -> bool:
    """Windshield and visor de-ice plus cockpit demist."""
    position = 1.0 if on else 0.0
    writes = []
    for item in ("wshield_deice", "visor_deice", "demist"):
        for side in ("L", "R"):
            writes.append((
                f"con_{item}_{side}",
                f"Colimata/CON_RF_LIGHTS_sw_{item}_{side}_i",
                position,
            ))
    return _write_many(director, writes)


def signs(director, on: bool) -> bool:
    """Passenger fasten-seatbelt and no-smoking signs."""
    position = 1.0 if on else 0.0
    return _write_many(director, (
        ("seatbelt_sign", "Colimata/CON_RP_LIGHT_sw_fasten_seatblts_i", position),
        ("no_smoking_sign", "Colimata/CON_RP_LIGHT_sw_no_smoking_i", position),
    ))


def exterior_light(director, light: str, on: bool) -> bool:
    """Operate one exterior-light group by name.

    ``light`` is one of ``nav``, ``beacon``, ``emergency``, ``roof``,
    ``storm``, ``landing``, ``taxi`` or ``turn``. Landing and taxi lights
    have separate extend and on switches, so both are set together.
    """
    light = (light or "").strip().lower()
    position = 1.0 if on else 0.0
    simple = {
        "nav": ("con_nav_light", "Colimata/CON_RP_LIGHT_sw_acf_nav_i"),
        "beacon": ("beacon_light", "Colimata/CON_RP_LIGHT_sw_acf_anti_collis_i"),
        "emergency": ("con_emergency_light", "Colimata/CON_RP_LIGHT_sw_acf_emerg_i"),
        "roof": ("con_roof_light", "Colimata/CON_RP_LIGHT_sw_acf_roof_i"),
        "storm": ("con_storm_light", "Colimata/CON_RP_LIGHT_sw_storm_i"),
    }
    if light in simple:
        attr, path = simple[light]
        return _write_many(director, ((attr, path, position),))
    writes = []
    if light == "landing":
        for n in (1, 2):
            writes.extend((
                (f"con_landing{n}_ext", f"Colimata/CON_RF_LIGHTS_sw_main_land_{n}_ext_i", position),
                (f"con_landing{n}_on", f"Colimata/CON_RF_LIGHTS_sw_main_land_{n}_on_i", position),
            ))
    elif light == "taxi":
        for n in (1, 2):
            writes.extend((
                (f"con_taxi{n}_ext", f"Colimata/CON_RF_LIGHTS_sw_land_taxi_{n}_ext_i", position),
                (f"con_taxi{n}_on", f"Colimata/CON_RF_LIGHTS_sw_land_taxi_{n}_on_i", position),
            ))
    elif light == "turn":
        for n in (1, 2):
            writes.append((f"con_turn{n}", f"Colimata/CON_RF_LIGHTS_sw_taxi_turn_{n}_i", position))
    else:
        return False
    return _write_many(director, writes)


def wipers(director, mode: int, side: str = "both") -> bool:
    """Windshield wipers: 0 off, 1 slow, 2 fast on the selected side(s)."""
    try:
        mode = int(mode)
    except (TypeError, ValueError):
        return False
    if mode not in (0, 1, 2):
        return False
    sides = {"left": ("L",), "right": ("R",), "both": ("L", "R")}.get(
        (side or "").strip().lower())
    if sides is None:
        return False
    return _write_many(director, tuple(
        (f"con_wiper_{letter}", f"Colimata/CON_CC_WIPERS_mode_{letter}_i", mode)
        for letter in sides
    ))


def transponder(director, mode: int | None = None, code: str | None = None) -> bool:
    """Operate the center-console transponder.

    ``mode`` follows the simulator-facing enum: 0 off, 1 standby, 2 test,
    3 on, 4 altitude and 5 ground. The physical panel has separate ON/STBY
    and ALT switches; altitude mode selects ALT, while ground mode turns the
    transponder on without asserting altitude reporting. ``code`` is a
    four-digit octal squawk written to the four thumbwheel-position datarefs.
    """
    ok = True
    if mode is not None:
        try:
            mode = int(mode)
        except (TypeError, ValueError):
            return False
        airborne = 1.0 if mode in (2, 3, 4, 5) else 0.0
        altitude = 1.0 if mode == 4 else 0.0
        ok = _write_many(director, (
            ("con_transponder_on", "Colimata/CON_CC_TRANS_sw_on_stby_i", airborne),
            ("con_transponder_alt", "Colimata/CON_CC_TRANS_sw_alt_on_off_i", altitude),
        )) and ok
    if code is not None:
        code = str(code)
        if len(code) != 4 or any(digit not in "01234567" for digit in code):
            return False
        wheels = ("1000", "0100", "0010", "0001")
        ok = _write_many(director, tuple(
            (f"con_transponder_code_{wheel}",
             f"Colimata/CON_CC_TRANS_code_{wheel}_i", int(digit))
            for wheel, digit in zip(wheels, code, strict=False)
        )) and ok
    return ok


def oxygen(director, on: bool) -> bool:
    """Crew oxygen supply control on the lower engineering panel."""
    return _write_value(director, "con_oxygen", "Colimata/CON_EG_LL_sw_oxygen_i",
                        1.0 if on else 0.0)


def audio_panel(director, com1: bool = True, com2: bool = False) -> bool:
    """Select the VHF audio channels the crew is using."""
    return _write_many(director, (
        ("con_audio_vhf1", "Colimata/CON_EG_LL_sw_AUDIO_vhf_1_i", 1.0 if com1 else 0.0),
        ("con_audio_vhf2", "Colimata/CON_EG_LL_sw_AUDIO_vhf_2_i", 1.0 if com2 else 0.0),
    ))


def flight_control_augmentation(director, on: bool) -> bool:
    """Autostab, artificial-feel, electric-trim and anti-stall channels."""
    position = 1.0 if on else 0.0
    writes = []
    for channel in (1, 2):
        for axis in ("pitch", "roll", "yaw"):
            writes.extend((
                (f"con_autostab{channel}_{axis}",
                 f"Colimata/CON_RF_AUTOSTAB_no{channel}_{axis}_i", position),
                (f"con_feel{channel}_{axis}",
                 f"Colimata/CON_RF_AUTOSTAB_feel{channel}_{axis}_i", position),
            ))
        writes.append((f"con_elec_trim{channel}",
                       f"Colimata/CON_RF_AUTOSTAB_elec_trim_{channel}_i", position))
        writes.append((f"con_anti_stall{channel}",
                       f"Colimata/CON_RF_ELEC_sw_anti_stall_{channel}_i", position))
    return _write_many(director, writes)


def power_flight_controls(director, on: bool) -> bool:
    """Powered flight-control circuits for the elevons and rudder.

    In the normal powered-up aircraft these guarded changeover switches sit at
    position 0; position 1 isolates/resets the channel.
    """
    position = 0.0 if on else 1.0
    return _write_many(director, (
        ("con_elevon_outer", "Colimata/CON_RF_ELEC_sw_elev_om_i", position),
        ("con_elevon_inner", "Colimata/CON_RF_ELEC_sw_elev_in_i", position),
        ("con_rudder_power", "Colimata/CON_RF_ELEC_sw_rudder_i", position),
    ))


def brake_fans(director, on: bool) -> bool:
    """Brake cooling fans used after engine start and after landing."""
    return _write_value(director, "con_brake_fans", "Colimata/CON_EG_CPR_sw_brake_fans_i",
                        1.0 if on else 0.0)


def air_conditioning(director, on: bool) -> bool:
    """Engine conditioning valves and the ECS pack selector."""
    valve_position = 1.0 if on else 0.0
    writes = [
        (f"con_cond_valve{n}", f"Colimata/CON_EG_BLEED_sw_cond_valve_{n}_i", valve_position)
        for n in _ENGINES
    ]
    writes.extend((
        ("con_ecs_mode", "Colimata/CON_EG_CPR_sw_ecs_rot_i", 1.0 if on else 0.0),
        ("con_ecs_rate", "Colimata/CON_EG_CPR_sw_ecs_hi_lo_i", 1.0 if on else 0.0),
    ))
    return _write_many(director, writes)


def engine_controls(director, on: bool) -> bool:
    """Normal engine auto-ignition and digital-throttle master channels."""
    position = 1.0 if on else 0.0
    writes = []
    for n in _ENGINES:
        writes.extend((
            (f"con_autoign{n}", f"Colimata/CON_RP_ENG_sw_autoign_eng_{n}_i", position),
            (f"con_thr_master{n}", f"Colimata/CON_RP_ENG_sw_thr_master_{n}_i", position),
        ))
    return _write_many(director, writes)


def fire_handle(director, engine: int, pulled: bool) -> bool:
    """Pull or reset one engine fire handle, isolating that engine."""
    try:
        engine = int(engine)
    except (TypeError, ValueError):
        return False
    if engine not in _ENGINES:
        return False
    return _write_value(director, f"con_fire_handle{engine}",
                        f"Colimata/CON_RF_FIRE_handle_{engine}_i",
                        1.0 if pulled else 0.0)


def fire_extinguisher(director, engine: int, shot: int, discharge: bool = True) -> bool:
    """Discharge or reset one of the two extinguisher shots for an engine."""
    try:
        engine = int(engine)
        shot = int(shot)
    except (TypeError, ValueError):
        return False
    if engine not in _ENGINES or shot not in (1, 2):
        return False
    return _write_value(director, f"con_fire_shot{engine}_{shot}",
                        f"Colimata/CON_RF_FIRE_handle_{engine}_shot_{shot}_i",
                        1.0 if discharge else 0.0)


def ground_service(director, service: str, loaded: bool) -> bool:
    """Load/remove a ground-service vehicle supported by the plugin GUI."""
    services = {
        "gpu": "gpu", "stairs": "stairs", "pushback": "pushback",
        "catering": "catering", "fueltruck": "fueltruck", "van": "van",
        "conveyors": "conveyors", "fridge": "fridge", "aircon": "aircon",
    }
    name = services.get((service or "").strip().lower())
    if name is None:
        return False
    return _write_value(director, f"con_service_{name}",
                        f"Colimata/CON_VEH_sw_load_{name}_i",
                        1.0 if loaded else 0.0)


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
