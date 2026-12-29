"""Autonomous flight for rotorcraft: the helicopter's own controller.

:class:`~meridianatc.atc.autonomous.AutonomousFlight` delegates to this when the
aeroplane in the sim is a helicopter (``aircraft_class.HELICOPTER``). It is
a separate controller rather than more branches in the fixed-wing one because
a rotorcraft is flown differently in every phase: there is no takeoff roll,
no rotation, no flaps or gear, and the "autopilot" is the pilot's own hands
on the cyclic, the collective and the pedals.

**VFR only.** There are no helicopter instrument approach procedures in the
navdata this program carries, and the fixed-wing IFR phases (runway lineup,
ILS capture) do not apply. An IFR session is downgraded to VFR with an event,
never flown through the airplane logic.

**Best effort.** MSFS has no universal helicopter start or shutdown event --
every add-on wires its own -- so the engine sequence is: the generic
``ENGINE_AUTO_START``/``ENGINE_AUTO_SHUTDOWN`` events, the rotor governor and
clutch switches where the model answers them, and then watching
``engines_running`` and ``rotor_rpm_pct`` with timeouts rather than hoping.
The same goes for the flight controls: ``AXIS_COLLECTIVE_SET``,
``AXIS_CYCLIC_*_SET``, ``AXIS_STEERING_SET`` and the helicopter throttle
events are sent and their effect is judged from the state, not assumed.
``AUTO_HOVER_*`` is documented by the SDK as not implemented and is never
sent.

Every gain below is UNVERIFIED: no running 2024 has been flown with this.
The controllers are deliberately soft -- small proportional terms inside
tight clamps -- so a model that answers the axes differently from the
assumption degrades into a bad flight the pilot can see, not an unrecoverable
one. ``logs`` and the ``autonomous.*`` events say what was tried.
"""

from __future__ import annotations

import contextlib
import logging
import math
import threading
import time
from dataclasses import dataclass, replace

from ..navdata.build import bearing_deg, haversine_nm
from ..sim.adapters.rotorcraft import (
    collective_unipolar_value,  # noqa: F401 - re-exported for adapters/tests
    send_collective,
    source_is_xplane,
)
from ..sim.source import SimConnectSource
from ..sim.state import combustion
from ..sim.xplane import XPlaneSource
from . import auto_nav, tailwheel
from .adaptive_axis import (
    committed_error,
    heading_error_deg,
)
from .aircraft_class import HELICOPTER, SIM_PISTON
from .autonomous import AutonomousPhase
from .autonomous._shared import _gs_band, _nws_fade
from .powerplant import limits_for
from .session import Phase
from .vspeeds import speeds_for

log = logging.getLogger(__name__)

# --- the axes -------------------------------------------------------------
# MSFS 2024 helicopter key events (SDK "Helicopter Specific Events"). The
# collective and the tail rotor take 0..16384 on MSFS; the cyclics and the
# steering axis take -16384..16384. X-Plane's AXIS_COLLECTIVE_SET translator
# takes the signed joystick axis (-16383..16383); the validated unipolar /
# signed mapping and named-event fallback live in the rotorcraft adapter's
# ``send_collective`` helper so every caller shares one contract.
AXIS_MAX = 16384
COLLECTIVE_SET = b"AXIS_COLLECTIVE_SET"
COLLECTIVE_NAMED = (b"HELICOPTER_COLLECTIVE_SET", b"COLLECTIVE_SET")
CYCLIC_LONG_SET = b"AXIS_CYCLIC_LONGITUDINAL_SET"
CYCLIC_LAT_SET = b"AXIS_CYCLIC_LATERAL_SET"
STEERING_SET = b"AXIS_STEERING_SET"
# The pedals are anti-torque, not nosewheel: ``ROTOR_AXIS_TAIL_ROTOR_SET``
# is the helicopter's yaw channel on the SDK's signed axis scale. The
# 2024 reference also lists ``AXIS_TAIL_ROTOR_SET`` -- a tail-rotor
# *speed* command on a 0..16384 range, which cannot carry a left-pedal
# input -- so it is the fallback only, never the first ask; the steering
# axis only matters to the models that ground-taxi on wheels.
PEDAL_SET = b"ROTOR_AXIS_TAIL_ROTOR_SET"
TAIL_ROTOR_SET = b"AXIS_TAIL_ROTOR_SET"
HELI_THROTTLE_SET = b"AXIS_HELICOPTER_THROTTLE_SET"
# Named throttle events as fallbacks, per the same page: "set all
# throttles", and the per-engine forms a twin might answer.
THROTTLE_ALL_SET = b"HELICOPTER_THROTTLE_SET"
THROTTLE_ALL_FULL = b"HELICOPTER_THROTTLE_FULL"
THROTTLE_ALL_CUT = b"HELICOPTER_THROTTLE_CUT"
ROTOR_GOV_SET = b"ROTOR_GOV_SWITCH_SET"
ROTOR_CLUTCH_SET = b"ROTOR_CLUTCH_SWITCH_SET"
ROTOR_BRAKE = b"ROTOR_BRAKE"
ROTOR_BRAKE_ON = b"ROTOR_BRAKE_ON"
ROTOR_BRAKE_OFF = b"ROTOR_BRAKE_OFF"
ENGINE_START = b"ENGINE_AUTO_START"
ENGINE_STOP = b"ENGINE_AUTO_SHUTDOWN"

# --- the flight, conservatively -------------------------------------------
# UNVERIFIED everywhere: chosen inside the light singles' envelopes the
# FLIGHT Checklist profiles fly (H125, Bell 407, EC135, UH-1H).
HOVER_AGL_FT = 10.0            # the low check hover, in ground effect
# One consistent low-profile height for both the check hover and hover-taxi:
# a step between two "hover" heights is a collective transient in the capture
# handoff, not a different manoeuvre.
HOVER_TAXI_AGL_FT = HOVER_AGL_FT
# Where the in-ground-effect cushion has faded out; above this a slow
# rotorcraft needs the out-of-ground-effect trim margin.
IGE_FADE_AGL_FT = 25.0
OGE_TRIM_MARGIN_FRAC = 0.10    # fraction of hover collective, clamped below
TRANSITION_KT = 40.0           # out of ground effect, through the H-V curve
DEPARTURE_SAFE_AGL_FT = 300.0  # H-V knee: climb vertically before accelerating
CLIMB_VS_FPM = 800.0           # best-rate-ish, well inside the profiles' 700-1000
MAX_VS_FPM = 1200.0            # the envelope: never command more
MAX_IAS_KT = 120.0             # a light single's VNE is near here; never above
PATTERN_AGL_FT = 800.0         # the altitude the circuit is flown at
FINAL_AGL_FT = 150.0           # where the approach becomes the landing
LANDING_VS_FPM = -300.0        # the descent onto the spot
APPROACH_FT_PER_NM = 600.0     # a six-degree approach angle to the spot
SPOT_NM = 0.03                 # "over the spot": inside this, the landing
FLARE_AGL_FT = 25.0            # collective comes up under this
CRUISE_CAP_FT = 6000.0         # a light single does not cruise at 39,000
START_TIMEOUT_S = 240.0        # spool-up on a cold turbine is slow
ROTOR_MIN_PCT = 80.0           # "flight RPM" for takeoff, lower than the 85 call
SHUTDOWN_COOLDOWN_S = 120.0    # best-effort idle cool-down before the brake
ENGINE_STOP_RETRY_S = 5.0      # re-ask a shutdown event the model ignored
ROTOR_BRAKE_BELOW_PCT = 40.0   # apply the rotor brake under this, where fitted
SHUTDOWN_ENGINE_COLLECTIVE_PCT = 10.0
TOUCHDOWN_SETTLE_TICKS = 3
TOUCHDOWN_SETTLE_S = 0.25
TOUCHDOWN_HARD_HOLD_S = 3.0
TOUCHDOWN_HARD_SINK_FPM = -500.0
TOUCHDOWN_MAX_BANK_DEG = 8.0
TOUCHDOWN_MAX_DRIFT_KT = 4.0
DECK_RPM_DEADLINE_S = 2.0
WHEEL_TAXI_KT = 8.0
HOVER_TAXI_KT = 8.0
SURFACE_STOP_M = 8.0
# Hover capture gates: the check hover is a place and a speed, not merely
# 'above five feet and under twenty knots'.
HOVER_HEIGHT_TOL_FT = 4.0
HOVER_SPEED_TOL_KT = 3.0
# Collective trim is a physical hover/climb lever figure. A sensor or store
# claiming anything outside this band is poison, not knowledge.
COLL_TRIM_MIN = 10.0
COLL_TRIM_MAX = 85.0
COLL_LEARN_DT_MAX = 1.0
# VRS detection: low speed, high power, steep sink.
VRS_SPEED_KT = 25.0
VRS_SINK_FPM = 700.0
VRS_MIN_AGL_FT = 25.0
# H-V dead-man's curve: sustained low-speed/low-height dwell outside the
# ground-effect cushion is recovered by climbing/accelerating.
HV_DWELL_LIMIT_S = 12.0
# Shutdown with missing engine/rotor evidence must not cut electrics at
# once; after this conservative hold it is secured anyway.
SHUTDOWN_SECURE_TIMEOUT_S = 180.0
# A wind shift past these thresholds re-points the landing heading.
LANDING_WIND_SHIFT_DEG = 20.0
LANDING_WIND_SHIFT_KT = 8.0
# Pedal authority reserve when the tail rotor has little margin left.
TAIL_ROTOR_MARGIN_WARN = 0.85
# Stages whose lever schedule belongs to the deck crew: vertical-speed
# collective commands and the tail-rotor margin guard stand down there.
_GROUND_OPS_STAGES = frozenset((
    "preflight", "clearance", "start", "taxi", "shutdown", "done"))


def _unavailable(state) -> tuple:
    try:
        return tuple(getattr(state, "unavailable", ()) or ())
    except Exception:
        return ()


def _field_published(state, name: str) -> bool:
    """Whether ``state`` carries a real value for a numeric sensor field."""
    if name in _unavailable(state):
        return False
    value = getattr(state, name, None)
    return value is not None


def _rotor_rpm(state) -> float | None:
    """Published rotor RPM, or None when the source never answered.

    A published zero is a stopped/braked rotor, not a missing sensor.
    """
    if not _field_published(state, "rotor_rpm_pct"):
        return None
    try:
        return float(state.rotor_rpm_pct)
    except (TypeError, ValueError):
        return None


def _collective_position(state) -> float | None:
    """Published collective lever position, or None when unavailable."""
    if not _field_published(state, "collective_position"):
        return None
    try:
        return float(state.collective_position)
    except (TypeError, ValueError):
        return None


def _rotor_brake_available(state) -> bool:
    """True only when the model explicitly reports a rotor brake fitted.

    The field is tri-state (None = unpublished/unavailable, False = not
    fitted); unknown never authorises an automatic brake application.
    """
    return getattr(state, "rotor_brake_available", None) is True


def _engines_lit(state) -> bool:
    """Every engine slot up to the reported count is combusting.

    A twin (B412, S76, A139, A109) is only 'started' with every reported
    slot lit; a missing second-engine flag is not evidence of the first
    engine alone. A model that reports no count keeps the historical
    engine-one behaviour.
    """
    count = int(getattr(state, "engine_count", 0) or 0)
    first = getattr(state, "engines_running", None)
    if count >= 2:
        flags = [first] + [
            getattr(state, f"eng{i}_combustion", None)
            for i in range(2, count + 1)]
        return all(flag is True for flag in flags)
    seen = [f for f in [first] if f is not None]
    return bool(seen) and all(seen)


def _engines_turning(state) -> bool:
    """Any combustion flag still up -- 'still turning' for the rotor
    brake and the cool-down, where a single flag misses the twin's
    number two.

    A model that publishes no combustion flags at all is the *unknown*
    case, not evidence of a stopped engine; callers that secure the
    aircraft use :func:`_combustion_state` to tell the two apart."""
    return any(bool(f) for f in combustion(state))


def _combustion_state(state) -> bool | None:
    """Tri-state combustion: True any lit, False all published off,
    None when the model published no combustion flag at all."""
    flags = [f for f in combustion(state) if f is not None]
    if not flags:
        return None
    return any(bool(f) for f in flags)

# --- the controllers ------------------------------------------------------
# Collective: feet of altitude error per per-cent of collective, and the
# vertical-speed damping. UNVERIFIED gains; the clamps are the protection.
COLL_KP_PER_FT = 0.12          # per cent collective per foot of error
COLL_KD_PER_FPM = 0.04         # per cent collective per fpm of sink/climb
COLL_TRIM_PCT = 55.0           # the hover collective, guessed then adapted
COLL_ADAPT = 0.015             # how fast the trim learns, per second
# Cyclic longitudinal: axis units per knot of airspeed error. Positive
# axis is aft cyclic (nose up), as on the elevator; on MSFS the axis
# sign is UNVERIFIED against a live model.
CYCLIC_KT_PER_AXIS = 30.0
CYCLIC_MAX = 6000              # about a third of full deflection
# The cyclic trim lives inside the cyclic's own travel.
CYCLIC_TRIM_LIMIT = CYCLIC_MAX * 0.8
# Pedals/steering: axis units per degree of heading error.
PEDAL_DEG_PER_AXIS = 8.0
PEDAL_MAX = 16383
# The trim the cyclic starts from each regime, in axis units: a little
# forward to fly, centred to hover.
CYCLIC_TRIM_AIRBORNE = -1500
CYCLIC_TRIM_HOVER = 0
# How hard the engines are asked for in the air. X-Plane's override writes
# the metered use value rather than the cockpit lever, so a nominal full
# lever is a fuel-control runaway there; the software governor raises these
# bases only as Nr actually droops.
THROTTLE_HOVER = int(AXIS_MAX * 0.60)
THROTTLE_CLIMB = int(AXIS_MAX * 0.85)
THROTTLE_CRUISE = int(AXIS_MAX * 0.75)
# What the free turbine actually needs to hold Nr on a flat-pitch deck
# once it is turning. The cockpit lever can be full while the real FADEC
# meters far less fuel; MeridianATC's override writes the metered use
# value, so full there is a runaway, not a lever position.
THROTTLE_DECK = int(AXIS_MAX * 0.45)
# Flight-idle / recovery setting restored when an engine relights in the
# autorotation. Same metered figure as the deck idle.
THROTTLE_FLIGHT_IDLE = THROTTLE_DECK

# --- per-type envelopes ---------------------------------------------------
# Each rotorcraft is not the same aeroplane: an R44 and an S-76 do not
# transition at the same speed, climb at the same rate or see the same
# ceiling. The figures below are derived from the EUROCONTROL ATCPFDB
# entries for the type (indicative, not operational data) -- cruise TAS
# for the cruise speed, initial-climb ROC for the climb rate, approach
# IAS for the approach speed, ceiling and range as published. Where the
# database's helicopter rows are fixed-wing-looking (the H25x entries
# publish jet figures) or absent, the code maps to the nearest sane row
# or keeps the DEFAULT profile. UNVERIFIED like everything else here.


@dataclass(frozen=True)
class HeliProfile:
    """One rotorcraft's envelope: speeds, rates, the ceiling and the
    rotor's load limits.

    ``pos_g``/``neg_g`` bound the normal load factor; ``low_g`` is the
    caution floor below which a teetering rotor mast-bumps -- the R44
    POH's "avoid low-G" made a number. UNVERIFIED like every figure
    here: the defaults are the light single's book values."""

    ias_cruise_kt: float
    ias_approach_kt: float
    climb_vs_fpm: float
    max_vs_fpm: float
    max_ias_kt: float
    ceiling_ft: float
    transition_kt: float
    landing_vs_fpm: float
    pos_g: float = 2.5
    neg_g: float = -0.5
    low_g: float = 0.2
    # The autorotation figures: the speed the rotor keeps energy best at
    # (the type's published auto speed where known, else the approach
    # figure) and the height the flare starts spending it.
    auto_kt: float = 0.0
    auto_flare_ft: float = 40.0
    # The type's approximate in-ground-effect hover lever, per cent. The
    # autorotation flare/pull and deck torque feedforward are scheduled
    # from this rather than one fleet-wide figure: a light piston hovers
    # near 20%, a medium twin near 65%.
    hover_coll_pct: float = 55.0
    # Demonstrated/operational wind limits, knots: total, crosswind and
    # tailwind. The component figures are conservative class defaults
    # derived from the total where no type-specific number is given.
    max_wind_kt: float = 35.0
    max_crosswind_kt: float = 16.0
    max_tailwind_kt: float = 9.0


def _heli_profile(cruise_tas: float, approach_ias: float, roc_fpm: float,
                  ceiling_ft: float, low_g: float = 0.2,
                  auto_kt: float = 0.0,
                  auto_flare_ft: float = 40.0,
                  vne_kt: float = 0.0,
                  hover_coll_pct: float = 55.0,
                  max_wind_kt: float = 35.0,
                  max_crosswind_kt: float = 0.0,
                  max_tailwind_kt: float = 0.0) -> HeliProfile:
    """Derive a profile from the database's raw figures, clamped to what
    a light helicopter envelope looks like.

    ``low_g`` is the teetering-rotor mast-bump floor: 0.4 on the
    Robinsons and Bells with a two-blade seesaw rotor, the articulated
    default elsewhere."""
    def clamp(v, lo, hi):
        return min(hi, max(lo, v))

    cruise = clamp(cruise_tas, 60.0, 140.0)
    approach = clamp(approach_ias, 45.0, 90.0)
    climb = clamp(roc_fpm * 0.75, 600.0, 1400.0)
    cross = (max_crosswind_kt if max_crosswind_kt > 0.0
             else clamp(max_wind_kt * 0.45, 12.0, 20.0))
    tail = (max_tailwind_kt if max_tailwind_kt > 0.0
            else clamp(max_wind_kt * 0.25, 6.0, 12.0))
    return HeliProfile(
        ias_cruise_kt=cruise,
        ias_approach_kt=approach,
        climb_vs_fpm=climb,
        max_vs_fpm=min(climb * 1.5, 2000.0),
        max_ias_kt=(vne_kt or min(cruise + 30.0, 160.0)),
        ceiling_ft=ceiling_ft,
        transition_kt=clamp(cruise * 0.4, 30.0, 60.0),
        landing_vs_fpm=-clamp(roc_fpm * 0.3, 200.0, 400.0),
        low_g=low_g, auto_kt=auto_kt, auto_flare_ft=auto_flare_ft,
        hover_coll_pct=hover_coll_pct, max_wind_kt=max_wind_kt,
        max_crosswind_kt=cross, max_tailwind_kt=tail)


DEFAULT_HELI_PROFILE = HeliProfile(
    ias_cruise_kt=80.0, ias_approach_kt=60.0, climb_vs_fpm=CLIMB_VS_FPM,
    max_vs_fpm=MAX_VS_FPM, max_ias_kt=MAX_IAS_KT, ceiling_ft=CRUISE_CAP_FT,
    transition_kt=TRANSITION_KT, landing_vs_fpm=LANDING_VS_FPM,
    hover_coll_pct=55.0, max_wind_kt=35.0)

# Keyed by the type code the session carries; where MeridianATC's code is not
# the database's, the row is the nearest equivalent (B430 stands in for
# the AS350 family, EC35 for the EC130/135/145 family, B412 for the
# medium twins, AS32 for the Super Puma). UNVERIFIED mappings.
_HELI_PROFILES: dict[str, HeliProfile] = {
    # Robinson R44: piston, 110 kt, 1,000 fpm. Teetering rotor. The POH's
    # autorotation speed is ~65 KIAS with the flare at about 40 ft.
    "R44": _heli_profile(110, 80, 1000, 14000, low_g=0.4,
                         auto_kt=65.0, auto_flare_ft=40.0, vne_kt=130.0,
                         hover_coll_pct=22.0, max_wind_kt=30.0),
    # Robinson R22 Beta II: X-Plane 12's native rotorcraft. ~96 KIAS
    # cruise, VNE 102 KIAS, ~1,000 fpm, teetering rotor; the RFM's
    # autorotation window centres on ~70 KIAS with the flare at 40 ft.
    "R22": _heli_profile(96, 55, 1000, 14000, low_g=0.4,
                         auto_kt=70.0, auto_flare_ft=40.0, vne_kt=102.0,
                         hover_coll_pct=18.0, max_wind_kt=30.0),
    # Airbus H125 / Leonardo H125 and the AS350 family via Bell 430.
    "H125": _heli_profile(130, 60, 1400, 14600, auto_kt=65.0, vne_kt=155.0,
                          hover_coll_pct=50.0),
    "B407": _heli_profile(130, 60, 1400, 14600, auto_kt=65.0, vne_kt=140.0,
                          hover_coll_pct=50.0),
    "R66": _heli_profile(130, 60, 1400, 14600, low_g=0.4, auto_kt=65.0, vne_kt=140.0,
                         hover_coll_pct=35.0, max_wind_kt=32.0),
    # Leonardo H145 / EC145 via the EC135 row.
    "H145": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0, vne_kt=145.0,
                          hover_coll_pct=55.0, max_wind_kt=40.0),
    # Airbus H160 has no database row; EC35 is its closest published kin.
    "H160": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0, vne_kt=150.0,
                          hover_coll_pct=55.0, max_wind_kt=40.0),
    # Eurocopter EC130/135/145 family.
    "EC30": _heli_profile(135, 90, 1500, 20000, vne_kt=145.0,
                          hover_coll_pct=52.0, max_wind_kt=38.0),
    "EC35": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0, vne_kt=145.0,
                          hover_coll_pct=55.0, max_wind_kt=40.0),
    "EC45": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0, vne_kt=145.0,
                          hover_coll_pct=55.0, max_wind_kt=40.0),
    # Airbus AS350 / H125 light single (same airframe as H125).
    "AS50": _heli_profile(130, 65, 1400, 14600, auto_kt=65.0, vne_kt=155.0,
                          hover_coll_pct=50.0),
    "AS55": _heli_profile(120, 65, 1300, 13500, auto_kt=65.0, vne_kt=150.0,
                          hover_coll_pct=52.0, max_wind_kt=38.0),
    "CBRI": _heli_profile(90, 60, 1000, 13000, low_g=0.4, auto_kt=60.0, vne_kt=130.0,
                          hover_coll_pct=35.0, max_wind_kt=30.0),
    "B47J": _heli_profile(80, 55, 860, 11000, low_g=0.4, auto_kt=60.0, vne_kt=105.0,
                          hover_coll_pct=32.0, max_wind_kt=30.0),
    "B47G": _heli_profile(75, 55, 860, 10500, low_g=0.4, auto_kt=60.0, vne_kt=105.0,
                          hover_coll_pct=32.0, max_wind_kt=30.0),
    "EC25": _heli_profile(140, 80, 1400, 19000, auto_flare_ft=75.0, vne_kt=165.0,
                          hover_coll_pct=65.0, max_wind_kt=45.0),
    "H225": _heli_profile(140, 80, 1400, 19000, auto_flare_ft=75.0, vne_kt=165.0,
                          hover_coll_pct=65.0, max_wind_kt=45.0),
    "H47": _heli_profile(140, 80, 1400, 20000, auto_flare_ft=75.0, vne_kt=170.0,
                         hover_coll_pct=65.0, max_wind_kt=45.0),
    "S64": _heli_profile(105, 70, 1300, 9000, auto_flare_ft=75.0, vne_kt=130.0,
                         hover_coll_pct=65.0, max_wind_kt=45.0),
    "S61": _heli_profile(120, 75, 1300, 12500, auto_flare_ft=75.0, vne_kt=145.0,
                         hover_coll_pct=65.0, max_wind_kt=45.0),
    "CH53": _heli_profile(140, 85, 1400, 18500, auto_flare_ft=75.0, vne_kt=170.0,
                          hover_coll_pct=65.0, max_wind_kt=45.0),
    "H53": _heli_profile(140, 85, 1400, 18500, auto_flare_ft=75.0, vne_kt=170.0,
                         hover_coll_pct=65.0, max_wind_kt=45.0),
    "H53S": _heli_profile(140, 85, 1400, 18500, auto_flare_ft=75.0, vne_kt=170.0,
                          hover_coll_pct=65.0, max_wind_kt=45.0),
    "EH10": _heli_profile(140, 80, 1400, 15000, auto_flare_ft=75.0, vne_kt=167.0,
                          hover_coll_pct=60.0, max_wind_kt=45.0),
    "AW10": _heli_profile(140, 80, 1400, 15000, auto_flare_ft=75.0, vne_kt=167.0,
                          hover_coll_pct=60.0, max_wind_kt=45.0),
    "S97": _heli_profile(140, 80, 1400, 15000, auto_flare_ft=75.0, vne_kt=220.0,
                         hover_coll_pct=60.0, max_wind_kt=45.0),
    "SCOU": _heli_profile(105, 55, 1400, 13000, auto_kt=60.0, vne_kt=120.0,
                          hover_coll_pct=45.0),
    "WASP": _heli_profile(105, 60, 1400, 13000, auto_kt=60.0, vne_kt=120.0,
                          hover_coll_pct=45.0),
    # Bell 206 light single. Teetering rotor; the auto speed is inside
    # the 52-75 KIAS window the RFM draws.
    "B06": _heli_profile(120, 80, 1350, 13500, low_g=0.4, auto_kt=60.0, vne_kt=130.0,
                         hover_coll_pct=45.0),
    # Bell 412 / Agusta A139 medium twin. The 412 is also teetering.
    "A139": _heli_profile(125, 60, 1300, 20000, auto_flare_ft=75.0, vne_kt=140.0,
                          hover_coll_pct=65.0, max_wind_kt=45.0),
    "B412": _heli_profile(125, 60, 1300, 20000, low_g=0.4,
                          auto_flare_ft=75.0, vne_kt=140.0,
                          hover_coll_pct=65.0, max_wind_kt=45.0),
    # Sikorsky S-76 medium-lift twin.
    "S76": _heli_profile(150, 60, 1800, 13800, auto_flare_ft=75.0, vne_kt=155.0,
                         hover_coll_pct=65.0, max_wind_kt=45.0),
    # Leonardo AW109 light-medium twin.
    "A109": _heli_profile(140, 100, 1900, 19600, vne_kt=168.0,
                          hover_coll_pct=58.0, max_wind_kt=42.0),
    # Airbus AS332 Super Puma heavy twin.
    "AS32": _heli_profile(140, 90, 1500, 17000, auto_flare_ft=75.0, vne_kt=150.0,
                          hover_coll_pct=65.0, max_wind_kt=45.0),
    # Bell UH-1 utility single. Teetering rotor; the book's auto entry
    # is 75-90 KIAS.
    "UH1": _heli_profile(110, 60, 1755, 19000, low_g=0.4,
                         auto_kt=75.0, auto_flare_ft=60.0, vne_kt=124.0,
                         hover_coll_pct=50.0),
}


def heli_profile_for(type_code: str) -> HeliProfile:
    """The envelope for this rotorcraft, or the conservative default."""
    return _HELI_PROFILES.get((type_code or "").strip().upper(),
                              DEFAULT_HELI_PROFILE)


# The internal machine. The owner-visible phase (AutonomousPhase) is a
# coarser view of the same flight.
STAGES = ("preflight", "clearance", "start", "taxi", "hover", "departure",
          "climb", "cruise", "descent", "approach", "landing", "shutdown", "done",
          "autorotate")

# stage -> the AutonomousPhase the rest of the program sees
_STAGE_PHASE = {
    "preflight": AutonomousPhase.PREFLIGHT,
    "clearance": AutonomousPhase.REQUEST_CLEARANCE,
    "start": AutonomousPhase.PREFLIGHT,
    "taxi": AutonomousPhase.TAXI_OUT,
    # Hover is the rotorcraft's pre-departure hold: HOLDING_SHORT is what
    # makes the shared radio worker call ready for departure.
    "hover": AutonomousPhase.HOLDING_SHORT,
    "departure": AutonomousPhase.TAKEOFF,
    "climb": AutonomousPhase.CLIMB,
    "cruise": AutonomousPhase.CRUISE,
    "descent": AutonomousPhase.DESCENT,
    "approach": AutonomousPhase.APPROACH,
    "landing": AutonomousPhase.LANDING,
    "autorotate": AutonomousPhase.DESCENT,
    "shutdown": AutonomousPhase.SHUTDOWN,
    # "done" is deliberately absent: entering it must not park the owner in
    # COMPLETE, or the chain step in ``_done`` would never run.
}


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _heading_error(want: float, have: float) -> float:
    """The shortest way round, -180..180."""
    return ((want - have + 540.0) % 360.0) - 180.0


def _pedal_dir(self) -> int:
    """The sign this model's pedal axis actually answers in."""
    return -1 if getattr(self, "_pedal_flip", False) else 1


def _cyclic_dir(self) -> int:
    """The sign this model's longitudinal cyclic axis answers in."""
    return -1 if getattr(self, "_cyclic_flip", False) else 1


def _cyclic_check(self, demand: int, pitch_deg: float) -> None:
    """Dead, kept for call-site compatibility.

    Sign voting was killed by its own evidence: the only environments a
    helicopter offers the probe are the constrained deck and the
    pendulum's chaos, and neither measures the axis -- every documented
    flip fired inside a divergence the loop was already losing for other
    reasons, inverted a correct channel, and turned a difficult moment
    into the crash (the live S76's cycle one converged on the standard
    sign and died five seconds after the noise vote toggled it). XP12's
    yoke axes are standard across the fleet; a genuinely inverted addon
    model is a manual entry in the adaptation store, not a coin toss
    banked in flight.
    """


#: The yaw figure the tuned gains assume a full pedal buys: the store
#: learns the real one per speed band, and the demand is scaled against
#: it -- a model answering at half the assumed bite gets twice the ask.
PEDAL_AUTH_NOMINAL = 45.0
# Torque/gear friction make the deck's measured yaw authority meaningless;
# use a deliberately low fixed figure so the rate loop can actually arrest
# a swing instead of metering out a fraction of pedal learned during a spin.
# Measured XP12 S76 pedal authority is roughly 60-95 deg/s at full
# travel, not the 15 deg/s originally assumed. Using the lower figure
# saturated the yaw loop for small rates and turned damping into bang-bang.
DECK_PEDAL_AUTHORITY = 45.0


def _pedal_authority_at(self, gs: float) -> float:
    """The deg/s of yaw a full pedal buys at this groundspeed.

    Learned per speed band in ``_pedal_check`` -- the tail rotor's
    answer in a hover is not its answer at eighty knots, and the
    nosewheel's on a runway taxi is neither's -- then the nearest band
    with evidence, the legacy whole-speed figure, and the middling
    guess the gains were tuned at last.
    """
    bands = getattr(self, "_pedal_authority_b", None) or {}
    got = bands.get(_gs_band(gs))
    if got is None:
        band = _gs_band(gs)
        for off in range(1, 6):
            got = bands.get(band - off) or bands.get(band + off)
            if got is not None:
                break
    if not got:
        got = getattr(self, "_pedal_authority", 0.0)
    if got < 5.0:
        got = PEDAL_AUTH_NOMINAL
    return got


#: Main-rotor torque reaction pedal sense by type: +1 needs right pedal,
#: -1 left pedal, to hold heading as collective comes in. A rotor turning
#: clockwise viewed from above torques the nose left and needs right
#: pedal (Airbus AS350/AS355/EC130 family, H160, Guimbal Cabri G2);
#: a counter-clockwise rotor torques the nose right and needs left pedal
#: (Robinson, Bell, Sikorsky, EC135/EC145, AW109/AW139, Westland).
#: Where the sim publishes a rotor direction (``prop_rotation_dirs``:
#: +1 clockwise, -1 anticlockwise from the cockpit) that direction
#: answers instead; the table covers the common types when it does not.
#: X-Plane's stock R22 and S-76 both store acf_prop_dir +1 for their
#: counter-clockwise rotors, so the S-76 entry below keeps the real
#: airframe sense while the sim's own direction governs the live model.
_ROTOR_TORQUE_PEDAL_SIGN: dict[str, float] = {
    "R22": -1.0, "R44": -1.0, "R66": -1.0,
    "B47J": -1.0, "B47G": -1.0, "B06": -1.0, "B407": -1.0,
    "B412": -1.0, "UH1": -1.0,
    "H125": 1.0, "AS50": 1.0, "AS55": 1.0,
    "EC30": 1.0, "EC35": -1.0, "EC45": -1.0,
    "H145": -1.0, "H160": 1.0, "A109": -1.0, "A139": -1.0,
    "CBRI": 1.0, "SCOU": -1.0, "WASP": -1.0,
    "S76": -1.0, "AS32": 1.0, "EC25": 1.0, "H225": 1.0,
    "S64": -1.0, "S61": -1.0, "H47": 1.0, "CH53": -1.0,
    "H53": -1.0, "H53S": -1.0, "EH10": 1.0, "AW10": 1.0,
}


def _torque_pedal_sign(self, state) -> float:
    """The pedal polarity that opposes main-rotor torque on this airframe."""
    dirs = getattr(state, "prop_rotation_dirs", ()) or ()
    if dirs:
        try:
            first = float(dirs[0])
        except (TypeError, ValueError):
            first = 0.0
        if first != 0.0:
            return 1.0 if first > 0.0 else -1.0
    icao = self._type_code_now(state)
    return _ROTOR_TORQUE_PEDAL_SIGN.get(icao, -1.0)


def _torque_feedforward_axis(self, state, lever: float) -> float:
    """Conservative collective-to-pedal feedforward for this airframe.

    The Robinson pair have a measured curve whose zero is flat pitch and
    whose full authority arrives by the hover lever. Every other type
    gets the same shape scaled by its own hover collective and a
    deliberately smaller gain, so the feedback integrator corrects a
    mis-signed model rather than the feedforward winding it up first.
    """
    icao = self._type_code_now(state)
    sign = _torque_pedal_sign(self, state)
    if icao in ("R22", "R44"):
        load = _clamp((lever - 6.0) / 20.0, 0.0, 1.0)
        return sign * 0.35 * PEDAL_MAX * load
    hover = float(getattr(self._profile, "hover_coll_pct", 55.0) or 55.0)
    span = max(12.0, hover - 6.0)
    load = _clamp((lever - 6.0) / span, 0.0, 1.0)
    return sign * 0.18 * PEDAL_MAX * load


def _pedal_check(self, demand: int, hdg: float, gs: float = 0.0) -> None:
    """Flip the pedal sign when the axis answers backwards.

    The same check the fixed-wing steering runs: a pedal axis on which
    the answer and the demand disagree is the inverted-axis model,
    where every correction enlarges its error -- the hover version of
    the apron pivot. The yaw rate answers the demand already on the
    wire, so the vote is whether the achieved yaw agrees with the
    *law's* demand from last call, not the signed output. A vote only
    counts when the demand has held its side across calls and the yaw
    rate is one the pedals can plausibly make -- a spin already
    underway answers an older command, not this one.
    """
    prev = getattr(self, "_pedal_demand", None)
    prev_hdg = getattr(self, "_pedal_hdg", None)
    prev_at = getattr(self, "_pedal_at", 0.0)
    now = time.monotonic()
    demand_sign = 1 if demand > 0 else (-1 if demand < 0 else 0)
    prev_sign = 1 if prev and prev > 0 else (-1 if prev and prev < 0 else 0)
    if demand_sign != prev_sign:
        # System identification starts at the demand edge, with the yaw
        # rate the airframe already carried into it. The raw rate later is
        # torque, pendulum motion and pedal together; only the change from
        # this entry rate is evidence the pedal itself bought.
        self._demand_held = 0.0
        self._demand_entry_rate = float(
            getattr(self, "_pedal_rate", 0.0) or 0.0)
    streak = getattr(self, "_demand_streak", 0)
    streak = streak + 1 if prev and demand_sign == prev_sign else 0
    self._demand_streak = streak
    if prev is None or prev_hdg is None or not prev_at:
        self._pedal_demand = demand
        self._pedal_hdg = hdg
        self._pedal_at = now
        return
    dt = now - prev_at
    if dt <= 0.5:
        self._pedal_demand = demand
        return
    self._pedal_demand = demand
    self._pedal_hdg = hdg
    self._pedal_at = now
    rate = _heading_error(hdg, prev_hdg) / dt
    response = rate - float(getattr(self, "_demand_entry_rate", 0.0) or 0.0)
    self._pedal_rate = rate
    held_for = float(getattr(self, "_demand_held", 0.0) or 0.0)
    if demand_sign == prev_sign:
        held_for += dt
    self._demand_held = held_for
    # Gain autoadjust, the way the fixed-wing steering learns it: the yaw
    # a full pedal buys on this model, kept per speed band. A decisive
    # demand has to have been held long enough for the tail rotor to be
    # the thing that changed the rate; otherwise the oscillation's own
    # zero-crossing is written down as a tiny authority and every later
    # anti-torque correction is scaled into a whisper.
    qualified = streak >= 1 and held_for >= 1.0 \
        and abs(prev) >= PEDAL_MAX * 0.25
    if qualified and abs(response) >= 3.0 and response * prev > 0.0:
        sample = abs(response) / (abs(prev) / PEDAL_MAX)
        if 8.0 <= sample <= 300.0:
            band = _gs_band(gs)
            bands = getattr(self, "_pedal_authority_b", None)
            if bands is None:
                bands = self._pedal_authority_b = {}
            learned = bands.get(band, 0.0)
            bands[band] = max(15.0, sample) if learned <= 0.0 \
                else max(15.0, 0.5 * learned + 0.5 * sample)
            adapt = getattr(self, "_adapt", None)
            if adapt is not None and getattr(
                    self, "_adaptive_live", lambda: True)():
                adapt.learn(f"pedals.authority.{band}",
                            bands[band], blend=0.5)
                adapt.learn("pedals.authority", bands[band], blend=0.5)
    # The direction the samples never see: a steady demand answered by much
    # less same-direction response than the figure predicts means the figure
    # flatters the model, and every ask scaled against it stays a whisper.
    # An opposing swing is not weakness evidence in a helicopter: torque or
    # a pendulum swing can own that sign while the pedal is already helping.
    est = _pedal_authority_at(self, gs)
    if qualified and held_for >= 1.5 \
            and abs(response) < 0.30 * (abs(prev) / PEDAL_MAX) * est \
            and response * prev >= 0.0:
        weak = getattr(self, "_weak_streak", 0) + 1
    else:
        weak = 0
    self._weak_streak = weak
    if weak >= 6:
        self._weak_streak = 0
        band = _gs_band(gs)
        bands = getattr(self, "_pedal_authority_b", None)
        if bands is not None and bands.get(band, 0.0) > 0.0:
            bands[band] = max(15.0, bands[band] * 0.85)
            learned = bands[band]
        else:
            learned = max(15.0, getattr(
                self, "_pedal_authority", 0.0) * 0.85 or PEDAL_AUTH_NOMINAL)
        self._pedal_authority = learned
        adapt = getattr(self, "_adapt", None)
        if adapt is not None and getattr(
                self, "_adaptive_live", lambda: True)():
            adapt.learn(f"pedals.authority.{band}", learned, blend=0.5)
            adapt.learn("pedals.authority", learned, blend=0.5)
    # Sign voting is dead here too, by the same evidence as the cyclic's:
    # the only environments the helicopter offers the probe are the
    # constrained deck and the pendulum's chaos, and neither measures the
    # axis -- every documented flip inverted a correct channel inside a
    # divergence the loop was losing for other reasons. XP12's pedal axis
    # is standard across the fleet and probe-verified on both the R22 and
    # the S76; a genuinely inverted addon model is a manual entry in the
    # adaptation store, not a coin toss banked in flight.
    return


@dataclass
class HeliState:
    """What the rotorcraft controller remembers between ticks."""

    stage: str = "preflight"
    stage_entered_at: float = 0.0
    # What the flight is for. None until the leg has a destination, so a
    # real latitude/longitude of 0.0 is not mistaken for "no destination".
    dest_lat: float | None = None
    dest_lon: float | None = None
    dest_elev_ft: float = 0.0
    dest_ident: str = ""
    cruise_alt_ft: float = 0.0
    pattern_alt_ft: float = 0.0
    ias_cruise_kt: float = 80.0
    ias_approach_kt: float = 60.0
    # The learned hover collective, per cent depressed.
    coll_trim: float = COLL_TRIM_PCT
    # The learned forward-flight collective and longitudinal cyclic:
    # translational lift wants a different lever than the hover does,
    # and the cruise cyclic is whatever axis holds this model on speed.
    coll_trim_cruise: float = COLL_TRIM_PCT
    # Out-of-ground-effect hover trim, when a store/model provides one.
    # Zero means derive it from the in-ground-effect trim plus the
    # type's ground-effect power offset.
    coll_trim_oge: float = 0.0
    cyclic_trim: float = CYCLIC_TRIM_AIRBORNE
    last_agl_ft: float = 0.0
    last_ias_kt: float = 0.0
    # One-shots.
    systems_sent: bool = False
    start_sent: bool = False
    start_asked_at: float = 0.0
    clutch_sent: bool = False
    gov_sent: bool = False
    rotor_brake_sent: bool = False
    rotor_brake_released: bool = False
    wheel_taxi_done: bool = False
    hover_taxi_done: bool = False
    shutdown_sent: bool = False
    shutdown_secured: bool = False
    shutdown_warned: bool = False
    # IFR was seen and downgraded, once.
    ifr_downgraded: bool = False
    afcs_engaged: bool = False
    # The shutdown cool-down clock.
    shutdown_at: float = 0.0


class RotorcraftFlight:
    """Flies the helicopter the fixed-wing controller cannot.

    Same lifecycle as :class:`AutonomousFlight`: ``begin_flight`` once per
    leg, ``tick`` from the situation loop. The owner's ``state.phase`` is
    kept on the coarse :class:`AutonomousPhase` for anything that watches.
    """

    def __init__(self, owner):
        self.owner = owner
        self.config = owner.config
        self.session = owner.session
        self.sim = owner.sim
        self.get_state = owner.get_state
        self.crew = owner.crew
        self.on_event = owner.on_event
        self.state = HeliState()
        self._profile = DEFAULT_HELI_PROFILE
        self._cat_profile = None
        self._limits = limits_for("", HELICOPTER)
        self._transitioned_owner = ""
        self._last_tick = 0.0
        self._att_at = 0.0
        self._pitch_last = None
        self._bank_last = None
        # The closed-loop axes follow the same switch as the fixed-wing
        # ones: immersion.autonomous_pid off returns every channel to the
        # open-loop constants above.
        self._gains = None
        self._pids: dict = {}
        # The airframe's learned store, shared with the owner: the
        # collective trim and pedal polarity a previous flight measured
        # are this one's starting figures.
        self._adapt = getattr(owner, "_adapt", None)
        self._live_sig = None
        self._warn_stage = ""
        self._wind_warned = {}
        self._vrs_warned = False
        self._tail_margin_warned = False
        self._tq_warned = False
        self._nr_warned = ""
        self._weather_track = None
        self._governor = None
        self._governor_at = 0.0
        self._governor_fault = ""
        self._io_mutex = threading.RLock()
        self._send_generation = 0
        self._last_state = None
        self._tick_serial = 0
        self._protect_serial = -1
        # The situation loop runs faster than a pilot's hand can; the
        # controls are closed-loop, so a few passes a second is plenty and
        # every pass is a SimConnect round trip.
        # Rotorcraft attitude and anti-torque are fast inner loops. The
        # owner already runs the control lane at 20 Hz; throttling this
        # controller to 4 Hz let the live S76 gain tens of degrees per
        # second of yaw/roll between corrections.
        self.TICK_S = 0.05
        self._artstab_saved: list[tuple[str, float]] = []
        self._artstab_identity: tuple[str, str, str] | None = None

    _ARTSTAB_WRITES = (
        ("acf_ASp_lo_rate", "sim/aircraft/artstability/acf_ASp_lo_rate", 1.2),
        ("acf_ASr_lo_rate", "sim/aircraft/artstability/acf_ASr_lo_rate", 1.2),
        ("acf_ASh_lo_rate", "sim/aircraft/artstability/acf_ASh_lo_rate", 1.2),
        ("acf_ASmaxp_lo", "sim/aircraft/artstability/acf_ASmaxp_lo", 0.65),
        ("acf_ASmaxr_lo", "sim/aircraft/artstability/acf_ASmaxr_lo", 0.65),
        ("acf_ASmaxh_lo", "sim/aircraft/artstability/acf_ASmaxh_lo", 0.65),
        ("acf_ASloV", "sim/aircraft/artstability/acf_ASloV", 0.0),
        ("acf_AShiV", "sim/aircraft/artstability/acf_AShiV", 200.0),
        ("art_stab_on", "sim/cockpit/switches/art_stab_on", 1.0),
    )

    def _artstab_identity_for(self, icao: str = "", state=None) -> tuple[str, str, str]:
        sim = (getattr(getattr(self, "owner", None), "sim", None)
               or getattr(self, "sim", None))
        model = str(getattr(sim, "_model", "") or "").strip()
        st = state if state is not None else getattr(self, "_last_state", None)
        code = (icao or self._type_code_now(st) or "").strip().upper()
        title = self._live_title(st)
        return (model, code, title)

    @staticmethod
    def _artstab_identities_conflict(saved, current) -> bool:
        if not saved or not current:
            return False
        s_model, s_code, s_title = saved
        c_model, c_code, c_title = current
        if s_model and c_model and s_model != c_model:
            return True
        if s_code and c_code and s_code != c_code:
            return True
        return bool(
            not (s_model and c_model) and not (s_code and c_code)
            and s_title and c_title and s_title != c_title
        )

    def _restore_xplane_artstab(self, *, state=None, icao: str = "") -> None:
        """Restore any artstab datarefs overwritten for this exact airframe."""
        saved = getattr(self, "_artstab_saved", None)
        if not saved:
            self._artstab_identity = None
            return
        cur_id = self._artstab_identity_for(icao=icao, state=state)
        if self._artstab_identities_conflict(
                getattr(self, "_artstab_identity", None), cur_id):
            # Sim switched airframes: drop the previous model's snapshot
            # rather than stamping its gains onto the new aircraft.
            log.debug("artstab snapshot dropped on airframe change: %s -> %s",
                      getattr(self, "_artstab_identity", None), cur_id)
            self._artstab_saved = []
            self._artstab_identity = None
            self._artstab_done = False
            self._artstab_active = False
            return
        sim = (getattr(getattr(self, "owner", None), "sim", None)
               or getattr(self, "sim", None))
        if sim is None or not getattr(sim, "connected", False):
            return
        dref = getattr(sim, "_dref", None)
        if not callable(dref):
            return
        for path, value in list(saved):
            try:
                dref(path, float(value))
            except Exception:
                log.debug("artstab restore %s raised", path, exc_info=True)
        self._artstab_saved = []
        self._artstab_identity = None
        self._artstab_done = False
        self._artstab_active = False

    def _configure_xplane_artstab(self, icao: str) -> None:
        """Give a stability-bare airframe the inner loop a pilot's hands are.

        XP12 flies the stock R22 exactly as bare as the real machine: every
        artificial-stability gain is zero and the speed band is a knot wide,
        so the airframe is divergent in the hover and the only damping in
        the loop is whatever the control law writes. Meridian's outer loops
        sample a few times a second; the R22's roll/pitch modes need
        correction an order of magnitude faster, and twenty-five liftoffs
        of gain tuning have been the empirical proof that no outer-loop
        composition survives that phase lag. X-Plane's artificial stability
        IS the missing inner loop: it runs inside the flight model at frame
        rate, which is the whole argument. A helicopter with a real AFCS
        arrives with these gains non-zero; writing them only where they are
        absent models the pilot's hands, not a fictitious autopilot, so the
        authority stays small and the speed band wide open.
        """
        sim = getattr(self.owner, "sim", None)
        if getattr(self, "_artstab_done", False):
            return
        if not getattr(sim, "connected", False):
            # The first begin fires before the sim link exists; the writes
            # would vanish and the done flag would eat the retry. The
            # flight-start re-plan calls begin again once connected.
            return
        cur_id = self._artstab_identity_for(icao=icao)
        if getattr(self, "_artstab_saved", None) and self._artstab_identities_conflict(
                getattr(self, "_artstab_identity", None), cur_id):
            self._artstab_saved = []
            self._artstab_identity = None
            self._artstab_active = False
        raw_values = getattr(sim, "_values", None)
        values_dict = raw_values if isinstance(raw_values, dict) else None

        def _read_dref(key: str) -> float | None:
            if values_dict is not None and key in values_dict:
                raw = values_dict.get(key)
            else:
                try:
                    raw = sim.value(key)
                except Exception:
                    return None
                if raw == 0.0 and values_dict is not None \
                        and isinstance(sim, XPlaneSource):
                    # Unreceived dataref on XPlaneSource defaults to 0.0 while
                    # absent from _values; wait until telemetry arrives.
                    return None
            if raw is None:
                return None
            try:
                fval = float(raw)
            except (TypeError, ValueError):
                return None
            return fval if math.isfinite(fval) else None

        have = _read_dref("acf_ASr_lo_rate")
        if have is None:
            # Not yet received from X-Plane: do not overwrite native gains
            # and do not latch _artstab_done so the next tick retries.
            return

        def _is_native(val: float | None) -> bool:
            return (val is not None and abs(val) > 0.01
                    and abs(val - 0.7) > 0.01 and abs(val - 1.2) > 0.01)

        # A non-zero gain is only the airframe's own SAS when it is not one
        # of the figures Meridian itself writes: aircraft files reset on
        # reload, but a sim session that survives the restart keeps the
        # last write, and treating that as native leaves yesterday's
        # authority in place forever.
        if any(_is_native(_read_dref(k))
               for k in ("acf_ASr_lo_rate", "acf_ASp_lo_rate", "acf_ASh_lo_rate")):
            self._artstab_done = True
            self._artstab_active = True
            return
        dref = getattr(sim, "_dref", None)
        if not callable(dref):
            return
        if not getattr(self, "_artstab_saved", None):
            saved = []
            for key, path, _value in self._ARTSTAB_WRITES:
                cur = _read_dref(key)
                if cur is not None:
                    saved.append((path, cur))
            self._artstab_saved = saved
            self._artstab_identity = cur_id
        self._artstab_done = True
        for _key, path, value in self._ARTSTAB_WRITES:
            dref(path, value)
        controls = getattr(sim, "_controls", None)
        if controls is not None and hasattr(controls, "enable_xplane_artstab"):
            # Writing the gains is only half the inner loop: the cyclic
            # path's artstab override silences X-Plane's own augmentation
            # the first time the stick moves, which is why every cascade
            # since has really been the outer loop flying bare.
            controls.enable_xplane_artstab()
        self._artstab_active = True
        log.info("rotorcraft %s: frame-rate stability inner loop written "
                 "(bare-airframe pilot hands)", icao or "?")

    @property
    def _rate_inner_owned(self) -> bool:
        return bool(getattr(self, "_artstab_active", False))

    def _out_rate(self, rate: float, gain: float) -> float:
        """Outer-loop rate damping, zero where a frame-rate inner loop owns it.

        Cascaded control assigns rate to the fast loop and position to the
        slow one. While every write decayed in a frame there WAS no inner
        loop and the outer gains grew their own rate terms to compensate;
        with artificial stability running inside the flight model those
        terms arrive a hundred milliseconds late on top of damping that is
        already applied, and a doubly-damped late cascade is the oscillation
        the live R22 keeps dying in.
        """
        if self._rate_inner_owned:
            return 0.0
        return rate * gain

    @property
    def _use_pids(self) -> bool:
        """The owner's switch, read live."""
        return bool(getattr(self.owner, "_use_pids", True))

    def _type_code_now(self, state=None) -> str:
        """The rotorcraft type, with the filed type as identification fallback.

        Live state identification settles a read or two after the first
        telemetry; the session's value is the fallback when the state has
        none. A silent empty string would otherwise throw away the
        type-specific envelope, powerplant limits, control gains and
        anti-torque direction for the exact light types that need them
        most.
        """
        live = getattr(state, "type_code", "") if state is not None else ""
        code = live if isinstance(live, str) and live.strip() else ""
        if not code:
            aircraft = getattr(getattr(self, "session", None), "aircraft", None)
            raw = getattr(aircraft, "type_code", "") or ""
            if isinstance(raw, str):
                code = raw
        if not code:
            flight = getattr(getattr(self, "config", None), "flight", None)
            code = getattr(flight, "aircraft_type", "") or ""
        return code.strip().upper()

    def _adaptive_live(self) -> bool:
        """Whether adaptation may learn right now, read from live config."""
        imm = getattr(getattr(self.owner, "config", None), "immersion", None)
        if imm is not None and hasattr(imm, "autonomous_adaptive") \
                and not bool(imm.autonomous_adaptive):
            return False
        adaptive = getattr(self.owner, "_adaptive", None)
        if isinstance(adaptive, bool):
            return adaptive
        adapt = getattr(self, "_adapt", None)
        return not (adapt is not None and not getattr(adapt, "enabled", True))

    def _pid(self, channel: str):
        """The loop on one axis, made on first use, gains the type's (or autofly handling override)."""
        pids = getattr(self, "_pids", None)
        if pids is None:
            pids = self._pids = {}
        pid = pids.get(channel)
        if pid is None:
            base_chan = "collective" if channel == "collective_cruise" else channel
            if getattr(self, "_gains", None) is None:
                from . import autofly
                from .control_gains import rotor_gains
                code = self._type_code_now(getattr(self, "_last_state", None))
                title = self._live_title(getattr(self, "_last_state", None))
                gains = rotor_gains(code)
                self._gains = autofly.handling(
                    code, title, gains, aircraft_class=HELICOPTER
                )
            terms = getattr(self._gains, base_chan)
            adapt = getattr(self, "_adapt", None)
            if adapt is not None and self._adaptive_live():
                self._sanitize_rotor_adapt(adapt)
                from .adaptation import AdaptivePid
                pid = AdaptivePid(channel, adapt, terms)
            else:
                from .control import Pid
                pid = Pid(terms)
            pids[channel] = pid
        return pid

    @staticmethod
    def _sanitize_rotor_adapt(adapt) -> None:
        """Drop AdaptivePid-owned trim channels the rotor controller owns itself.

        The rotor controller carries explicit cyclic/pedal/collective
        trims in its own state; an AdaptivePid preload on the same axis
        would double-count them. Schema four drops old stores on load;
        this also prevents a current-schema entry poisoned by an older
        build in this session from re-seeding the integrators.
        """
        trims = getattr(adapt, "trims", None)
        if not isinstance(trims, dict):
            return
        removed = False
        for channel in ("collective", "collective_cruise", "cyclic",
                        "pedals", "rotor"):
            if channel in trims:
                trims.pop(channel, None)
                removed = True
        if removed:
            with contextlib.suppress(Exception):
                adapt._touched = True

    # -- plumbing ---------------------------------------------------------

    def _send(self, name: bytes, value: int) -> bool:
        if getattr(self, "_xp_hover_afcs", False) and name in (
                CYCLIC_LONG_SET, CYCLIC_LAT_SET, PEDAL_SET, TAIL_ROTOR_SET):
            # Once the native hover AFCS is engaged it owns all attitude
            # axes, including yaw mixing. Bypasses elsewhere in the state
            # machine must not silently re-latch those overrides.
            return True
        return self.owner._send_event(name, value)

    def _emit(self, kind: str, text: str, key: str = "") -> None:
        self.owner._emit(kind, text, key=key)

    def _goto(self, stage: str, *, preserve_capture: bool = False) -> None:
        self.state.stage = stage
        if stage in ("hover", "autorotate", "shutdown", "done"):
            # No stale fast-servo tick may restore the previous stage's
            # collective/attitude/pedal after the mode changed. A preserved
            # taxi->hover handoff is still a new slow-law owner, so the old
            # capture lease is fenced here too; the hover hold re-publishes
            # fresh references on its first pass.
            self._deactivate_fast_capture()
        if stage in ("start", "hover", "taxi") and not (
                preserve_capture and stage == "hover"):
            self._lift_at = 0.0
            self._liftoff_freeze_until = 0.0
            self._liftoff_coll = 0.0
            self._weightoff_at = 0.0
            self._xp_afcs_stage = 0
            self._departure_release = False
            self._departure_agl = None
            # Capture the deck-heading target after the valid scenario is
            # really in place. Keeping a target first read before the
            # flight-init teleport made the LOWS S76 chase heading 000
            # from 067, winding full circles around the wrap. Anti-torque
            # now runs before hover, so the reset has to happen at the
            # post-clearance start transition as well.
            self._deck_hdg = None
            self._deck_rate_hdg = None
            self._deck_yaw_rate = 0.0
        if stage == "hover":
            # A transition from wheeled taxi to hover owes the toe brakes an
            # explicit release, not only the parking-brake bit: both toe
            # brakes latched full would keep even a castoring helicopter
            # pinned through the liftoff.
            self._release_surface_brakes(self._last_state)
        if stage == "landing":
            self._touchdown_committed = False
            self._ground_contact_ticks = 0
            self._ground_contact_since = 0.0
        if stage == "taxi":
            self._taxi_want_hdg = None
            self._taxi_progress = 0
            self._taxi_stopped_since = 0.0
            self._taxi_steer_out = 0.0
            self._taxi_prev_hdg = None
            self._taxi_prev_at = 0.0
            self._taxi_route_ref = None
            self._off_path_since = 0.0
            self._taxi_reask = False
            self._taxi_rejoin_override = False
            owner = self.owner
            with contextlib.suppress(Exception):
                owner._taxi_reask = False
        self._land_hdg = None
        self._spot_best_m = 1e9
        self._side_want_kt = 0.0
        if stage != "landing":
            self._spot_nearest_nm = 99.0
        self._approach_speed_cap = None
        if not (preserve_capture and stage == "hover"):
            self.state.stage_entered_at = time.monotonic()
        for pid in getattr(self, "_pids", {}).values():
            pid.reset()
        shown = _STAGE_PHASE.get(stage)
        if shown is not None and shown != self.owner.state.phase:
            self.owner._transition(shown)
        log.info("rotorcraft stage: %s", stage)

    def _io_lock(self) -> threading.RLock:
        """The send/handoff mutex, made lazily for __new__-built tests."""
        lock = getattr(self, "_io_mutex", None)
        if lock is None:
            lock = self._io_mutex = threading.RLock()
        return lock

    def _stop_fast_loop(self, timeout: float = 0.5) -> None:
        """Stop and join the fast attitude thread, if one is running."""
        stop = getattr(self, "_fast_stop", None)
        thread = getattr(self, "_fast_thread", None)
        if stop is not None:
            stop.set()
        if thread is not None and thread is not threading.current_thread():
            with contextlib.suppress(RuntimeError):
                thread.join(timeout=timeout)
            if not thread.is_alive():
                self._fast_thread = None
                self._fast_stop = None

    def _deactivate_fast_capture(self) -> None:
        """Fence the fast attitude loop without performing a full handoff.

        Entering an emergency landing, touchdown/shutdown or a stage that
        writes the axes directly must stop the fast inner loop restoring the
        previous second's collective/attitude/pedal: its 0.8 s lease would
        otherwise keep writing stale references for several ticks after the
        slow loop changed mode. The generation bump fences any in-flight
        tick, the state clear removes the cached references, and the thread
        is stopped/joined (stopping the servo thread is not the full handoff
        -- no surfaces are centred and no overrides are released here).
        """
        lock = self._io_lock()
        with lock:
            self._send_generation = getattr(self, "_send_generation", 0) + 1
            self._fast_active = False
            self._fast_until = 0.0
            self._fast_att_long = False
            self._fast_att_lat = False
            self._fast_pedal_live = False
            self._fast_coll = 0.0
            self._fast_des_pitch = 0.0
            self._fast_des_bank = 0.0
            self._fast_trim_long = 0.0
            self._fast_bias_lat = 0.0
            self._fast_pedal_base = 0.0
            self._fast_protect_coll = None
            self._fast_protect_long = None
        self._stop_fast_loop(timeout=0.3)

    def _fence_fast_if_active(self) -> None:
        if getattr(self, "_fast_active", False) \
                or float(getattr(self, "_fast_until", 0.0) or 0.0) > 0.0:
            self._deactivate_fast_capture()

    def _fast_values_live(self) -> bool:
        """Whether the sim has a fresh telemetry cache for the fast loop.

        X-Plane's UDP value cache does; MSFS and the no-sim scripted plant do
        not. The no-sim adapter still owns a small ``_values`` dictionary for
        model-command aliases, so mere presence of the dictionary is not
        evidence of flight telemetry -- treating it as such makes the fast
        servo fly frozen zeros instead of the plant's state.
        """
        sim = getattr(self.owner, "sim", None)
        values = getattr(sim, "_values", None)
        return bool(isinstance(values, dict) and any(
            key in values for key in (
                "vertical_speed_fpm", "pitch_deg", "roll_rate_degs",
                "pitch_rate_degs")))

    def _ensure_fast_loop(self) -> None:
        """The fast attitude inner loop, running once per process.

        The engine tick reaches the helicopter twice a second; the R22's
        attitude modes need correction an order of magnitude faster, and
        twenty-five liftoffs of slow-loop gain tuning are the empirical
        proof that no composition at that cadence survives the phase lag.
        This thread is the inner loop of the cascade the redesign owes:
        the slow tick publishes attitude references and trims, and the
        fast loop closes attitude and rate against fresh telemetry at
        twelve hertz -- still slow for a rotor, six times faster than
        the loop it replaces.
        """
        existing = getattr(self, "_fast_thread", None)
        existing_stop = getattr(self, "_fast_stop", None)
        if existing is not None and existing.is_alive() \
                and not (existing_stop is not None
                         and existing_stop.is_set()):
            return
        self._fast_active = False
        self._fast_until = 0.0
        stop = self._fast_stop = threading.Event()

        def run() -> None:
            while not stop.is_set():
                if not getattr(self, "_fast_active", False):
                    stop.wait(0.15)
                    continue
                try:
                    self._fast_tick()
                except Exception:
                    log.debug("fast attitude tick failed", exc_info=True)
                stop.wait(0.08)

        self._fast_thread = threading.Thread(
            target=run, daemon=True, name="heli-fast-att")
        self._fast_thread.start()

    def _fast_tick(self) -> None:
        """Serialized fast inner-loop tick with a handoff generation guard."""
        lock = self._io_lock()
        with lock:
            if not getattr(self, "_fast_active", False):
                return
            generation = getattr(self, "_send_generation", 0)
            self._fast_tick_locked(generation)

    def _fast_tick_locked(self, generation: int = 0) -> None:
        """One inner-loop iteration: capture the published attitude fast.

        Composition is the slow capture's own cascade, evaluated fresh:
        drift picks the small attitude needed to accelerate against it,
        the attitude loop captures that reference, and rate damping --
        clean telemetry at this cadence rather than the aliased leftovers
        of the two-hertz tick -- does most of the work. The trims and the
        reference bases stay the slow loop's; they are slow by nature.
        """
        if generation != getattr(self, "_send_generation", 0) \
                or not getattr(self, "_fast_active", False):
            return
        if time.monotonic() > float(getattr(self, "_fast_until", 0.0) or 0.0):
            # Dead-man: the capture stopped refreshing, so the hover's own
            # law owns the axes now. Writing stale references past the
            # handoff is two writers on one servo.
            self._fast_active = False
            self._fast_att_long = False
            self._fast_att_lat = False
            self._fast_pedal_live = False
            return
        sim = getattr(self.owner, "sim", None)
        values = getattr(sim, "_values", None)
        if not values:
            return
        lock = getattr(sim, "_lock", None)
        if lock is not None:
            with lock:
                snap = dict(values)
        else:
            snap = dict(values)
        pitch = float(snap.get("pitch_deg", 0.0) or 0.0)
        bank = float(snap.get("bank_deg", 0.0) or 0.0)
        pr = float(snap.get("pitch_rate_degs", 0.0) or 0.0)
        br = float(snap.get("roll_rate_degs", 0.0) or 0.0)
        # A pure attitude-rate servo: the slow laws -- capture, hover,
        # departure precision -- own every velocity and drift decision
        # and publish the attitude they want held; this loop owes only
        # closing that reference against fresh telemetry with real rate
        # damping. Bandwidth separation is the whole stability argument:
        # guidance at two hertz, attitude at twelve, never the two
        # frequencies mixed in one composition again.
        des_p = float(getattr(self, "_fast_des_pitch", 0.0) or 0.0)
        des_b = float(getattr(self, "_fast_des_bank", 0.0) or 0.0)
        trim_long = float(getattr(self, "_fast_trim_long", 0.0) or 0.0)
        bias_lat = float(getattr(self, "_fast_bias_lat", 0.0) or 0.0)
        # Two compositions share the one damper. Where guidance knows the
        # attitude it wants -- the hover, the capture, the precision end
        # of an approach -- the loop closes that reference. Everywhere
        # else the slow law's axis IS the position demand, and what the
        # two-hertz write cannot do is damp the rate excursions that
        # build between its ticks: the live R22's forward-flight dive
        # was an undamped pitch rate runaway at a hundred knots, not a
        # guidance error. Rate damping is the servo's irreducible core;
        # the attitude term is a per-axis option on top of it.
        att_long = (des_p - pitch) * 120.0             if getattr(self, "_fast_att_long", False) else 0.0
        att_lat = (des_b - bank) * 110.0             if getattr(self, "_fast_att_lat", False) else 0.0
        protect_long = getattr(self, "_fast_protect_long", None)
        if protect_long is not None:
            # An envelope protection write is the final authority on the
            # axis until the slow loop next composes it: the fast servo
            # carries that exact demand instead of restoring the cached
            # pre-protection trim underneath it.
            long_axis = int(_clamp(float(protect_long),
                                   -CYCLIC_MAX, CYCLIC_MAX))
        else:
            long_axis = int(_clamp(
                trim_long + att_long - pr * 90.0,
                -7000.0, float(CYCLIC_MAX)))
        lat_axis = int(_clamp(
            bias_lat + att_lat - br * 90.0,
            -4500.0, 4500.0))
        self._send(CYCLIC_LONG_SET, long_axis * _cyclic_dir(self))
        self._send(CYCLIC_LAT_SET, lat_axis)
        # The zoom is a seconds-scale event invisible to a two-hertz
        # vertical loop: by the first slow sample the liftoff has the
        # energy, and buying it back is the translation every bad run
        # dies in. Damping vertical speed here costs nothing in the
        # steady hover -- the term vanishes at zero rate -- and taxes
        # only the fast motion that is the zoom itself.
        protect_coll = getattr(self, "_fast_protect_coll", None)
        if protect_coll is not None:
            self._collective(float(protect_coll), update_reference=False)
        else:
            coll = float(getattr(self, "_fast_coll", 0.0) or 0.0)
            if coll > 5.0:
                vs = float(snap.get("vertical_speed_fpm", 0.0) or 0.0)
                # The pilot's lever runs the whole 0..100 range: heavy
                # twins hover near 65 and climb into the eighties, and a
                # fleet-wide 65 ceiling silently clipped every slow-law
                # demand above it at the fast cadence. Keep the low
                # ground-idle floor; the upper bound is full travel.
                self._collective(_clamp(coll - vs * 0.012, 10.0, 100.0),
                                 update_reference=False)
        # Yaw is the third channel of the same argument. Spiral divergence
        # is a yaw-roll mode: the nose wanders at two-hertz correction
        # rates, sideslip banks the disc, the bank drops the nose, and by
        # the time the slow loop's pedal arrives the spiral is the flight.
        # The live R22's cruise excursions wound the heading through a
        # hundred degrees a minute with the pedal composition correct on
        # every slow tick. Damping here is the same pilot foot the capture
        # already proved, at the rate the mode actually lives at.
        if getattr(self, "_fast_pedal_live", False):
            yr = float(snap.get("yaw_rate_degs", 0.0) or 0.0)
            pedal_base = float(getattr(self, "_fast_pedal_base", 0.0) or 0.0)
            damp = (-yr / DECK_PEDAL_AUTHORITY * PEDAL_MAX * 0.6
                    * _pedal_dir(self))
            self._send_tail_rotor(int(_clamp(
                pedal_base + damp, -PEDAL_MAX, PEDAL_MAX)))

    def _send_tail_rotor(self, pedal: int, *, immediate: bool = False) -> None:
        """Send yaw command via signed pedal event, falling back cleanly."""
        pedal = int(_clamp(int(pedal), -AXIS_MAX, AXIS_MAX))
        # Centring the pedals for handoff/landing/shutdown must never be
        # rate-limited: at a 50 ms tick the slew limiter moves only about
        # 1200 counts toward zero, leaving the tail rotor deflected after
        # the release. A zero command is always immediate for the same
        # safety reason.
        if pedal == 0:
            immediate = True
        # The pedal is a physical control, not a relay: the capture loop
        # can legitimately ask for a large correction, but reversing most
        # of the pedal travel inside one 50 ms tick only excites the yaw
        # axis it is trying to damp. The first command in a run is
        # allowed through whole (it carries the anti-torque feedforward);
        # subsequent travel is slewed at roughly three quarters of full
        # pedal per second, still brisk for a pilot's foot but no longer
        # a bang-bang input.
        now = time.monotonic()
        last = getattr(self, "_pedal_output", None)
        last_at = getattr(self, "_pedal_output_at", None)
        if not immediate and last is not None and last_at is not None:
            travel = int(24000.0 * max(0.01, min(0.2, now - float(last_at))))
            pedal = int(_clamp(pedal, int(last) - travel,
                               int(last) + travel))
        self._pedal_output = pedal
        self._pedal_output_at = now
        if self._send(PEDAL_SET, pedal):
            return
        if isinstance(getattr(self, "sim", None), SimConnectSource):
            # The signed rudder axis carries full left and right pedal
            # travel when the helicopter's own event is absent. Ask it
            # before the tail-rotor speed axis, whose unipolar command
            # cannot represent a left-pedal input unambiguously.
            if self._send(b"AXIS_RUDDER_SET", pedal):
                return
            if self._send(b"RUDDER_SET", pedal):
                return
            # Last resort for a model exposing only the 0..16384 speed
            # command: map the full signed travel across the whole range.
            unipolar = int(round(
                (pedal + float(AXIS_MAX)) / (2.0 * AXIS_MAX) * AXIS_MAX))
            self._send(TAIL_ROTOR_SET, int(_clamp(
                unipolar, 0.0, float(AXIS_MAX))))
        else:
            self._send(TAIL_ROTOR_SET, pedal)

    def _is_wheeled(self, state=None) -> bool:
        cat = getattr(self, "_cat_profile", None)
        if cat is not None:
            if getattr(cat, "gear_kind", "").startswith("wheeled"):
                return True
            if getattr(cat, "gear_kind", ""):
                return False
        if state is not None:
            retract = getattr(state, "retractable_gear", None)
            if retract is True:
                return True
        # A controller constructed without begin() (many focused tests) can
        # still discover the gear kind from the type/state catalog.
        try:
            from . import aircraft_catalog
            st = state if state is not None else getattr(self, "_last_state", None)
            code = self._type_code_now(st)
            title = (getattr(getattr(self.session, "aircraft", None),
                             "title", "") or
                     (getattr(st, "title", "") if st is not None else ""))
            if not code and not title and not str(
                    getattr(st, "category", "") or ""):
                return False
            profile = aircraft_catalog.profile_for(code, title, state=st)
            return str(getattr(profile, "gear_kind", "")).startswith("wheeled")
        except Exception:
            return False

    def _is_castoring_wheel(self, state) -> bool:
        """Free-castoring wheel detection for a rotorcraft.

        The catalog exposes castoring beside the wheeled gear kind while
        keeping ``gear_kind`` wheeled_fixed/wheeled_retract/skid; the
        controller also reads the sim's own flag and the shared tailwheel
        detector for profiles built by older callers or stubs.
        """
        if not self._is_wheeled(state):
            return False
        cat = getattr(self, "_cat_profile", None)
        if cat is not None and getattr(cat, "castoring", False):
            return True
        seen = getattr(state, "castoring_wheel", None)
        if seen is not None:
            return bool(seen)
        for attr in ("nosewheel_castoring", "castoring_nosewheel",
                     "free_castoring"):
            seen = getattr(state, attr, None)
            if seen is not None:
                return bool(seen)
        try:
            return bool(tailwheel.is_castoring(state))
        except Exception:
            return False

    def _source_xplane(self, state=None) -> bool:
        sim = (getattr(getattr(self, "owner", None), "sim", None)
               or getattr(self, "sim", None))
        holder = sim if sim is not None else self
        return source_is_xplane(holder, state)


    def _checklist(self, name: str) -> None:
        request = getattr(self.owner, "_run_checklist_for_phase", None)
        if request is not None:
            request(name)
            return
        owner_state = getattr(self.owner, "state", None)
        done = getattr(owner_state, "checklists_completed", None)
        if done is None:
            done = set()
            if owner_state is not None:
                with contextlib.suppress(Exception):
                    owner_state.checklists_completed = done
        if name in done:
            return
        runner = getattr(self.crew, "checklists", None)
        active = bool(getattr(self.owner, "_checklist_active", ""))
        hw = getattr(runner, "has_work", None) if runner is not None else None
        busy = hw if isinstance(hw, bool) else bool(getattr(runner, "waiting", False))
        if runner is not None and (busy or active):
            deferred = list(getattr(self.owner.state, "checklist_deferred", []))
            if name not in deferred:
                deferred.append(name)
            self.owner.state.checklist_deferred = deferred
            return
        if runner is not None:
            runner.start(name)
            self.owner._checklist_active = name
            self.owner._checklist_active_since = time.monotonic()
            self.owner._checklist_seen_running = False
        done.add(name)

    def _elapsed(self) -> float:
        return time.monotonic() - self.state.stage_entered_at

    def handoff(self) -> None:
        """Center cyclic/pedals, disengage AFCS holds, and release sim overrides."""
        # The fast inner loop goes silent first: still writing the last
        # published attitude after the overrides are released would re-latch
        # them on the very next tick, and the handoff would be the release
        # that never happened. Bump the generation and stop the thread
        # before centering so no in-flight tick can write after the release.
        self._send_generation = getattr(self, "_send_generation", 0) + 1
        self._fast_active = False
        self._fast_until = 0.0
        stop = getattr(self, "_fast_stop", None)
        if stop is not None:
            stop.set()
        with self._io_lock():
            try:
                self._send(CYCLIC_LONG_SET, 0)
                self._send(CYCLIC_LAT_SET, 0)
                self._send_tail_rotor(0, immediate=True)
                self._send(STEERING_SET, 0)
                if getattr(self.state, "afcs_engaged", False):
                    self._send(b"AUTOPILOT_OFF", 0)
                    self.state.afcs_engaged = False
                self._restore_xplane_artstab()
                sim = (getattr(getattr(self, "owner", None), "sim", None)
                       or getattr(self, "sim", None))
                if sim is not None and hasattr(sim, "release_overrides"):
                    sim.release_overrides()
                else:
                    self._send(b"RELEASE_OVERRIDES", 0)
            except Exception:
                log.debug("rotorcraft handoff raised", exc_info=True)
        thread = getattr(self, "_fast_thread", None)
        if thread is not None and thread is not threading.current_thread():
            with contextlib.suppress(RuntimeError):
                thread.join(timeout=0.5)
            if not thread.is_alive():
                self._fast_thread = None
                self._fast_stop = None

    # -- entry ------------------------------------------------------------

    def _reset_leg_scratch(self) -> None:
        """Per-leg controller memory a chained leg must not inherit.

        ``self.state`` is replaced by a fresh HeliState each leg, but the
        controller's own scratch lives on the object: waypoint progress,
        debounce clocks, hover/capture latches and the fast servo's cached
        commands. Left behind, the second leg flies the first leg's ghosts.
        """
        self._gains = None
        self._pids = {}
        self._artstab_done = False
        self._artstab_active = False
        self._touchdown_committed = False
        self._ground_contact_ticks = 0
        self._ground_contact_since = 0.0
        self._taxi_stopped_since = 0.0
        self._taxi_brake_check_at = 0.0
        self._taxi_want_hdg = None
        self._taxi_progress = 0
        self._taxi_steer_out = 0.0
        self._taxi_prev_hdg = None
        self._taxi_prev_at = 0.0
        self._taxi_route_ref = None
        self._off_path_since = 0.0
        self._off_path_warned_at = 0.0
        self._taxi_reask = False
        self._taxi_reasks = 0
        self._taxi_rejoin_override = False
        self._hover_taxi_cross_track_m = 0.0
        self._last_liftoff_gates = {}
        self._engine_stop_retry_at = 0.0
        self._deck_rpm_wait_since = 0.0
        self._send_generation = getattr(self, "_send_generation", 0) + 1
        self._fast_active = False
        self._fast_until = 0.0
        self._last_tick = 0.0
        self._heli_wp_index = 0
        self._engine_lost_since = 0.0
        self._autorotate_from = ""
        self._wind_limit_warned = False
        self._wind_warned = {}
        self._land_wind_dir = None
        self._land_wind_speed = 0.0
        self._hover_stable_at = 0.0
        self._coll_trim_learn_at = 0.0
        self._coll_trim_cruise_at = 0.0
        self._hv_dwell_since = 0.0
        self._hv_dwell_stage = ""
        self._hv_warned_stage = ""
        self._vrs_warned = False
        self._vrs_since = 0.0
        self._tail_margin_warned = False
        self._warn_stage = ""
        self._touchdown_sink_fpm = 0.0
        self._touchdown_bank_deg = 0.0
        self._touchdown_drift_kt = 0.0
        self._touchdown_yaw_rate = 0.0
        self._touchdown_hard = False
        self._go_around_said_at = 0.0
        self._last_air_vs_fpm = 0.0
        self._rotor_green_since = 0.0
        self._spin_unload = False
        self._spin_fast_since = 0.0
        self._spin_quiet_since = 0.0
        self._capture_pitch_trim = 0.0
        self._capture_pitch_trim_at = 0.0
        self._capture_vs_trim = 0.0
        self._capture_done = False
        self._capture_quiet_at = 0.0
        self._capture_diag_at = 0.0
        self._commit_done = False
        self._turn_commit = 0
        self._demand_held = 0.0
        self._demand_entry_rate = 0.0
        self._demand_streak = 0
        self._pedal_demand = None
        self._pedal_hdg = None
        self._pedal_at = 0.0
        self._pedal_rate = 0.0
        self._weak_streak = 0
        self._large_yaw_sign = 0
        self._large_yaw_since = 0.0
        self._yaw_dbg = (0.0, 0.0, 0, 0, 0.0)
        self._yaw_trim_at = 0.0
        self._air_yaw_hdg = None
        self._air_yaw_at = 0.0
        self._air_yaw_rate = 0.0
        self._cyc_at = 0.0
        self._att_at = 0.0
        self._pitch_last = None
        self._bank_last = None
        self._pedal_output = None
        self._pedal_output_at = None
        self._throttle_last = None
        self._throttle_at = 0.0
        self._prev_coll = 0.0
        self._collective_demand_pct = 0.0
        self._collective_last_pct = 0.0
        self._settled_at = None
        self._g_warned = False
        self._low_g_warned = False
        self._weather_track = None
        self._weather_reclearance_at = 0.0
        self._overdue_said = ""
        self._start_overdue_said = ""
        self._final_announced = False
        self._axis_diag_at = 0.0
        self._axis_long_dbg = None
        self._axis_lat_dbg = None
        self._axis_pedal_dbg = None
        self._gate_log_at = 0.0
        self._skate_log_at = 0.0
        self._deck_hdg = None
        self._deck_rate_hdg = None
        self._deck_rate_at = 0.0
        self._deck_yaw_rate = 0.0
        self._yaw_trim_travel = 0.0
        self._deck_height_baseline = None
        self._deck_long_axis = 0.0
        self._deck_pitch = 0.0
        self._land_hdg = None
        self._spot_best_m = 1e9
        self._spot_nearest_nm = 99.0
        self._side_want_kt = 0.0
        self._lift_at = 0.0
        self._liftoff_coll = 0.0
        self._liftoff_freeze_until = 0.0
        self._lift_coll = 0.0
        self._lift_coll_at = 0.0
        self._lift_pitch = None
        self._lift_bank = None
        self._lift_att_at = 0.0
        self._weightoff_at = 0.0
        self._weightoff_confirmed = False
        self._weightoff_low_since = 0.0
        self._weightless_since = 0.0
        self._hang_pitch = None
        self._hang_bank = None
        self._hang_quiet_since = 0.0
        self._hover_vs_accel = 0.0
        self._hover_vs_integral = None
        self._hover_vs_prev = None
        self._hover_vs_prev_at = 0.0
        self._hover_diag_at = 0.0
        self._vertical_coll_at = 0.0
        self._afcs_ready_since = 0.0
        self._xp_afcs_stage = 0
        self._xp_afcs_stage_at = 0.0
        self._xp_hover_afcs = False
        self._departure_release = False
        self._departure_agl = None
        self._clutch_asked_at = 0.0
        self._fast_att_long = False
        self._fast_att_lat = False
        self._fast_pedal_live = False
        self._fast_coll = 0.0
        self._fast_des_bank = 0.0
        self._fast_des_pitch = 0.0
        self._fast_bias_lat = 0.0
        self._fast_pedal_base = 0.0
        self._fast_trim_long = 0.0
        self._fast_protect_coll = None
        self._fast_protect_long = None

    # -- live aircraft identity and adaptation -----------------------------

    def _live_title(self, state=None) -> str:
        raw = getattr(state, "title", "") if state is not None else ""
        if isinstance(raw, str) and raw.strip():
            return raw.strip()
        aircraft = getattr(getattr(self, "session", None), "aircraft", None)
        raw = getattr(aircraft, "title", "") or ""
        return raw.strip() if isinstance(raw, str) else ""

    def _live_identity(self, state=None) -> tuple[str, str]:
        """The current (title, type) from the owner's live identification."""
        owner = getattr(self, "owner", None)
        identify = getattr(owner, "_aircraft_identity", None)
        if callable(identify):
            try:
                title, code = identify(state)
                return str(title or ""), str(code or "").strip().upper()
            except Exception:
                log.debug("rotorcraft live identity lookup failed", exc_info=True)
        return self._live_title(state), self._type_code_now(state)

    def _load_adaptation_state(self, adapt) -> None:
        """Load the rotorcraft's own trims from *adapt*, bounded."""
        self._adapt = adapt
        profile_hover = float(getattr(self._profile, "hover_coll_pct", COLL_TRIM_PCT)
                              or COLL_TRIM_PCT)
        if adapt is not None and getattr(adapt, "enabled", False):
            self._sanitize_rotor_adapt(adapt)
            self.state.coll_trim = self._clamp_coll_trim(
                adapt.value("coll_trim", profile_hover))
            self.state.coll_trim_cruise = self._clamp_coll_trim(
                adapt.value("coll.trim.cruise", self.state.coll_trim))
            oge = float(adapt.value("coll.trim.oge", 0.0) or 0.0)
            self.state.coll_trim_oge = (
                _clamp(oge, COLL_TRIM_MIN, 100.0) if oge > 0.0 else 0.0)
            # A trim learned past the stick's travel during a diverged
            # flight is not a trim, it is the integral winding up.
            self.state.cyclic_trim = self._clamp_cyclic_trim(
                adapt.value("cyclic.trim", CYCLIC_TRIM_AIRBORNE))
            self._pedal_flip = adapt.value("pedals.flip", 0.0) > 0.5
            # An explicit manual inversion in the adaptation store is the
            # pilot's own fix for an addon wired backwards. Preserve it
            # for every source, SimConnect and X-Plane included.
            self._pedal_votes = int(adapt.signs.get("pedals", 0))
            self._cyclic_flip = adapt.value("cyclic.flip", 0.0) > 0.5
            self._cyclic_votes = int(adapt.signs.get("cyclic", 0))
            self._pedal_authority_b = {
                i: v for i in range(6)
                if (v := adapt.value(f"pedals.authority.{i}", 0.0)) > 0.0}
            self._pedal_authority = adapt.value("pedals.authority", 0.0)
            self._yaw_trim_err = _clamp(
                adapt.value("pedals.anti_torque", 0.0), -50.0, 50.0)
        else:
            self.state.coll_trim = _clamp(profile_hover,
                                          COLL_TRIM_MIN, COLL_TRIM_MAX)
            self.state.coll_trim_cruise = self.state.coll_trim
            self.state.coll_trim_oge = 0.0
            self.state.cyclic_trim = CYCLIC_TRIM_AIRBORNE
            self._yaw_trim_err = 0.0
            self._pedal_flip = False
            self._pedal_votes = 0
            self._pedal_authority_b = {}
            self._pedal_authority = 0.0
            self._cyclic_flip = False
            self._cyclic_votes = 0

    def _sync_live_adaptation(self, state) -> bool:
        """Re-resolve identity/adaptation/switches while the flight runs.

        The owner resolves the live store each tick; this controller
        mirrors it and rebuilds its own type-dependent caches (gains,
        PIDs, profile, limits, trims, flips, authority) whenever the
        aeroplane identification, the adaptation store object, or the
        adaptive/PID switches move under it.
        """
        owner = getattr(self, "owner", None)
        sync = getattr(owner, "_sync_adaptation", None)
        if callable(sync):
            try:
                sync(state)
            except Exception:
                log.debug("rotorcraft adaptation sync failed", exc_info=True)
        adapt = getattr(owner, "_adapt", None)
        title, code = self._live_identity(state)
        adaptive = bool(self._adaptive_live())
        pids_on = bool(self._use_pids)
        signature = (title, code, id(adapt), adaptive, pids_on)
        previous = getattr(self, "_live_sig", None)
        if previous is None:
            self._live_sig = signature
            return False
        if previous == signature:
            return False
        identity_changed = previous[0] != title or previous[1] != code
        self._live_sig = signature
        if identity_changed:
            from . import aircraft_catalog
            self._deactivate_fast_capture()
            self._gains = None
            self._profile = heli_profile_for(code)
            self._limits = limits_for(code, HELICOPTER)
            self._cat_profile = aircraft_catalog.profile_for(
                code, title, state=state)
            if isinstance(getattr(owner, "sim", None), XPlaneSource):
                self._restore_xplane_artstab(state=state, icao=code)
                self._artstab_done = False
                self._artstab_active = False
                self._configure_xplane_artstab(code)
        self._pids = {}
        self._gains = None
        self._governor = None
        self._governor_at = 0.0
        self._governor_fault = ""
        self._load_adaptation_state(adapt)
        if code == "S76" and isinstance(
                getattr(owner, "sim", None), XPlaneSource):
            self._cyclic_flip = False
        return True

    @staticmethod
    def _clamp_coll_trim(value) -> float:
        try:
            v = float(value)
        except (TypeError, ValueError):
            return COLL_TRIM_PCT
        if not math.isfinite(v):
            return COLL_TRIM_PCT
        return _clamp(v, COLL_TRIM_MIN, COLL_TRIM_MAX)

    @staticmethod
    def _clamp_cyclic_trim(value) -> float:
        try:
            v = float(value)
        except (TypeError, ValueError):
            return CYCLIC_TRIM_AIRBORNE
        if not math.isfinite(v):
            return CYCLIC_TRIM_AIRBORNE
        return _clamp(v, -CYCLIC_TRIM_LIMIT, CYCLIC_TRIM_LIMIT)

    def _collective_position_for_learning(self, state) -> float | None:
        """Published physical collective position, or None when not trusted.

        A sensor the model does not publish is not a zero. When Meridian
        owns the lever override, X-Plane synthesises the actuator
        position from our own command, so learning a trim from that
        feedback would teach the loop its own output.
        """
        pos = _collective_position(state)
        if pos is None:
            return None
        if getattr(state, "collective_override", False) \
                or getattr(state, "collective_position_from_override", False):
            return None
        sim = getattr(self.owner, "sim", None)
        controls = getattr(sim, "_controls", None)
        latched = getattr(controls, "_latched_overrides", ()) or ()
        if "override_prop_pitch" in latched:
            return None
        return pos

    def begin(self, session) -> None:
        """A new leg (or a chained one): everything is re-planned."""
        self.session = session
        self.state = HeliState()
        self._final_announced = False
        self._stop_fast_loop()
        self._reset_leg_scratch()
        # A new leg never inherits the last one's capture handoff: the fast
        # inner loop starts silent until this leg's capture publishes.
        self._fast_active = False
        self._fast_until = 0.0
        from . import aircraft_catalog

        try:
            state_now = self.owner.get_state()
        except Exception:
            state_now = None
        sync = getattr(self.owner, "_sync_adaptation", None)
        if callable(sync):
            try:
                sync(state_now)
            except Exception:
                log.debug("rotorcraft begin adaptation sync failed",
                          exc_info=True)
        icao = self._type_code_now(state_now)
        title = self._live_title(state_now)
        self._profile = heli_profile_for(icao)
        # What this airframe has taught before is the leg's starting
        # figure: the hover collective the last flight converged to,
        # and the pedal polarity it was measured to have. The type's own
        # hover figure is the prior; without it the fleet default is nearly
        # triple an R22's lever and a cold adaptation store balloons the
        # check hover instead of capturing it.
        self._load_adaptation_state(getattr(self.owner, "_adapt", None))
        self._cat_profile = aircraft_catalog.profile_for(icao, title, state=state_now)
        if icao == "S76" and isinstance(getattr(self.owner, "sim", None), XPlaneSource):
            # The isolated actuator probe established the stock XP12 S76's
            # documented sense: positive longitudinal cyclic is aft/nose-up.
            # The apparent inversion in the crashed liftoffs was the coupled
            # artificial-stability loop and the collective step, not reverse
            # actuator wiring, so no type-specific flip belongs here.
            self._cyclic_flip = False
        if isinstance(getattr(self.owner, "sim", None), XPlaneSource):
            self._configure_xplane_artstab(icao)
        self._profile = heli_profile_for(icao)
        self._limits = limits_for(icao, HELICOPTER)
        self._live_sig = (
            title, icao, id(getattr(self.owner, "_adapt", None)),
            bool(self._adaptive_live()), bool(self._use_pids))
        self._governor = None
        self._governor_at = 0.0
        self._governor_fault = ""
        self._tq_warned = False
        self._nr_warned = ""
        dest = session.destination
        if dest is not None:
            # One coordinate source for distance, spot and nose: the
            # helipad where the field publishes one, else the airport.
            # _desired_track used to prefer the helipad while distance and
            # landing used the airport reference, pointing the nose at one
            # point and flying the approach to another.
            lat = getattr(dest, "helipad_lat", None)
            if lat is None:
                lat = getattr(dest, "lat", None)
            lon = getattr(dest, "helipad_lon", None)
            if lon is None:
                lon = getattr(dest, "lon", None)
            self.state.dest_lat = float(lat) if lat is not None else None
            self.state.dest_lon = float(lon) if lon is not None else None
            self.state.dest_elev_ft = float(
                getattr(dest, "elev_ft", 0.0) or 0.0)
            self.state.dest_ident = getattr(dest, "ident", "") or ""
        cruise = session.cruise_altitude_ft or 3000.0
        ceiling = self._profile.ceiling_ft
        if state_now is not None:
            # The owner's shared ceiling logic also applies the oxygen /
            # pressurisation cap; a helicopter's published service ceiling
            # is not permission to plan an unpressurised cabin into the
            # hypoxia heights.
            model_ceiling = 0.0
            ceiling_for = getattr(self.owner, "_model_ceiling", None)
            if callable(ceiling_for):
                try:
                    model_ceiling = float(ceiling_for(state_now) or 0.0)
                except Exception:
                    model_ceiling = 0.0
            if not model_ceiling:
                model_ceiling = (
                    float(getattr(state_now, "service_ceiling_ft", 0.0) or 0.0)
                    or float(getattr(state_now, "design_cruise_alt_ft", 0.0)
                             or 0.0))
            if model_ceiling > 0.0:
                ceiling = model_ceiling
            # A model that declares its own barber pole or design Vc narrows
            # the type table's generic never-exceed speed.
            model_vne = min((v for v in (
                float(getattr(state_now, "barber_pole_kt", 0.0) or 0.0),
                float(getattr(state_now, "design_vc_kt", 0.0) or 0.0),
            ) if v > 0.0), default=0.0)
            if model_vne > 0.0:
                self._profile = replace(
                    self._profile,
                    max_ias_kt=min(self._profile.max_ias_kt, model_vne))
        # The circuit height is above the destination's ground, not a
        # share of the cruise level. A high field wins over the type's
        # ceiling figure here: clipping the circuit back to a lower cruise
        # altitude can put the pattern underground. Where the filed level
        # is lower than the circuit, the climb's target is the circuit.
        self.state.pattern_alt_ft = max(
            self.state.dest_elev_ft + PATTERN_AGL_FT, 1500.0)
        departure = getattr(session, "departure", None)
        dep_elev = float(getattr(departure, "elev_ft", 0.0) or 0.0)
        endpoint_floor = max(dep_elev, self.state.dest_elev_ft) + 1000.0
        self.state.cruise_alt_ft = max(
            min(cruise, ceiling), self.state.pattern_alt_ft, endpoint_floor)
        speeds = speeds_for(icao, HELICOPTER)
        self.state.ias_approach_kt = (
            float(speeds.vapp or 0.0) or self._profile.ias_approach_kt)
        self.state.ias_cruise_kt = self._profile.ias_cruise_kt
        # The airborne hand-off needs positive evidence of flight, not the
        # absence of a ground flag: the simulator link reports connected
        # before the first telemetry streams in, and the all-zeroes picture
        # that arrives first -- no airspeed, no height, no weight-on-wheels
        # answer -- matches the low-and-slow branch below. A flight begun
        # against that picture skipped preflight, start and hover for a
        # helicopter sitting dark on the ramp. Height or speed is what a
        # hovering machine still owes the air; zero of both is the deck.
        agl_now = float(getattr(state_now, "altitude_agl_ft", 0.0) or 0.0) \
            if state_now is not None else 0.0
        ias_now = float(getattr(state_now, "indicated_airspeed_kt", 0.0) or 0.0) \
            if state_now is not None else 0.0
        airborne_evidence = agl_now > 1.0 or ias_now > 20.0
        if state_now is not None and getattr(state_now, "connected", False) \
                and getattr(state_now, "on_ground", True) is False \
                and airborne_evidence:
            s_phase = str(getattr(getattr(session, "phase", None), "value", "") or "").lower()
            alt = float(getattr(state_now, "altitude_ft", 0.0) or 0.0)
            agl = agl_now
            ias = ias_now
            if s_phase in ("approach", "landing"):
                self._goto("approach")
            elif s_phase == "descent" or alt > self.state.cruise_alt_ft + 400.0:
                self._goto("descent")
            elif abs(alt - self.state.cruise_alt_ft) <= 400.0:
                self._goto("cruise")
            elif ias < self._profile.transition_kt and agl < 150.0:
                self._goto("departure")
            else:
                self._goto("climb")
        else:
            self._goto("preflight")

    # -- the loop ---------------------------------------------------------

    def tick(self, state) -> None:
        """One pass of the flight, at whatever rate the situation loop runs."""
        if state is None or not getattr(state, "connected", False):
            return
        if getattr(state, "paused", False) or getattr(state, "stalled", False):
            return
        if getattr(state, "relocated", False):
            self._pedal_at = 0.0
            self._cyc_at = 0.0
            self._att_at = 0.0
            self._deck_hdg = None
            self._deck_rate_hdg = None
            self._deck_rate_at = 0.0
            self._yaw_trim_at = 0.0
            self._air_yaw_hdg = None
            self._air_yaw_at = 0.0
            self._hover_vs_prev = None
            self._hover_vs_prev_at = 0.0
            self._lift_pitch = None
            self._lift_bank = None
            self._lift_att_at = 0.0
            self._capture_pitch_trim_at = 0.0
            self._vertical_coll_at = 0.0
            self._lift_coll_at = 0.0
            self._land_hdg = None
            self._touchdown_committed = False
            self._ground_contact_ticks = 0
            self._ground_contact_since = 0.0
            self._taxi_stopped_since = 0.0
            for pid in getattr(self, "_pids", {}).values():
                pid.reset(pid.output)
            return
        # The owner gave up (a timeout, an exception): hands off, whatever
        # stage this was in.
        if self.owner.state.phase == AutonomousPhase.ERROR:
            return
        now = time.monotonic()
        if self._last_tick is not None and self._last_tick != 0.0 \
                and now - self._last_tick < self.TICK_S:
            return
        self._last_tick = now
        self._last_state = state
        self._sync_live_adaptation(state)
        self._tick_serial = getattr(self, "_tick_serial", 0) + 1
        # A chained leg: the owner's chain phase has loaded the next flight
        # plan and put the session back to PREFLIGHT; this controller
        # re-plans for it rather than starting a new object.
        if self.state.stage == "done":
            phase = self.owner.state.phase
            if phase == AutonomousPhase.PREFLIGHT:
                self.begin(self.session)
                return
            if phase == AutonomousPhase.CHAIN_NEXT:
                # Drive the owner's chain step here: the fixed-wing phase
                # loop is bypassed for a helicopter.
                self.owner._phase_chain_next(state, time.monotonic())
                phase = self.owner.state.phase
                if phase == AutonomousPhase.PREFLIGHT:
                    self.begin(self.session)
                elif phase in (AutonomousPhase.SHUTDOWN,
                               AutonomousPhase.COMPLETE):
                    # The chain found nothing more: the flight is over.
                    self._finish()
                return
            if phase in (AutonomousPhase.COMPLETE, AutonomousPhase.ERROR):
                return
            # SHUTDOWN (or anything else): the leg ended; chain or finish.
            self._done(state)
            return
        stage = self.state.stage
        self._weather_track = self._weather_deviation_track(state)
        # An engine that stops in flight is an autorotation, whatever the
        # stage was: the rotor's stored energy is spent getting down under
        # control, not holding the plan.
        if stage not in ("preflight", "start", "shutdown", "done",
                         "autorotate") and self._engine_lost(state):
            if not self.owner.state.emergency_declared:
                self.owner._declare_emergency("engine", state, mayday=True)
            self._autorotate_from = stage
            self._goto("autorotate")
            stage = "autorotate"
        try:
            if stage == "autorotate":
                self._autorotate(state)
            elif stage == "preflight":
                self._preflight(state)
            elif stage == "clearance":
                self._clearance(state)
            elif stage == "start":
                self._start(state)
            elif stage == "taxi":
                self._taxi(state)
            elif stage == "hover":
                self._hover(state)
            elif stage == "departure":
                self._departure(state)
            elif stage == "climb":
                self._climb(state)
            elif stage == "cruise":
                self._cruise(state)
            elif stage == "descent":
                self._descent(state)
            elif stage == "approach":
                self._approach(state)
            elif stage == "landing":
                self._landing(state)
            elif stage == "shutdown":
                self._shutdown(state)
            elif stage == "done":
                self._done(state)
        except Exception as exc:                       # pragma: no cover
            log.exception("rotorcraft stage %s failed: %s", stage, exc)
            self.owner._set_error(f"rotorcraft {stage}: {exc}")
            return
        # Every control path ends under the same protective envelope:
        # start/deck/ramp/capture write the axes directly, not via _fly.
        if self.state.stage not in ("autorotate", "shutdown", "done") \
                and getattr(self, "_protect_serial", -1) \
                != getattr(self, "_tick_serial", 0):
            self._apply_envelope_guard(state)

    # -- preflight and start ----------------------------------------------

    def _preflight(self, state) -> None:
        if getattr(state, "on_ground", True) and _engines_turning(state):
            # An engines-running spawn is already making torque while the
            # paperwork stages run; anti-torque cannot wait for "start".
            self._hold_deck_heading(state)
            self._govern_deck_throttle(state)
        if self.session.destination is None:
            self.owner._set_error("no destination for the rotorcraft leg")
            return
        self._checklist("preflight")
        if not self._checklist_ready("preflight"):
            return
        # Do not queue the next card in the same pass. Checklist starts are
        # asynchronous: asking for before_start while the preflight runner
        # has only been handed to the inbox abandons the first card before
        # its first challenge is ever read, and the stage then waits on a
        # card that can never complete.
        self._checklist("before_start")
        if self._checklist_ready("before_start"):
            self._goto("clearance")

    def _clearance(self, state) -> None:
        """Collect the IFR clearance or controlled-field VFR release.

        This is the rotorcraft form of the fixed-wing REQUEST_CLEARANCE
        phase; the radio contract underneath it is identical.
        """
        if getattr(state, "on_ground", True) and _engines_turning(state):
            self._hold_deck_heading(state)
            self._govern_deck_throttle(state)
        now = time.monotonic()
        owner = self.owner
        if self.session.destination is None:
            self._goto("start")
            return
        self.session.ifr = owner._ifr_required(state)
        flight_cfg = getattr(getattr(owner, "config", None), "flight", None)
        if flight_cfg is not None:
            flight_cfg.ifr = self.session.ifr
        needs_clearance = self.session.ifr \
            or owner._clearance_position() is not None
        if not needs_clearance or owner._clearance_done():
            self._goto("start")
            return
        owner._ensure_systems_on(state)
        if owner._radio_quiet() and (
                not owner.state.has_ifr_clearance
                or now - owner.state.last_radio_at >= 15.0
        ) and owner._request_clearance_via_fo():
            owner.state.has_ifr_clearance = True
            if not owner.state.clearance_asked_at:
                owner.state.clearance_asked_at = now
        if owner._clearance_position() is None:
            # Nobody clears here: the transmission is the announcement, and
            # after it has had time on the frequency the departure is the
            # pilot's own under the rules being flown.
            if (owner.state.last_radio_at > 0.0
                    and now - owner.state.last_radio_at >= 12.0) \
                    or now - owner.state.phase_entered_at \
                    > owner.CLEARANCE_TIMEOUT:
                departure = getattr(self.session, "departure", None)
                ident = getattr(departure, "ident", "")
                code = str(getattr(self.session, "squawk", "") or "")
                if not code or code in ("1200", "1400", "7000"):
                    from ..navdata.db import vfr_squawk_code
                    self.session.squawk = vfr_squawk_code(ident)
                self.session.clearance_broadcast_departure = True
                self._goto("start")
            return
        if owner.state.clearance_asked_at \
                and now - owner.state.clearance_asked_at \
                > owner.CLEARANCE_TIMEOUT:
            owner._phase_overdue(
                "clearance", now - owner.state.clearance_asked_at, 0.0,
                "Still waiting for the rotorcraft clearance; asking again")

    def _start(self, state) -> None:
        """Best-effort engine start with flat collective, brake release, and clutch."""
        if not self._checklist_ready("preflight") \
                or not self._checklist_ready("before_start"):
            return
        self._collective(5.0)
        if not self.state.systems_sent:
            self.state.systems_sent = True
            if not getattr(state, "battery_master", False):
                self._send(b"MASTER_BATTERY_SET", 1)
            if not getattr(state, "avionics_master", False):
                self._send(b"AVIONICS_MASTER_SET", 1)
        if not self.state.rotor_brake_released:
            self.state.rotor_brake_released = True
            if not self._send(ROTOR_BRAKE_OFF, 0):
                self._send(ROTOR_BRAKE, 0)
        if not self.state.start_sent:
            self.state.start_sent = True
            self.state.start_asked_at = 0.0
            self._send(ROTOR_GOV_SET, 1)
            self.state.gov_sent = True
            # The clutch is NOT engaged with the start: a piston
            # helicopter's belts go tight only after the engine is
            # running and warming, because the starter cannot drag the
            # whole rotor system and the model interlocks the switch
            # the same way the real guard does -- the live R22 swallowed
            # every clutch write sent before its engine was turning and
            # the rotor never moved. The engagement is the running
            # engine's below, re-asked until the rotor answers.
            # The override throttle is written as well as the cockpit lever:
            # X-Plane otherwise leaves ENGN_thro_use at zero under the latched
            # throttle override and a lit turbine spools no higher than idle.
            # An engines-running spawn is already governed, though: forcing
            # its use value to full unloads the flat-pitch rotor and the
            # live S76 ran away to 189% Nr before the software governor
            # could ever catch it.
            rpm_now = _rotor_rpm(state)
            already_turning = _engines_turning(state) or (
                rpm_now is not None and rpm_now > 1.0)
            if already_turning:
                self._throttle(self._governed_throttle(
                    state, THROTTLE_DECK, 5.0))
            else:
                self._throttle(AXIS_MAX)
            if not already_turning:
                # X-Plane's auto-start sequence drives the throttle itself;
                # on an engines-running spawn that sequence is a full-throttle
                # command, not a harmless no-op.
                self._send(ENGINE_START, 1)
            self.state.start_asked_at = time.monotonic()
            self._emit("info", "Engine start requested (best effort)",
                       "autonomous.rotorcraft.start")
        elif not _engines_turning(state) \
                and time.monotonic() - getattr(
                    self.state, "start_asked_at", 0.0) > 30.0:
            self.state.start_asked_at = time.monotonic()
            self._send(ENGINE_START, 1)
        if getattr(state, "rotor_clutch_active", None) is False and _engines_turning(state):
            # The running engine earns the clutch: engaged only from
            # here, and asked again every few seconds -- the belt
            # tensioner is a motor, not a solenoid, and a write the
            # model dropped while it was still interlocked is not
            # evidence it will refuse the next.
            now_c = time.monotonic()
            if now_c - getattr(self, "_clutch_asked_at", 0.0) > 5.0:
                self._clutch_asked_at = now_c
                self._send(ROTOR_CLUTCH_SET, 1)
                self.state.clutch_sent = True
        elif getattr(state, "rotor_clutch_active", None) is None \
                and _engines_turning(state) and not self.state.clutch_sent:
            # No telemetry either way: the belts are asked for once the
            # engine is up, the same blind write the turbine gets.
            self.state.clutch_sent = True
            self._send(ROTOR_CLUTCH_SET, 1)
        if getattr(state, "on_ground", True):
            # Torque arrives during the start, before the hover stage is
            # entered; the anti-torque hold belongs to the start itself.
            self._hold_deck_heading(state)
            self._govern_deck_throttle(state)
        running = _engines_lit(state)
        rpm = _rotor_rpm(state)
        rotor_ok = (rpm >= ROTOR_MIN_PCT if rpm is not None
                    else running)
        if getattr(self, "_protect_serial", -1) \
                != getattr(self, "_tick_serial", 0):
            self._apply_envelope_guard(state)
        if running and rotor_ok:
            self._checklist("after_start")
            if self._checklist_ready("after_start"):
                self._goto("taxi" if self._surface_taxi_needed(state, stage="taxi")
                           else "hover")
            return
        if self._elapsed() > START_TIMEOUT_S \
                and getattr(self, "_start_overdue_said", "") != "start":
            self._start_overdue_said = "start"
            self._emit(
                "warning",
                "Rotorcraft engine start is taking a while; still trying "
                "(the model may need its own start event)",
                "autonomous.rotorcraft.overdue")

    # -- the flight --------------------------------------------------------

    def _set_gear(self, down: bool) -> None:
        cat = getattr(self, "_cat_profile", None)
        if cat is None or not getattr(cat, "retractable_gear", False):
            return
        self._send(b"GEAR_DOWN" if down else b"GEAR_UP", 0)

    def _sync_afcs(self, state, alt_ft: float | None = None,
                   hdg_true: float | None = None, ias_kt: float | None = None) -> None:
        """Keep AFCS bugs aligned on IFR/AFCS-equipped twin helicopters when autopilot is on."""
        cat = getattr(self, "_cat_profile", None)
        if cat is None or not getattr(cat, "afcs_capable", False):
            return
        if not getattr(state, "autopilot", False):
            return
        director = getattr(self.owner, "_dir", None)
        if director is None:
            return
        self.state.afcs_engaged = True
        if alt_ft is not None:
            director.altitude(alt_ft)
        if hdg_true is not None:
            director.heading(self.owner._magnetic(hdg_true, state) if hasattr(self.owner, "_magnetic") else hdg_true)
        if ias_kt is not None:
            director.speed(ias_kt)

    def _checklist_ready(self, name: str) -> bool:
        """The owner's true-completion gate when the full FO is present."""
        ready = getattr(self.owner, "_checklist_ready", None)
        return bool(ready(name)) if ready is not None else True

    def _readback_pending(self) -> bool:
        """Whether the clearance being waited on is still unacknowledged."""
        pending = getattr(self.session, "pending", None)
        return bool(pending is not None
                    and getattr(pending, "readback_required", False)
                    and not getattr(pending, "read_back", False))

    def _broadcast_release(self, what: str) -> bool:
        """Whether the frequency clears nobody, so the announcement is it."""
        station = getattr(self.session, "current_station", None)
        no_published_frequency = False
        if station is None:
            # An unresolved station is not evidence of a broadcast field.
            # A field with no published frequency in the navigation data is,
            # though: there is nobody to wait for and no CTAF the radio can
            # ever be tuned to, so the pilot's own collision avoidance and
            # intention scan are the release rather than a permanent gate.
            airport = getattr(self.session, "departure", None) \
                if what == "departure" else getattr(
                    self.session, "destination", None)
            try:
                rows = self.owner.brain.navdb.stations(
                    getattr(airport, "ident", "") or "")
            except Exception:
                rows = None
            if rows:
                return False
            if rows is None:
                # The database itself could not answer: preserve the old
                # fail-closed behaviour rather than inventing a release.
                return False
            no_published_frequency = True
            station = None
        if not no_published_frequency:
            try:
                if self.owner.brain.issues_clearances(station):
                    return False
            except Exception:
                pass
            if getattr(station, "position", "") not in (
                    "CTAF", "UNICOM", "INFO", "AFIS", "RDO"):
                return False
        # The shared radio worker makes ordinary calls. A rotorcraft's
        # direct final is not necessarily shaped like the fixed-wing
        # circuit that worker recognizes, so short final is announced here
        # as well; at a field that clears nobody, that call is the release.
        if what == "landing" and not getattr(self, "_final_announced", False):
            say = getattr(self.owner, "_fo_say", None)
            if say is not None and say("final"):
                self._final_announced = True
        if what == "landing" and getattr(self, "_final_announced", False):
            self.session.cleared_landing = True
            self._emit("info", "No landing clearance on this frequency; "
                       "landing after the final call",
                       "autonomous.rotorcraft.land.broadcast")
            return True
        owner_state = getattr(self.owner, "state", None)
        if owner_state is None:
            return False
        entered = float(getattr(owner_state, "phase_entered_at", 0.0) or 0.0)
        last_radio = float(getattr(owner_state, "last_radio_at",
                                   float("-inf")) or float("-inf"))
        elapsed = time.monotonic() - entered if entered > 0.0 else self._elapsed()
        radio_ready = no_published_frequency or (
            last_radio >= entered if entered > 0.0
            else self._elapsed() >= 20.0)
        if not radio_ready or elapsed < 20.0:
            return False
        if what == "departure":
            self.session.cleared_takeoff = True
            self.session.cleared_takeoff_at = time.monotonic()
            self._emit("info", "No tower on this frequency; departing after "
                       "self-announcement",
                       "autonomous.rotorcraft.depart.broadcast")
        else:
            self.session.cleared_landing = True
            self._emit("info", "No landing clearance on this frequency; "
                       "landing after the final call",
                       "autonomous.rotorcraft.land.broadcast")
        return True

    def _departure_authorized(self, state) -> bool:
        """Whether the rotorcraft may lift."""
        if getattr(self, "_departure_release", False):
            return True
        # Lined up is not a takeoff release: "line up and wait"
        # explicitly leaves the aircraft on the runway until tower says
        # otherwise.
        released = (getattr(self.session, "cleared_takeoff", False)
                    or getattr(self.session, "phase", None) is Phase.TAKEOFF)
        if released:
            if not self._readback_pending():
                # A takeoff release is a clearance, not a one-tick state.
                # Readback/phase bookkeeping can flap while the first lever
                # motion is still spooling the rotor; re-entering the flat-
                # pitch wait then cuts the lift it had just begun.
                self._departure_release = True
                return True
            return False
        if self._broadcast_release("departure"):
            self._departure_release = True
            return True
        return False

    def _landing_authorized(self, state) -> bool:
        """Whether the rotorcraft may land at this field."""
        if getattr(self.session, "cleared_landing", False):
            return not self._readback_pending()
        return self._broadcast_release("landing")

    def _assigned_altitude(self, fallback: float) -> float:
        """Controller altitude where one stands, the plan otherwise."""
        return float(getattr(self.session, "assigned_altitude_ft", 0.0)
                     or fallback)

    def _assigned_speed(self, fallback: float) -> float:
        """Controller speed where one stands, the profile otherwise."""
        return float(getattr(self.session, "assigned_speed_kt", 0.0)
                     or fallback)

    def _hold_deck_heading(self, state, damp_only: bool = False) -> None:
        """Anti-torque/heading hold while the rotor is turning on the deck."""
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        if getattr(self, "_deck_hdg", None) is None:
            # A combustion flag can survive the flight-init teleport while
            # the rotor itself has not yet spooled. Do not freeze that stale
            # heading as the target: wait for real rotor speed, then capture
            # the heading of the scenario actually being flown. A published
            # zero is a stopped rotor and keeps waiting; only an unavailable
            # RPM sensor falls back to engine evidence or a short deadline.
            rpm = _rotor_rpm(state)
            if rpm is not None:
                rotor_ready = rpm >= 30.0
            else:
                eng_rpm = float(getattr(state, "eng_rpm", 0.0) or 0.0)
                running_flag = getattr(state, "engines_running", None)
                flags = [flag for flag in combustion(state)
                         if flag is not None]
                rotor_ready = (
                    _engines_turning(state)
                    or running_flag is True
                    or eng_rpm > 100.0)
                if not rotor_ready:
                    # No RPM sensor at all: if the model publishes no engine
                    # evidence either, there is nothing to gate a deck
                    # heading hold on. If it explicitly says the engine is
                    # stopped, allow a short deadline before proceeding.
                    no_engine_sensor = (running_flag is None
                                        and not flags and eng_rpm <= 0.0)
                    if no_engine_sensor:
                        rotor_ready = True
                    else:
                        now = time.monotonic()
                        since = float(getattr(self, "_deck_rpm_wait_since", 0.0)
                                      or 0.0)
                        if not since:
                            since = self._deck_rpm_wait_since = now
                        rotor_ready = now - since >= DECK_RPM_DEADLINE_S
            if not rotor_ready:
                self._send_tail_rotor(0)
                self._send(STEERING_SET, 0)
                self._apply_envelope_guard(state)
                return
            self._deck_rpm_wait_since = 0.0
            self._deck_hdg = hdg
            log.info("rotorcraft deck heading target: %.0f", hdg)
        deck_pos = _collective_position(state)
        lever = max(float(getattr(self, "_lift_coll", 5.0) or 5.0),
                    float(deck_pos) if deck_pos is not None else 0.0)
        if damp_only and lever > 20.0:
            # Flat pitch is damped rather than steered because pedal
            # position corrections scrub the loaded gear sideways. Once
            # the lever is genuinely coming up that consideration is gone:
            # the pull itself is the torque event, and a pilot's feet hold
            # the nose on the deck heading through it.
            damp_only = False
        err = 0.0 if damp_only else _heading_error(float(self._deck_hdg), hdg)
        # On the deck there is no weathercock stability and the gear's
        # friction resists the first correction, so the airborne pedal gain
        # is far too small. The bare proportional law that followed from
        # that was undamped: the live S76 wound through full circles while
        # never leaving the pad. Fly a yaw-rate demand instead, with the
        # measured rate opposing the correction.
        now = time.monotonic()
        last_hdg = getattr(self, "_deck_rate_hdg", None)
        last_at = float(getattr(self, "_deck_rate_at", 0.0) or 0.0)
        rate = 0.0
        if last_hdg is not None and now > last_at:
            raw = _heading_error(hdg, float(last_hdg)) / max(0.05, now - last_at)
            rate = 0.65 * float(getattr(self, "_deck_yaw_rate", 0.0) or 0.0) \
                + 0.35 * _clamp(raw, -90.0, 90.0)
        self._deck_rate_hdg = hdg
        self._deck_rate_at = now
        # Measured body yaw rate is positive nose-right in X-Plane, the
        # same sense as heading increasing. It is far cleaner than a
        # wrapped finite difference while the airframe is rotating.
        measured_rate = float(getattr(state, "yaw_rate_degs", 0.0) or 0.0)
        if measured_rate:
            rate = measured_rate
        self._deck_yaw_rate = rate
        airborne_yaw = bool(getattr(self, "_weightoff_at", 0.0))
        if airborne_yaw:
            # The deck capture's positional pull is a spin pump in free
            # air: seventeen degrees of heading error saturates the rate
            # demand, the pedal slams stop to stop against a pendulum
            # whose rotational inertia carries it through the target,
            # and the limit cycle is the spin every airborne crash trace
            # ends in -- the live R22's pedal banging +-11000 while the
            # nose wound round. A hover holds its heading the way a
            # pilot's feet do: mostly rate damping, the position pulled
            # back gently enough that the correction is done before the
            # swing it makes has anywhere to go.
            want_rate = _clamp(err * 0.35, -6.0, 6.0)
        else:
            want_rate = _clamp(err * 0.7, -12.0, 12.0)
        rate_error = want_rate - rate
        # The friction-holds doctrine is dead, killed by the cleanest
        # experiment of the series: with the heading target honestly fixed
        # the deck sat silent for seventy seconds -- and then, control
        # inputs pinned at zero, the airframe wound itself through nearly
        # a full turn. XP12's R22 makes enough residual torque at flat
        # pitch to beat the skids' friction outright. The pump the
        # deadband was built against was never the feedback: it was the
        # re-capturing heading target, fixed elsewhere. What the model
        # actually needs is what a pilot's feet do -- anti-torque alive
        # from the first moment, small early corrections while the rate
        # is small, never the deadband's permission to wind up.
        # Use the authority this model actually taught the store at this
        # speed band, not one airframe's left/right asymmetry written
        # into the whole fleet. Deck friction makes a poisoned learned
        # figure untrustworthy, though: clamp it to a plausible physical
        # band so a torque-spin flattered number still leaves real pedal.
        gs_deck = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        authority = _clamp(_pedal_authority_at(self, gs_deck),
                           20.0, 100.0)
        # The demand is a proportional rate correction, not a bang-bang.
        # X-Plane's R22 answers a fifth of pedal travel by reversing its
        # rotation inside a second, while this loop's samples arrive late;
        # at that phase lag the full-authority gain is itself the limit
        # cycle. Small corrections therefore use a third of the authority
        # figure. A large rate error is no longer small-signal motion,
        # though: it is the developed spin the pilot's foot answers now,
        # so the gain schedules back toward the physical authority as the
        # rate leaves the fine band. Torque still belongs to the trim
        # integrator below.
        fine = rate_error / (authority * 3.0)
        coarse = rate_error / authority
        urgency = _clamp((abs(rate_error) - 6.0) / 6.0, 0.0, 1.0)
        demand = int(_clamp((fine * (1.0 - urgency) + coarse * urgency)
                            * PEDAL_MAX, -PEDAL_MAX, PEDAL_MAX))
        capture_airborne = bool(getattr(self, "_weightoff_at", 0.0)) \
            and (now - self._weightoff_at) < 12.0
        if capture_airborne:
            # Free-air yaw damping is a rate damper around the anti-torque
            # trim. Ordinary corrections stay in a pilot-sized band; a
            # genuinely developed spin earns most of the pedal, because a
            # twenty-degree-per-second rotation is already the emergency.
            # The slew rate, not the size of the demand alone, shapes the
            # correction the airframe sees.
            demand_limit = PEDAL_MAX * (0.68 if abs(rate) > 25.0 else 0.50)
            demand = int(_clamp(demand, -demand_limit, demand_limit))
        # Polarity/gain evidence is not taken on the deck: engine torque
        # and gear friction are unmodelled yaw moments there, and the live
        # S76 "learned" a reversal merely because its spool torque was
        # stronger than the first correction. The documented pedal sense
        # is flown instead; airborne evidence remains the loop's business.
        # Rotor torque reaction direction and magnitude are airframe-specific
        # (clockwise and counter-clockwise rotors both exist), and the live
        # S76 proved that a fixed sign is worse than none: its ramp torque
        # yawed left with no pedal input at all. Treat anti-torque as trim
        # and learn it with a rate-error integral while the lever is coming
        # up. The proportional rate term opposes the first motion; the
        # integral converges to whichever pedal direction that airframe's
        # torque actually needs, without baking a rotor-direction assumption
        # into the controller.
        last_i_at = float(getattr(self, "_yaw_trim_at", 0.0) or 0.0)
        dt_i = max(0.0, now - last_i_at) if last_i_at else 0.0
        self._yaw_trim_at = now
        trim_err = float(getattr(self, "_yaw_trim_err", 0.0) or 0.0)
        attitude_level = (abs(float(getattr(state, "pitch_deg", 0.0) or 0.0)) < 8.0
                          and abs(float(getattr(state, "bank_deg", 0.0) or 0.0)) < 6.0
                          and abs(float(getattr(state, "pitch_rate_degs", 0.0) or 0.0)) < 15.0
                          and abs(float(getattr(state, "roll_rate_degs", 0.0) or 0.0)) < 15.0)
        # Weight-off is the anti-torque's hardest moment: the skid friction
        # that shared the torque reaction on the deck vanishes in the same
        # instant the lever reaches flight pitch, and the airframe answers
        # with a torque-roll. The capture window must neither stop learning
        # nor attenuate the trim because the attitude is disturbed -- the
        # disturbance IS the torque at work, and the quarter-strength trim
        # the level-only law leaves there is the weight-off pirouette the
        # live R22 repeated three times.
        capture_airborne = bool(getattr(self, "_weightoff_at", 0.0)) \
            and (now - self._weightoff_at) < 12.0
        # The capture window opens the trim's travel from the deck's 60%
        # to full pedal. Rescale the learned trim so opening the window
        # preserves the pedal it was producing rather than inflating it
        # by the travel ratio in the same instant.
        travel = 1.0 if capture_airborne else 0.60
        previous_travel = float(getattr(self, "_yaw_trim_travel", 0.0)
                                or 0.0)
        if previous_travel > 0.0 \
                and abs(previous_travel - travel) > 1e-9:
            trim_err = _clamp(trim_err * (previous_travel / travel),
                              -50.0, 50.0)
        self._yaw_trim_travel = travel
        large_sign = 0
        if abs(rate_error) > 10.0:
            large_sign = 1 if rate_error > 0.0 else -1
        if large_sign and large_sign == int(getattr(
                self, "_large_yaw_sign", 0) or 0):
            large_since = float(getattr(self, "_large_yaw_since", 0.0) or 0.0) \
                + min(dt_i, 0.2)
        elif large_sign:
            large_since = 0.0
        else:
            large_since = 0.0
        self._large_yaw_sign = large_sign
        self._large_yaw_since = large_since
        # One violent sample is a transient for the proportional damper,
        # not torque evidence. The same large error still there a second
        # later is not a transient either: it is a persistent disturbance
        # the trim is exactly there to carry. That persistence test keeps
        # the integrator out of an oscillation without leaving it out of
        # the torque spiral the clean R22 liftoff showed.
        large_persistent = large_since >= 1.0
        small_error = 0.3 < abs(rate_error) <= 10.0
        trim_charged = False
        if dt_i and (small_error or large_persistent) \
                and (attitude_level or capture_airborne or large_persistent):
            # Torque reaction is present while the skids are still on the
            # deck; waiting for weight-off before learning the opposing pedal
            # means the first two seconds of the liftoff are already a
            # pirouette. The integral is the airframe-specific anti-torque
            # trim, so let it converge through the lever raise as well.
            # The pull itself is the teacher: torque rises with collective,
            # and a pilot's feet arrive with the lever rather than after the
            # nose has already swung. Charge the trim decisively during that
            # loaded/semi-contact pull, where the measured rate is the torque
            # onset. Once airborne the same large rate is ambiguous with a
            # spin transient, so only a persistent large rate is allowed to
            # charge it there, and more slowly.
            # The integrator's input is the rate error CLAMPED: the trim
            # exists to learn the steady anti-torque, and a transient spin
            # is not torque. Feeding it the raw error wound the trim rail
            # to rail within a second of any violent transient -- the live
            # S76's capture log shows the trim pinned at full travel in
            # BOTH directions across one window -- after which the bias
            # itself is the spin the proportional pedal cannot out-vote.
            rate_cap = 0.5 if capture_airborne else 0.2
            torque_onset = not capture_airborne and lever > 20.0
            if torque_onset:
                trim_rate = 3.0
            elif large_persistent:
                trim_rate = 0.35
            else:
                trim_rate = 0.1
            trim_input = _clamp(rate_error, -12.0, 12.0)
            trim_before_charge = trim_err
            trim_charge = trim_input * trim_rate * min(dt_i, rate_cap)
            trim_err = _clamp(trim_err + trim_charge, -50.0, 50.0)
            trim_charged = True
        # The capture window also opens the trim's travel: sixty per cent
        # of the pedal is a cruise figure, and the weight-off anti-torque
        # is the flight's largest demand short of the climb.
        trim_axis = trim_err / 50.0 * PEDAL_MAX * travel
        if not attitude_level and not capture_airborne:
            trim_axis *= 0.25
        # Rotor torque feedforward comes from this airframe's rotor
        # direction / type profile, not only the Robinson pair. The
        # light Robinsons keep their measured full curve; every other
        # type gets a conservative share scaled by its hover collective.
        # The feedback trim still owns the residual.
        torque_axis = _torque_feedforward_axis(self, state, lever)
        raw_pedal = (demand + trim_axis + torque_axis) * _pedal_dir(self)
        pedal = int(_clamp(raw_pedal, -PEDAL_MAX, PEDAL_MAX))
        # Anti-windup: once the pedal is on its stop, do not keep charging
        # the trim in the direction that is already saturated. Only undo
        # the exact charge made on this pass -- a transient that was never
        # integrated into the trim must leave it untouched, and the rollback
        # has to match the integration rate or the trim still walks to the
        # rail at the difference.
        if trim_charged and abs(pedal) >= PEDAL_MAX * 0.98 \
                and (raw_pedal * _pedal_dir(self)) * rate_error > 0.0:
            trim_err = trim_before_charge
        self._yaw_trim_err = _clamp(trim_err, -50.0, 50.0)
        if capture_airborne and attitude_level and abs(rate) < 3.0 \
                and self._adaptive_live():
            # A quiet capture is the one unambiguous anti-torque measurement:
            # the pedal holding the nose still at flight collective is the
            # trim the next liftoff should start with. Transient spins are
            # deliberately not written down.
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                adapt.learn("pedals.anti_torque",
                            _clamp(trim_err, -50.0, 50.0), blend=0.2)
        # The lateral channel needs the steady tail-rotor force, which is
        # the learned trim plus the type feedforward -- not the fast demand
        # term and not the learned trim alone.
        self._yaw_dbg = (lever, trim_axis + torque_axis, demand, pedal, rate)
        self._send_tail_rotor(pedal)
        # The pedals are anti-torque on the deck. Feeding the same demand
        # to nosewheel steering adds a tyre/scrub moment the tail-rotor
        # loop cannot separate from torque, and in the S76 it swamped it.
        # A wheeled helicopter's surface taxi stage owns the steering
        # channel itself; in hover/start it stays centred.
        self._send(STEERING_SET, 0)
        self._apply_envelope_guard(state)

    # -- surface taxi / hover taxi -----------------------------------------

    def _surface_taxi_needed(self, state, *, stage: str = "taxi") -> bool:
        """Whether this rotorcraft needs the taxi stage before lift-off.

        Wheeled helicopters always have a surface taxi (we follow the route
        on the wheels or transition to hover at its end). A skid helicopter
        needs the stage when there is actually a route or runway point to
        hover-taxi to; with nowhere to move the hover stage itself owns the
        deck checks and departure.
        """
        if self._is_wheeled(state):
            return True
        return bool(self._taxi_path(state, allow_runway=True))

    def _surface_director(self):
        director = getattr(self.owner, "director", None)
        if director is None and hasattr(self.owner, "_dir"):
            director = getattr(self.owner, "_dir", None)
        return director

    def _write_surface_steering(self, norm: float, state=None) -> bool:
        norm = _clamp(float(norm), -1.0, 1.0)
        director = self._surface_director()
        if director is not None:
            steering = getattr(director, "steering", None)
            if callable(steering):
                try:
                    return bool(steering(norm))
                except Exception:
                    log.debug("surface steering write failed", exc_info=True)
        return self._send(STEERING_SET, int(round(norm * 16383.0)))

    def _write_surface_brakes(self, state, left: float, right: float) -> bool:
        left = _clamp(float(left), 0.0, 1.0)
        right = _clamp(float(right), 0.0, 1.0)
        director = self._surface_director()
        if director is not None:
            split = getattr(director, "brakes_split", None)
            if callable(split):
                try:
                    return bool(split(left, right))
                except Exception:
                    log.debug("surface brake write failed", exc_info=True)
            brakes = getattr(director, "brakes", None)
            if callable(brakes):
                try:
                    return bool(brakes(max(left, right)))
                except Exception:
                    log.debug("surface brake write failed", exc_info=True)
        left_raw = int(round(-16383.0 + left * 32766.0))
        right_raw = int(round(-16383.0 + right * 32766.0))
        ok = self._send(b"AXIS_LEFT_BRAKE_SET", left_raw)
        return self._send(b"AXIS_RIGHT_BRAKE_SET", right_raw) or ok

    def _release_surface_brakes(self, state=None) -> None:
        """Explicitly release both toe brakes on a wheeled helicopter.

        The taxi stage may have latched 1/1 while holding or waiting for a
        checklist; a transition to hover/liftoff that only clears the
        parking-brake bit leaves a castoring X-Plane airframe unable to
        roll or transition cleanly. Skid machines have no wheel brakes to
        write.
        """
        try:
            if not self._is_wheeled(state):
                return
        except Exception:
            return
        self._write_surface_brakes(state, 0.0, 0.0)

    def _stand_clear_heli(self) -> tuple[bool, str]:
        fn = getattr(self.owner, "_stand_clear", None)
        if callable(fn):
            try:
                clear, why = fn()
                return bool(clear), str(why or "")
            except Exception:
                log.debug("rotorcraft stand-clear query failed", exc_info=True)
        ground = getattr(getattr(self.owner, "brain", None), "ground", None)
        gstate = getattr(ground, "state", None)
        if gstate is None or not getattr(gstate, "available", False):
            return True, ""
        try:
            return bool(gstate.can_taxi), str(gstate.why_not() or "")
        except Exception:
            return True, ""

    def _release_ground_equipment(self, state=None) -> None:
        """Chocks off and GPU disconnected once the taxi release is earned."""
        owner_state = getattr(self.owner, "state", None)
        if owner_state is None:
            return
        director = self._surface_director()
        if not getattr(owner_state, "chocks_removed", False):
            remover = getattr(director, "remove_chocks", None)
            if callable(remover):
                try:
                    remover()
                except Exception:
                    log.debug("remove_chocks failed", exc_info=True)
            with contextlib.suppress(Exception):
                owner_state.chocks_removed = True
        if getattr(owner_state, "gpu_connected", False):
            gpu = getattr(director, "gpu", None)
            if callable(gpu):
                try:
                    gpu(False)
                except Exception:
                    log.debug("GPU disconnect failed", exc_info=True)
            with contextlib.suppress(Exception):
                owner_state.gpu_connected = False

    def _cleared_to_taxi_heli(self) -> bool:
        if self._readback_pending():
            return False
        fn = getattr(self.owner, "_cleared_to_taxi", None)
        if callable(fn):
            try:
                return bool(fn())
            except Exception:
                log.debug("cleared-to-taxi query failed", exc_info=True)
        session = self.session
        phase = getattr(session, "phase", None)
        if phase in (Phase.HOLDING_SHORT, Phase.LINED_UP, Phase.TAKEOFF) \
                or getattr(session, "taxi_path", None) \
                or getattr(session, "taxi_route", None) \
                or getattr(session, "cleared_takeoff", False) \
                or getattr(self, "_departure_release", False):
            return True
        issuing = getattr(self.owner, "_taxi_issuing_position", None)
        if callable(issuing):
            try:
                if issuing() is not None:
                    return False
            except Exception:
                pass
        sub_age = getattr(self.owner, "_sub_age", None)
        if callable(sub_age):
            try:
                return float(sub_age()) > 10.0
            except Exception:
                pass
        return self._elapsed() > 10.0

    def _taxi_release_allowed(self, state) -> bool:
        """Stand clear, readback done and taxi clearance in hand."""
        clear, why = self._stand_clear_heli()
        if not clear:
            owner_state = getattr(self.owner, "state", None)
            if owner_state is not None and not getattr(
                    owner_state, "stand_hold_said", False):
                with contextlib.suppress(Exception):
                    owner_state.stand_hold_said = True
                self._emit("info", f"Taxi held: {why}",
                           "autonomous.stand.hold")
            free = getattr(self.owner, "_free_the_stand", None)
            if callable(free):
                try:
                    free(why)
                except Exception:
                    log.debug("free_the_stand failed", exc_info=True)
            return False
        if not self._cleared_to_taxi_heli():
            return False
        self._release_ground_equipment(state)
        return True

    def _sync_taxi_route(self) -> None:
        """Reset progress when ``session.taxi_path`` is replaced in place."""
        raw = getattr(self.session, "taxi_path", None)
        if raw is None:
            return
        if raw is getattr(self, "_taxi_route_ref", None):
            return
        self._taxi_route_ref = raw
        self._taxi_progress = 0
        self._taxi_want_hdg = None
        self._taxi_stopped_since = 0.0
        self._off_path_since = 0.0
        self._off_path_warned_at = 0.0
        self._taxi_reask = False
        self._taxi_rejoin_override = False

    def _heli_pending_crossing_distance(self, state):
        """Owner geometry when available, conservative session fallback."""
        fn = getattr(self.owner, "_pending_crossing_distance", None)
        if callable(fn):
            try:
                return fn(state)
            except Exception:
                log.debug("pending crossing distance failed", exc_info=True)
        session = self.session
        pending_crossing = getattr(session, "pending_crossing", None)
        try:
            runway = (pending_crossing() if callable(pending_crossing)
                      else "") or getattr(session, "hold_short_of", "")
        except Exception:
            runway = getattr(session, "hold_short_of", "")
        if not runway or getattr(session, "crossing_granted", ""):
            return None
        issuing = getattr(self.owner, "_taxi_issuing_position", None)
        if callable(issuing):
            try:
                if issuing() is None:
                    return None
            except Exception:
                pass
        # No layout to measure against (stub/offline): hold short rather
        # than roll through an ungranted runway crossing.
        return (0.0, 0.0)

    def _surface_traffic_ahead(self, state, path):
        fn = getattr(self.owner, "_yield_to_traffic", None)
        if callable(fn):
            try:
                return fn(state, path)
            except Exception:
                log.debug("traffic yield query failed", exc_info=True)
        try:
            contacts_fn = getattr(self.owner, "_surface_contacts", None)
            if callable(contacts_fn):
                contacts = list(contacts_fn() or [])
            else:
                brain = getattr(self.owner, "brain", None)
                raw = getattr(brain, "contacts", None)
                contacts = list(raw() if callable(raw) else (raw or ()))
            found = auto_nav.traffic_ahead(
                state.latitude, state.longitude, list(path), contacts,
                corridor_m=30.0, look_m=90.0)
            return found[0][0] if found else None
        except Exception:
            log.debug("could not read surface traffic", exc_info=True)
            return None

    def _taxi_lights(self, state) -> None:
        director = self._surface_director()
        if director is not None and not getattr(state, "taxi_light", False):
            light = getattr(director, "taxi_light", None)
            if callable(light):
                with contextlib.suppress(Exception):
                    light(True)
        fn = getattr(self.owner, "_clearance_strobes", None)
        if callable(fn):
            try:
                fn(state)
                return
            except Exception:
                log.debug("clearance strobes query failed", exc_info=True)
        if director is None:
            return
        strobes = getattr(director, "strobes", None)
        if not callable(strobes):
            return
        session = self.session
        departing = bool(
            getattr(session, "lined_up", False)
            or getattr(session, "cleared_takeoff", False)
            or getattr(session, "phase", None) in (Phase.LINED_UP, Phase.TAKEOFF))
        crossing = bool(getattr(session, "crossing_granted", "")
                        or getattr(session, "occupying_runway", ""))
        lit = bool(getattr(state, "strobe_light", False))
        try:
            if (departing or crossing) and not lit:
                strobes(True)
                self._strobe_for_crossing = crossing and not departing
            elif lit and not departing and not crossing:
                if getattr(self, "_strobe_for_crossing", False):
                    strobes(False)
                self._strobe_for_crossing = False
            elif lit:
                self._strobe_for_crossing = crossing and not departing
        except Exception:
            pass

    def _taxi_corner_limit(self, state, path, base_kt: float):
        if len(path) < 3 or not getattr(state, "has_position", False):
            return None
        try:
            corners = auto_nav.turns_ahead(
                state.latitude, state.longitude, list(path), 100.0,
                skip_penalty_m=6.0)
        except Exception:
            return None
        cap = None
        for at_m, deg in corners:
            angle = abs(deg)
            if angle >= 90.0:
                limit = 2.5
            elif angle >= 60.0:
                limit = 3.0
            elif angle >= 35.0:
                limit = 4.5
            elif angle >= 15.0:
                limit = 6.0
            else:
                continue
            turn_cap = min(base_kt, limit + max(0.0, at_m - 10.0) * 0.12)
            cap = turn_cap if cap is None else min(cap, turn_cap)
        return cap

    def _off_path_blocked(self, state, cross_track: float) -> bool:
        if abs(cross_track) <= 50.0:
            self._off_path_since = 0.0
            return False
        now = time.monotonic()
        if not getattr(self, "_off_path_since", 0.0):
            self._off_path_since = now
        elif now - float(self._off_path_since) > 60.0:
            if not getattr(self, "_taxi_reask", False):
                self._taxi_reask = True
                owner = self.owner
                try:
                    owner._taxi_reask = True
                    owner._taxi_reasks = int(
                        getattr(owner, "_taxi_reasks", 0) or 0) + 1
                except Exception:
                    pass
                log.info("rotorcraft %.0f m off the taxi route: asking again",
                         abs(cross_track))
            self._off_path_since = now
        warned = float(getattr(self, "_off_path_warned_at", 0.0) or 0.0)
        if now - warned > 15.0:
            self._off_path_warned_at = now
            log.warning("rotorcraft %.0f m off the taxi route; holding",
                        abs(cross_track))
        return True

    def _crossing_requires_stop(self, state, gs: float):
        """(stop, cap_kt) for an ungranted runway crossing ahead."""
        crossing = self._heli_pending_crossing_distance(state)
        if crossing is None:
            return False, None
        try:
            crossing_m, half_width_m = crossing
        except Exception:
            return False, None
        bars = 10.0
        bars_fn = getattr(self.owner, "_bars_stop_m", None)
        if callable(bars_fn):
            try:
                bars = float(bars_fn())
            except Exception:
                bars = 10.0
        hold_m = max(float(half_width_m) + 22.3,
                     float(half_width_m) + bars + 10.0)
        speed_ms = max(0.0, float(gs)) * 0.514444
        stop_m = speed_ms * speed_ms + (2.0 if speed_ms < 0.6 else 10.0)
        if float(crossing_m) <= hold_m + stop_m:
            return True, 0.0
        if float(crossing_m) < hold_m + 120.0:
            return False, 4.0
        return False, None

    def _taxi_path(self, state, *, allow_runway: bool = True) -> list:
        path = []
        for point in (getattr(self.session, "taxi_path", None) or []):
            try:
                path.append((float(point[0]), float(point[1])))
            except (TypeError, ValueError, IndexError):
                continue
        if len(path) >= 2:
            return path
        if len(path) == 1:
            lat = float(getattr(state, "latitude", 0.0) or 0.0)
            lon = float(getattr(state, "longitude", 0.0) or 0.0)
            return [(lat, lon), path[0]]
        if allow_runway:
            owner_state = getattr(self.owner, "state", None)
            rlat = getattr(owner_state, "runway_lat", None)
            rlon = getattr(owner_state, "runway_lon", None)
            if rlat is not None and rlon is not None \
                    and (abs(float(rlat)) > 1e-7 or abs(float(rlon)) > 1e-7):
                lat = float(getattr(state, "latitude", 0.0) or 0.0)
                lon = float(getattr(state, "longitude", 0.0) or 0.0)
                target = (float(rlat), float(rlon))
                if abs(target[0] - lat) > 1e-7 or abs(target[1] - lon) > 1e-7:
                    return [(lat, lon), target]
        return []

    def _taxi_guidance(self, state, path) -> tuple[float | None, float, float]:
        self._sync_taxi_route()
        if not path:
            return None, 0.0, 0.0
        lat = float(getattr(state, "latitude", 0.0) or 0.0)
        lon = float(getattr(state, "longitude", 0.0) or 0.0)
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        start = min(int(getattr(self, "_taxi_progress", 0) or 0),
                    max(0, len(path) - 2))
        remaining_path = path[start:]
        lookahead = max(10.0, min(30.0, gs * 1.852 * 6.0 / 3.6))
        try:
            steer = auto_nav.path_steering(
                lat, lon, remaining_path, lookahead_m=lookahead)
        except Exception:
            steer = None
        if steer and steer.get("heading") is not None:
            self._taxi_progress = start + int(steer.get("nearest", 0) or 0)
            return (float(steer["heading"]) % 360.0,
                    float(steer.get("remaining_m", 0.0) or 0.0),
                    float(steer.get("cross_track_m", 0.0) or 0.0))
        try:
            end = path[-1]
            heading = bearing_deg(lat, lon, end[0], end[1])
            remaining = haversine_nm(lat, lon, end[0], end[1]) * 1852.0
        except Exception:
            return None, 0.0, 0.0
        return heading, remaining, 0.0

    def _taxi_steer_norm(self, state, desired_hdg: float,
                         castor: bool = False) -> float:
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        err = _heading_error(desired_hdg, hdg)
        now = time.monotonic()
        prev = getattr(self, "_taxi_prev_hdg", None)
        prev_at = float(getattr(self, "_taxi_prev_at", 0.0) or 0.0)
        rate = float(getattr(state, "yaw_rate_degs", 0.0) or 0.0)
        if not rate and prev is not None and now > prev_at:
            rate = _clamp(_heading_error(hdg, float(prev))
                          / max(0.05, now - prev_at), -45.0, 45.0)
        self._taxi_prev_hdg = hdg
        self._taxi_prev_at = now
        want_rate = _clamp(err * 0.8, -10.0, 10.0)
        norm = _clamp((want_rate - rate) / 26.0
                      + _clamp(err * 0.012, -0.25, 0.25),
                      -0.9, 0.9)
        if castor:
            # Differential brake steering only begins past the brake
            # assist threshold; a castoring rollout needs a decisive ask.
            norm = _clamp(norm * 1.4, -0.9, 0.9)
        if abs(err) < 1.0 and abs(rate) < 0.5:
            norm = 0.0
        prev_out = float(getattr(self, "_taxi_steer_out", 0.0) or 0.0)
        step = _clamp(norm - prev_out, -0.5, 0.5)
        self._taxi_steer_out = prev_out + step
        return _clamp(float(self._taxi_steer_out), -0.9, 0.9)

    def _taxi(self, state) -> None:
        self._sync_taxi_route()
        path = self._taxi_path(state, allow_runway=self._is_wheeled(state))
        if self._is_wheeled(state):
            self._taxi_wheeled(state, path)
        else:
            self._taxi_skid(state, path)

    def _taxi_stop_and_hold(self, state, *, target_kt: float = 0.0,
                            hover: bool = False) -> None:
        if hover:
            self._side_want_kt = 0.0
            if not self._check_wind_limits(state, "hover_taxi"):
                target_kt = min(target_kt, 4.0)
            self._fly(state, agl_target=HOVER_TAXI_AGL_FT,
                      ias_target=target_kt, vs_target=0.0,
                      throttle=THROTTLE_HOVER)
            return
        self._collective(5.0)
        self._direct_longitudinal(CYCLIC_TRIM_HOVER)
        self._direct_lateral(0.0)
        self._direct_pedal(0.0, immediate=True)
        self._write_surface_steering(0.0, state)
        self._write_surface_brakes(state, 1.0, 1.0)

    def _taxi_wheeled(self, state, path) -> None:
        """Ground taxi on wheels, with steering / castoring and brakes.

        Skid-equipped machines never enter this branch. Wheeled fixed or
        retractable helicopter gear is driven at walking pace with the rotor
        turning and collective well below lift-off; steerable nosewheels use
        the steering channel, free-castoring nosewheels use differential
        braking (or the direct steering override on X-Plane), and the
        parking brake is released only for the taxi after the stand is clear,
        the readback is done and the taxi clearance exists.
        """
        self._taxi_lights(state)
        if not self.state.rotor_brake_released:
            self.state.rotor_brake_released = True
            if not self._send(ROTOR_BRAKE_OFF, 0):
                self._send(ROTOR_BRAKE, 0)
        if getattr(state, "rotor_clutch_active", None) is False:
            self._send(ROTOR_CLUTCH_SET, 1)
        if not bool(getattr(state, "on_ground", True)):
            # Unexpected lift / wheel off the deck: hover law owns it, and
            # writes controls on this first pass rather than freezing.
            self._goto("hover", preserve_capture=True)
            self._hover_control(state)
            return
        rpm = _rotor_rpm(state)
        nr_min = float(getattr(self._limits, "nr_min_pct", 0.0) or 0.0) \
            or ROTOR_MIN_PCT
        ready_rpm = rpm is None or rpm >= nr_min
        if not _engines_lit(state) or not ready_rpm:
            self._collective(5.0)
            self._lift_coll = 5.0
            self._direct_longitudinal(CYCLIC_TRIM_HOVER)
            self._direct_lateral(0.0)
            self._write_surface_steering(0.0, state)
            self._write_surface_brakes(state, 1.0, 1.0)
            self._govern_deck_throttle(state)
            return
        self._checklist("taxi")
        if not self._checklist_ready("taxi"):
            self._collective(5.0)
            self._lift_coll = 5.0
            self._write_surface_steering(0.0, state)
            self._write_surface_brakes(state, 1.0, 1.0)
            self._govern_deck_throttle(state)
            return
        if not path:
            self.state.wheel_taxi_done = True
            self._goto("hover", preserve_capture=True)
            self._hover_control(state)
            return
        desired_hdg, remaining, cross_track = self._taxi_guidance(state, path)
        if desired_hdg is None:
            self.state.wheel_taxi_done = True
            self._goto("hover", preserve_capture=True)
            self._hover_control(state)
            return
        if getattr(self.session, "hold_position", False):
            self._taxi_stop_and_hold(state)
            return
        if not self._taxi_release_allowed(state):
            self._taxi_stop_and_hold(state)
            return
        self._taxi_want_hdg = desired_hdg
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        start = min(int(getattr(self, "_taxi_progress", 0) or 0),
                    max(0, len(path) - 2))
        remaining_path = path[start:]
        if self._off_path_blocked(state, cross_track):
            self._taxi_stop_and_hold(state)
            return
        if self._surface_traffic_ahead(state, remaining_path):
            self._taxi_stop_and_hold(state)
            return
        if remaining <= SURFACE_STOP_M:
            self._taxi_stop_and_hold(state)
            if gs <= 1.0:
                now = time.monotonic()
                if not getattr(self, "_taxi_stopped_since", 0.0):
                    self._taxi_stopped_since = now
                if now - float(self._taxi_stopped_since) >= 0.5:
                    self.state.wheel_taxi_done = True
                    self._goto("hover")
                    self._hover_control(state)
            else:
                self._taxi_stopped_since = 0.0
            return
        self._taxi_stopped_since = 0.0
        cross_stop, cross_cap = self._crossing_requires_stop(state, gs)
        if cross_stop:
            self._taxi_stop_and_hold(state)
            return
        # Release the parking brake only once every hold/crossing/traffic
        # gate has cleared for this tick's motion.
        self._send(b"PARKING_BRAKE_SET", 0)
        turn = abs(_heading_error(desired_hdg, hdg))
        target_kt = WHEEL_TAXI_KT
        if turn > 60.0:
            target_kt = min(target_kt, 3.0)
        elif turn > 30.0:
            target_kt = min(target_kt, 4.5)
        if remaining < 20.0:
            target_kt = min(target_kt, max(1.5, remaining * 0.12))
        corner_cap = self._taxi_corner_limit(state, remaining_path,
                                             WHEEL_TAXI_KT)
        if corner_cap is not None:
            target_kt = min(target_kt, corner_cap)
        if cross_cap is not None:
            target_kt = min(target_kt, cross_cap)
        castor = self._is_castoring_wheel(state)
        xplane = self._source_xplane(state)
        steer_norm = self._taxi_steer_norm(state, desired_hdg, castor=castor)
        base_brake = 0.0
        if gs > target_kt + 1.0:
            base_brake = _clamp((gs - target_kt) * 0.15, 0.0, 0.5)
        if castor and not xplane:
            # Free-castoring wheel on MSFS/no override: the inside brake is
            # the steering; the tiller channel is not written.
            add_left, add_right = tailwheel.brake_assist(steer_norm, gs)
            left, right = tailwheel.split_brakes(
                base_brake, add_left, add_right)
            self._write_surface_steering(0.0, state)
            self._write_surface_brakes(state, left, right)
        elif castor:
            # X-Plane's wheel-steer override reaches the castered strut.
            # Always write the base brake state, including 0/0: skipping the
            # zero write left a checklist's full brake latch impossible to
            # release on a castoring airframe.
            self._write_surface_steering(steer_norm, state)
            self._write_surface_brakes(state, base_brake, base_brake)
        else:
            self._write_surface_steering(steer_norm * _nws_fade(gs), state)
            self._write_surface_brakes(state, base_brake, base_brake)
        # Rotor thrust on the wheels: flat-ish collective, forward cyclic
        # proportional to the speed deficit, never near lift-off collective.
        self._collective(8.0)
        fwd = _clamp(-(target_kt - gs) * 450.0, -2200.0, 0.0) if gs < target_kt else 0.0
        self._direct_longitudinal(int(fwd))
        self._direct_lateral(0.0)
        self._direct_pedal(0)
        self._govern_deck_throttle(state)

    def _deck_hold_flat(self, state, *, damp_only: bool = True) -> None:
        self._deactivate_fast_capture()
        self._collective(5.0)
        self._lift_coll = 5.0
        self._direct_longitudinal(CYCLIC_TRIM_HOVER)
        self._direct_lateral(self._lateral_trim_axis(state))
        self._hold_deck_heading(state, damp_only=damp_only)
        self._govern_deck_throttle(state)

    def _taxi_skid(self, state, path) -> None:
        """Skid-equipped helicopters lift vertically and hover-taxi.

        Skids are never dragged/pivoted on the ground: the rotor spools to
        flight RPM, the taxi/before-takeoff checks complete, the release
        exists and the type's Nr green band is sustained, and the machine
        lifts vertically into a low hover before translating to the assigned
        takeoff point (or hands straight to the hover/departure stage).
        """
        on_ground = bool(getattr(state, "on_ground", True))
        self._taxi_lights(state)
        if not _engines_lit(state):
            if on_ground:
                self._deck_hold_flat(state, damp_only=False)
            return
        rpm = _rotor_rpm(state)
        if rpm is not None and rpm <= 1.0:
            if on_ground:
                self._deck_hold_flat(state, damp_only=False)
            return
        if on_ground:
            if getattr(self.session, "hold_position", False) \
                    or self._readback_pending():
                self._deck_hold_flat(state)
                return
            if not self._taxi_release_allowed(state) \
                    or not self._liftoff_ready(state):
                # Stay flat-pitch on the deck: checklists, green Nr, the
                # hover clock, the release and stand clearance are the gate,
                # not a reason to go silent or pull pitch.
                self._deck_hold_flat(state)
                return
            gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
            cross_stop, _cross_cap = self._crossing_requires_stop(state, gs)
            if cross_stop:
                self._deck_hold_flat(state)
                return
            if path and self._surface_traffic_ahead(state, path):
                self._deck_hold_flat(state)
                return
            self._send(b"PARKING_BRAKE_SET", 0)
            if not self.state.rotor_brake_released:
                self.state.rotor_brake_released = True
                if not self._send(ROTOR_BRAKE_OFF, 0):
                    self._send(ROTOR_BRAKE, 0)
            # Same capture path as the hover stage: _hold_hover owns the
            # skid liftoff ramp until weight-off.
            self._hold_hover(state)
            return
        height = self._height_agl(state)
        if height < 2.0:
            self._hold_hover(state)
            return
        if not path:
            self.state.hover_taxi_done = True
            self._goto("hover", preserve_capture=True)
            self._hover_control(state)
            return
        desired_hdg, remaining, cross_track = self._taxi_guidance(state, path)
        if desired_hdg is None:
            self.state.hover_taxi_done = True
            self._goto("hover", preserve_capture=True)
            self._hover_control(state)
            return
        self._hover_taxi_cross_track_m = cross_track
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        if getattr(self.session, "hold_position", False) \
                or self._readback_pending():
            self._taxi_stop_and_hold(state, hover=True)
            return
        start = min(int(getattr(self, "_taxi_progress", 0) or 0),
                    max(0, len(path) - 2))
        remaining_path = path[start:]
        if self._off_path_blocked(state, cross_track):
            self._taxi_stop_and_hold(state, hover=True)
            return
        if self._surface_traffic_ahead(state, remaining_path):
            self._taxi_stop_and_hold(state, hover=True)
            return
        if remaining <= SURFACE_STOP_M:
            self._taxi_stop_and_hold(state, hover=True)
            if gs <= 1.0:
                now = time.monotonic()
                if not getattr(self, "_taxi_stopped_since", 0.0):
                    self._taxi_stopped_since = now
                if now - float(self._taxi_stopped_since) >= 0.5:
                    self.state.hover_taxi_done = True
                    self._goto("hover", preserve_capture=True)
                    self._hover_control(state)
            else:
                self._taxi_stopped_since = 0.0
            return
        self._taxi_stopped_since = 0.0
        cross_stop, cross_cap = self._crossing_requires_stop(state, gs)
        if cross_stop:
            self._taxi_stop_and_hold(state, hover=True)
            return
        self._taxi_want_hdg = desired_hdg
        self._side_want_kt = _clamp(-cross_track * 0.18, -5.0, 5.0)
        turn = abs(_heading_error(desired_hdg, hdg))
        target_kt = HOVER_TAXI_KT
        if turn > 45.0:
            target_kt = min(target_kt, 3.0)
        elif turn > 25.0:
            target_kt = min(target_kt, 5.0)
        if remaining < 20.0:
            target_kt = min(target_kt, max(1.5, remaining * 0.12))
        corner_cap = self._taxi_corner_limit(state, remaining_path,
                                             HOVER_TAXI_KT)
        if corner_cap is not None:
            target_kt = min(target_kt, corner_cap)
        if cross_cap is not None:
            target_kt = min(target_kt, cross_cap)
        wind_ok = self._check_wind_limits(
            state, "hover_taxi",
            heading=(float(self._deck_hdg)
                     if getattr(self, "_deck_hdg", None) is not None
                     else None))
        if not wind_ok:
            target_kt = min(target_kt, 4.0)
        self._fly(state, agl_target=HOVER_TAXI_AGL_FT,
                  ias_target=target_kt, vs_target=0.0,
                  throttle=THROTTLE_HOVER)

    def _hover(self, state) -> None:
        """Ground spool-up, brake release, wheel/hover taxi check, then departure."""
        self._hover_control(state)
        self._apply_envelope_guard(state)

    def _liftoff_ready(self, state) -> bool:
        """The single liftoff gate shared by the hover and skid-taxi stages.

        A power-on lift-off requires: engines/rotor actually turning, the
        type's corrected Nr green band sustained (not the generic spool
        floor), the taxi/before-takeoff cards complete, a departure release
        that has been read back, connected/weight evidence, and the old
        hover-readiness clock. Running the same chain from both stages means
        a skid machine can never sneak off the deck through the taxi branch
        while the hover branch is still waiting for paperwork or Nr.
        """
        rpm = _rotor_rpm(state)
        nr_min = float(getattr(self._limits, "nr_min_pct", 0.0) or 0.0) \
            or ROTOR_MIN_PCT
        nr_max = float(getattr(self._limits, "nr_max_pct", 0.0) or 0.0) \
            or 999.0
        now = time.monotonic()
        if rpm is not None and nr_min <= rpm <= nr_max:
            if not getattr(self, "_rotor_green_since", 0.0):
                self._rotor_green_since = now
        else:
            self._rotor_green_since = 0.0
        green_for = (now - float(getattr(self, "_rotor_green_since", 0.0) or 0.0)
                     if getattr(self, "_rotor_green_since", 0.0) else 0.0)
        # An unavailable RPM sensor may fall back after the legacy settle
        # window; a *published* zero is a stopped or braked rotor and must
        # never open the gate by timeout.
        rotor_ok = green_for >= 1.0 or (rpm is None and self._elapsed() > 30.0)
        engines_ok = _engines_lit(state) and (rpm is None or rpm > 1.0)
        self._checklist("taxi")
        self._checklist("before_takeoff")
        checklist_ok = (self._checklist_ready("taxi")
                        and self._checklist_ready("before_takeoff"))
        authorized = self._departure_authorized(state) \
            if (rotor_ok and engines_ok and checklist_ok) else False
        elapsed_ok = self._elapsed() > 8.0
        hold_ok = not bool(getattr(self.session, "hold_position", False))
        connected = bool(getattr(state, "connected", True))
        on_ground = bool(getattr(state, "on_ground", True))
        height = self._height_agl(state)
        ground_evidence = connected and (
            on_ground or height > 0.5
            or bool(getattr(self, "_weightoff_at", 0.0)))
        wind_ok = self._check_wind_limits(
            state, "hover",
            heading=(float(self._deck_hdg)
                     if getattr(self, "_deck_hdg", None) is not None
                     else None))
        gates = {
            "rpm": rpm, "rotor_ok": rotor_ok, "engines_ok": engines_ok,
            "checklist": checklist_ok, "authorized": authorized,
            "elapsed_ok": elapsed_ok, "ground_evidence": ground_evidence,
            "hold_ok": hold_ok, "wind_ok": wind_ok,
        }
        self._last_liftoff_gates = gates
        return bool(rotor_ok and engines_ok and checklist_ok
                    and authorized and elapsed_ok and ground_evidence
                    and hold_ok and wind_ok)

    def _safe_airborne_hover_hold(self, state) -> None:
        """Every airborne control pass must write safe hover controls."""
        self._hold_hover(state)

    def _hover_control(self, state) -> None:
        if isinstance(getattr(self.owner, "sim", None), XPlaneSource):
            self._configure_xplane_artstab(self._type_code_now(state))
        self._send(b"PARKING_BRAKE_SET", 0)
        self._release_surface_brakes(state)
        if not self.state.rotor_brake_released:
            self.state.rotor_brake_released = True
            if not self._send(ROTOR_BRAKE_OFF, 0):
                self._send(ROTOR_BRAKE, 0)
        if getattr(state, "rotor_clutch_active", None) is False:
            self._send(ROTOR_CLUTCH_SET, 1)
        rpm = _rotor_rpm(state)
        on_ground = bool(getattr(state, "on_ground", True))
        # Flat-pitch spool-up on the deck until Nr stabilizes at flight RPM.
        if on_ground and (not _engines_lit(state) or (
                rpm is not None and 1.0 < rpm < ROTOR_MIN_PCT)):
            self._deck_hold_flat(state, damp_only=False)
            # Low Nr is exactly when the software governor must keep running.
            # Returning without it left the one-shot start throttle frozen:
            # the R22 sat at 99% forever, and any droop that re-entered this
            # branch switched its own corrective power off. _deck_hold_flat
            # already calls the governor.
            return
        ready = self._liftoff_ready(state)
        if on_ground and not self._last_liftoff_gates.get("wind_ok", True):
            self._hover_stable_at = 0.0
            self._deck_hold_flat(state)
            return
        # The hover gate is a chain of independent yes/no questions, and a
        # silent no costs a whole validation run: the live R22 sat cleared,
        # spooled and stable for eight minutes without a single lever write
        # because one of them was unanswered and nothing said which. Name
        # the blocking gate every few seconds until it passes.
        now_g = time.monotonic()
        if now_g - float(getattr(self, "_gate_log_at", 0.0) or 0.0) > 10.0:
            self._gate_log_at = now_g
            gates = getattr(self, "_last_liftoff_gates", {}) or {}
            log.info(
                "hover gates: rotor_ok %s (rpm %s) ready %s elapsed %.0f "
                "checklist %s release %s cleared %s phase %s readback %s",
                gates.get("rotor_ok"), "n/a" if rpm is None else f"{rpm:.0f}",
                ready, self._elapsed(),
                gates.get("checklist"),
                getattr(self, "_departure_release", False),
                getattr(self.session, "cleared_takeoff", False),
                getattr(self.session, "phase", None),
                self._readback_pending())
        if not ready:
            self._hover_stable_at = 0.0
            if on_ground:
                # The skids stay on the deck at flat pitch until every gate
                # passes; anti-torque/yaw damping stays alive.
                self._deck_hold_flat(state)
            else:
                # Airborne gates only gate the departure transition, never
                # the controls: keep holding the check-hover safely.
                self._safe_airborne_hover_hold(state)
            return
        self._hold_hover(state)
        agl = self._height_agl(state)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        bank = float(getattr(state, "bank_deg", 0.0) or 0.0)
        yaw_rate = abs(float(getattr(state, "yaw_rate_degs", 0.0) or 0.0))
        yaw_err = 0.0
        if getattr(self, "_deck_hdg", None) is not None:
            yaw_err = abs(_heading_error(
                float(self._deck_hdg),
                float(getattr(state, "heading_true", 0.0) or 0.0)))
        pitch_rate = abs(float(getattr(state, "pitch_rate_degs", 0.0) or 0.0))
        roll_rate = abs(float(getattr(state, "roll_rate_degs", 0.0) or 0.0))
        hovering = not on_ground \
            and abs(agl - HOVER_AGL_FT) <= HOVER_HEIGHT_TOL_FT \
            and abs(vs) <= 50.0 and gs <= HOVER_SPEED_TOL_KT \
            and abs(pitch) <= 15.0 and abs(bank) <= 10.0 \
            and pitch_rate <= 5.0 and roll_rate <= 5.0 \
            and yaw_rate <= 8.0 and yaw_err <= 15.0
        now = time.monotonic()
        if not hovering:
            self._hover_stable_at = 0.0
            return
        if not getattr(self, "_hover_stable_at", 0.0):
            self._hover_stable_at = now
            return
        if now - self._hover_stable_at >= 2.0:
            self._goto("departure")

    def _departure_safe_agl_ft(self) -> float:
        """Type-safe H-V height to climb to before transition acceleration."""
        hover = float(getattr(self._profile, "hover_coll_pct", 55.0) or 55.0)
        return 400.0 if hover >= 60.0 else DEPARTURE_SAFE_AGL_FT

    def _departure(self, state) -> None:
        """Climb out of the H-V curve before transition acceleration."""
        self._check_wind_limits(state, "departure")
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        prof = self._profile
        top_ceiling = float(getattr(self._limits, "top_max_ias_kt", 0.0)
                            or 0.0)
        accel_to = min(prof.transition_kt,
                       top_ceiling or prof.transition_kt)
        if agl > 150.0 and vs > 50.0:
            self._set_gear(False)
        safe_agl = self._departure_safe_agl_ft()
        if ias < accel_to - 2.0:
            entry = getattr(self, "_departure_agl", None)
            if entry is None or agl < entry - 20.0:
                entry = agl
                self._departure_agl = entry
            if agl < safe_agl - 20.0 \
                    or (self._in_hv_avoid(agl, ias) and ias < accel_to - 2.0):
                # A power failure at ten feet and twenty knots sits inside
                # the dead-man's curve: no airspeed to flare and no height
                # to trade. Climb vertically out of it first, at zero
                # forward speed, then accelerate once the H-V knee is
                # reached (300 ft light / 400 ft medium twin).
                climb_rate = max(300.0, min(prof.climb_vs_fpm, 600.0))
                self._fly(state, agl_target=safe_agl,
                          ias_target=0.0,
                          vs_target=climb_rate, throttle=THROTTLE_CLIMB)
            else:
                # Accelerate above the H-V knee while still climbing:
                # never let the nose drop take back the clearance.
                accel_agl = max(safe_agl + 50.0, entry, agl)
                vs_accel = max(150.0, min(prof.climb_vs_fpm * 0.5, 500.0))
                self._fly(state, agl_target=accel_agl,
                          ias_target=accel_to,
                          vs_target=vs_accel, throttle=THROTTLE_CLIMB)
        else:
            climb_agl = max(500.0, min(self.state.cruise_alt_ft, 1000.0))
            dep_throttle = THROTTLE_CLIMB
            climb_ias = min(prof.transition_kt, accel_to)
            if top_ceiling > 0.0 and prof.transition_kt > top_ceiling \
                    and ias >= top_ceiling - 1.0:
                # Takeoff power is limited to the manual's IAS ceiling;
                # above it the climb continues at max-continuous power.
                dep_throttle = THROTTLE_CRUISE
            self._fly(state, agl_target=climb_agl,
                      ias_target=climb_ias,
                      vs_target=prof.climb_vs_fpm, throttle=dep_throttle)
        if agl > 100.0 and ias >= accel_to - 2.0 \
                and agl >= safe_agl - 20.0:
            self._checklist("after_takeoff")
            self._goto("climb")
        elif self._elapsed() > 90.0:
            self._overdue(state, "transition", "climb")

    def _climb(self, state) -> None:
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        ias_now = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        if agl > 150.0 and vs > 0.0:
            self._set_gear(False)
        alt_t = self._assigned_altitude(self.state.cruise_alt_ft)
        ias_t = self._assigned_speed(self.state.ias_cruise_kt)
        self._sync_afcs(state, alt_ft=alt_t,
                        hdg_true=self._desired_track(state),
                        ias_kt=ias_t)
        climb_throttle = THROTTLE_CLIMB
        top_ceiling = float(getattr(self._limits, "top_max_ias_kt", 0.0)
                            or 0.0)
        if top_ceiling > 0.0 and ias_t > top_ceiling:
            if ias_now >= top_ceiling - 1.0:
                # Max-continuous power, not takeoff power, above the
                # manual's takeoff-power airspeed ceiling.
                climb_throttle = THROTTLE_CRUISE
            else:
                ias_t = top_ceiling
        self._fly(state, agl_target=None,
                  alt_target=alt_t,
                  ias_target=ias_t,
                  vs_target=self._profile.climb_vs_fpm,
                  throttle=climb_throttle)
        if (state.altitude_ft or 0.0) >= alt_t - 150.0 \
                and abs(getattr(state, "vertical_speed_fpm", 0.0) or 0.0) < 200:
            self._goto("cruise")
        elif self._elapsed() > 900.0:
            self._overdue(state, "climb", "cruise")

    def _top_of_descent_distance_nm(self, state,
                                    target_alt_ft: float | None = None) -> float:
        """Distance needed to descend to the assigned level at profile rate."""
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        target = float(target_alt_ft if target_alt_ft is not None
                       else self.state.pattern_alt_ft or PATTERN_AGL_FT)
        need_ft = alt - target
        if need_ft <= 0.0:
            return 0.0
        descent_fpm = max(200.0, abs(float(self._profile.climb_vs_fpm)
                                     or CLIMB_VS_FPM))
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        if gs < 20.0:
            gs = float(getattr(state, "indicated_airspeed_kt", 0.0)
                       or 0.0) or self.state.ias_cruise_kt
        gs = max(gs, 20.0)
        return need_ft * gs / (60.0 * descent_fpm)

    def _cruise(self, state) -> None:
        self._checklist("cruise")
        dist = self._distance_nm(state)
        alt_t = self._assigned_altitude(self.state.cruise_alt_ft)
        if dist is not None:
            target_alt = float(self.state.pattern_alt_ft or PATTERN_AGL_FT)
            assigned = float(
                getattr(self.session, "assigned_altitude_ft", 0.0) or 0.0)
            if 0.0 < assigned < target_alt:
                target_alt = assigned
            tod_nm = max(1.5, self._top_of_descent_distance_nm(
                state, target_alt) + 0.5)
            if dist < tod_nm:
                self._checklist("descent")
                self._goto("descent")
                return
        ias_t = self.session.assigned_speed_kt or self.state.ias_cruise_kt
        self._sync_afcs(state, alt_ft=alt_t,
                        hdg_true=self._desired_track(state), ias_kt=ias_t)
        self._fly(state, agl_target=None,
                  alt_target=alt_t,
                  ias_target=ias_t,
                  vs_target=0.0, throttle=THROTTLE_CRUISE)

    def _descent(self, state) -> None:
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        alt_t = self._assigned_altitude(self.state.pattern_alt_ft)
        ias_t = self._assigned_speed(self.state.ias_approach_kt)
        self._sync_afcs(state, alt_ft=alt_t,
                        hdg_true=self._desired_track(state),
                        ias_kt=ias_t)
        self._fly(state, agl_target=None,
                  alt_target=alt_t,
                  ias_target=ias_t,
                  vs_target=-self._profile.climb_vs_fpm,
                  throttle=THROTTLE_CRUISE)
        dist = self._distance_nm(state)
        if agl <= PATTERN_AGL_FT and (dist is None or dist < 3.0):
            self._checklist("approach")
            self._goto("approach")
        elif self._elapsed() > 900.0:
            self._overdue(state, "descent", "approach")

    def _approach(self, state) -> None:
        self._set_gear(True)
        self._check_wind_limits(state, "approach")
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        if bool(getattr(state, "on_ground", False)):
            # Contact is the end of the approach, not a trigger for the
            # approach height loop to keep the lever pulled against the
            # skids. A gentle low-energy touch commits to the landing
            # stage, whose first job is to lower the collective; a fast
            # or heavy one is a go-around rather than a powered bounce.
            vs_contact = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
            gs_contact = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
            bank_contact = abs(float(getattr(state, "bank_deg", 0.0) or 0.0))
            if vs_contact > -700.0 and gs_contact < 15.0 and bank_contact < 15.0:
                self._goto("landing")
            else:
                self._missed_approach(state, agl, ias,
                                      "contact before the landing spot")
            return
        dist = self._distance_nm(state)
        if dist is not None:
            self._approach_to_the_spot(state, agl, dist)
            return
        # No position to fly to: the height is all there is to go by.
        # Down the profile's approach: slow to approach speed first, then
        # descend into the hover over the spot.
        if ias > self.state.ias_approach_kt + 5.0 or agl > FINAL_AGL_FT + 100:
            self._fly(state, agl_target=FINAL_AGL_FT + 100.0,
                      ias_target=self._assigned_speed(self.state.ias_approach_kt),
                      vs_target=-400.0, throttle=THROTTLE_CRUISE)
        else:
            # The walk-down: the speed bleeds off with the height --
            # the approach figure at the top of the descent, a fast
            # walk over the spot -- rather than a chop to the flare
            # speed at one altitude.
            top = FINAL_AGL_FT + 100.0
            span = top - 50.0
            frac = _clamp((agl - 50.0) / span, 0.0, 1.0) if span > 0 \
                else 0.0
            approach_kt = self._assigned_speed(self.state.ias_approach_kt)
            ias_t = 20.0 + frac * max(0.0, approach_kt - 20.0)
            self._fly(state, agl_target=0.0,
                      ias_target=max(ias_t, 15.0),
                      vs_target=self._profile.landing_vs_fpm,
                      throttle=THROTTLE_CRUISE)
        if agl <= FLARE_AGL_FT + 20.0:
            self._checklist("before_landing")
            if not self._checklist_ready("before_landing") \
                    or not self._landing_authorized(state):
                self._fly(state,
                          agl_target=max(HOVER_AGL_FT,
                                         min(agl, FINAL_AGL_FT)),
                          ias_target=0.0, vs_target=0.0,
                          throttle=THROTTLE_CRUISE)
                return
            self._goto("landing")

    def _approach_to_the_spot(self, state, agl: float,
                              dist: float) -> None:
        """The approach flown to a place, not to a height.

        The old approach came down as soon as the circuit height was
        reached inside three miles and landed wherever that put it --
        up to three miles short, on whatever was underneath. A
        helicopter approach is an angle to a spot: the circuit height
        is held until the spot sits on a six-degree line, the line is
        flown down to a hover height over it, and the speed comes off
        with the distance so the aircraft arrives at a walk.
        """
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        point = self._destination_point()
        if point is not None and getattr(state, "has_position", False):
            if dist <= 0.2 and getattr(self, "_final_hdg", None) is None:
                # Freeze only the last few hundred yards. Locking the
                # bearing six tenths out makes the turn onto it drift
                # onto a parallel line the heading hold can never
                # re-intercept; earlier than this the bearing is the
                # interception. Inside it the speed is already low and
                # the frozen course is what prevents the powered orbit.
                self._final_hdg = state.bearing_to(point[0], point[1]) % 360.0
            elif dist > 1.0:
                self._final_hdg = None
                # A go-around/repositioning is a new final, not a
                # continuation of the last deceleration schedule. Keeping
                # the minimum speed cap across it traps the helicopter at
                # approach-end speed for the whole outbound leg and the
                # next inbound leg.
                self._approach_speed_cap = None
        height = HOVER_AGL_FT + dist * APPROACH_FT_PER_NM
        on_the_line = height < PATTERN_AGL_FT
        # The speed a conservative half-knot-a-second deceleration arrives
        # at a walk from: about thirty-five knots in hand at two hundred feet,
        # the corner of the height-velocity curve, and off from there.
        from .trajectory import stopping_speed_kt
        speed = stopping_speed_kt(dist, final_kt=8.0, decel_kt_s=0.45,
                                  cap_kt=self.state.ias_approach_kt)
        # The deceleration is monotonic. Once the spot has been overshot
        # or the bearing swings, distance grows again; recomputing the
        # stopping speed from the larger distance otherwise commands the
        # helicopter back up toward approach speed and turns the final
        # into a powered orbit.
        cap = getattr(self, "_approach_speed_cap", None)
        speed = min(speed, cap) if cap is not None else speed
        self._approach_speed_cap = speed
        # The rate the line asks for at this groundspeed, never more
        # than the profile's descent onto a spot allows near the ground.
        vs = -gs * 101.3 * (APPROACH_FT_PER_NM / 6076.0) \
            if on_the_line else 0.0
        # The line is flown down to hover height, not into the ground:
        # below the hover the descent is the landing stage's to make,
        # once the speed has come off. Left unfloored the target walks
        # the airframe into the surface with the speed still on.
        vs_now = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        forward = abs(self._forward_kt(state))
        energy_ok = gs <= 25.0 and forward <= 15.0
        sink_floor = -max(600.0, abs(float(
            getattr(self._profile, "landing_vs_fpm", -300.0))) * 2.5)
        sink_ok = vs_now >= sink_floor
        low_close = dist <= SPOT_NM and agl <= FLARE_AGL_FT + 10.0
        if low_close and not (energy_ok and sink_ok):
            reason = "sink rate" if not sink_ok else "speed not decayed"
            self._missed_approach(state, agl, speed, reason)
            return
        self._fly(state, agl_target=max(HOVER_AGL_FT,
                                        min(PATTERN_AGL_FT, height)),
                  ias_target=speed, vs_target=max(vs, -700.0),
                  throttle=THROTTLE_CRUISE)
        nearest = min(getattr(self, "_spot_nearest_nm", dist), dist)
        self._spot_nearest_nm = nearest
        over = dist <= SPOT_NM and energy_ok and sink_ok
        # Low and close with the energy and sink under control IS the
        # landing; a fast or steep low arrival was sent around above.
        low_arrival = low_close and energy_ok and sink_ok
        over = over or low_arrival
        # Once the closest point is behind it the approach is over. Low
        # and slow the machine is put down a few yards on; otherwise the
        # growing distance must not be followed back up the angle as a
        # powered outbound orbit -- that is a missed approach and a new
        # final.
        past_spot = dist > nearest + 0.02 and nearest < 0.15
        past = (past_spot and agl < 150.0 and energy_ok and sink_ok)
        if past_spot and not past:
            self._missed_approach(state, agl, speed, "spot overshot")
            return
        if over or past:
            self._checklist("before_landing")
            if not self._checklist_ready("before_landing") \
                    or not self._landing_authorized(state):
                self._fly(state,
                          agl_target=max(HOVER_AGL_FT,
                                         min(agl, FINAL_AGL_FT)),
                          ias_target=0.0, vs_target=0.0,
                          throttle=THROTTLE_CRUISE)
                return
            self._goto("landing")

    def _landing(self, state) -> None:
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if getattr(state, "on_ground", False):
            # Contact/touchdown owns the axes directly: fence the fast
            # attitude servo before the first grounded write so its 0.8 s
            # lease cannot restore the old airborne collective/attitude.
            self._fence_fast_if_active()
            # A single raw on_ground frame is not a touchdown: X-Plane's
            # gear contact can bounce or flicker for a tick while the
            # helicopter is still low and descending. Debounce consecutive
            # grounded ticks before committing to shutdown; if contact is
            # lost first, fall through and keep flying the landing.
            now = time.monotonic()
            if not getattr(self, "_ground_contact_since", 0.0):
                self._ground_contact_since = now
            self._ground_contact_ticks = int(
                getattr(self, "_ground_contact_ticks", 0) or 0) + 1
            if self._ground_contact_ticks == 1:
                vs_now = float(
                    getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
                sink = vs_now if abs(vs_now) > 0.1 else float(
                    getattr(self, "_last_air_vs_fpm", 0.0) or 0.0)
                bank = abs(float(
                    getattr(state, "bank_deg", 0.0) or 0.0))
                drift = abs(float(
                    getattr(state, "ground_speed_kt", 0.0) or 0.0))
                yaw_rate = abs(float(
                    getattr(state, "yaw_rate_degs", 0.0) or 0.0))
                self._touchdown_sink_fpm = sink
                self._touchdown_bank_deg = bank
                self._touchdown_drift_kt = drift
                self._touchdown_yaw_rate = yaw_rate
                self._touchdown_hard = bool(
                    sink < TOUCHDOWN_HARD_SINK_FPM
                    or bank > TOUCHDOWN_MAX_BANK_DEG
                    or drift > TOUCHDOWN_MAX_DRIFT_KT)
            hard = bool(getattr(self, "_touchdown_hard", False))
            if hard:
                # A hard/banked touchdown is not a cue to chop the lever
                # and shut down: hold a light cushion and let the machine
                # settle before committing.
                self._deactivate_fast_capture()
                self._touchdown_committed = True
                held = float(getattr(self, "_collective_last_pct", 0.0)
                             or self.state.coll_trim or 15.0)
                held = max(10.0, min(held, float(self.state.coll_trim or 20.0)))
                self._collective(held)
                self._direct_longitudinal(CYCLIC_TRIM_HOVER)
                self._direct_lateral(0.0)
                self._direct_pedal(0)
                if now - float(self._ground_contact_since) \
                        < TOUCHDOWN_HARD_HOLD_S:
                    return
            elif self._ground_contact_ticks < TOUCHDOWN_SETTLE_TICKS:
                self._collective(5.0)
                self._direct_longitudinal(CYCLIC_TRIM_HOVER)
                self._direct_lateral(0.0)
                self._direct_pedal(0)
                return
            # Touchdown confirmed: collective down, cyclic and pedals
            # centred, parking brake set, then shutdown.
            self._touchdown_committed = True
            self._deactivate_fast_capture()
            self._collective(5.0)
            self._direct_longitudinal(CYCLIC_TRIM_HOVER)
            self._direct_lateral(0.0)
            self._direct_pedal(0, immediate=True)
            self._send(STEERING_SET, 0)
            self._send(b"PARKING_BRAKE_SET", 1)
            self._checklist("after_landing")
            self._goto("shutdown")
            return
        if getattr(self, "_ground_contact_ticks", 0):
            # Bounce/flicker before commitment: discard the contact latch
            # and resume the landing law below.
            self._ground_contact_ticks = 0
            self._ground_contact_since = 0.0
            self._touchdown_committed = False
            self._touchdown_hard = False
        # A helicopter lands into wind where it has the pedal authority to
        # choose; a bearing to a spot under the aircraft would otherwise
        # swing through every point of the compass. Calm air keeps the
        # heading the landing began on. The heading is re-aligned when the
        # wind shifts, and the component limits are checked every pass.
        self._update_landing_wind_heading(state)
        self._check_wind_limits(state, "landing",
                                heading=getattr(self, "_land_hdg", None))
        # A helicopter is put down from a hover, not flown on at
        # approach speed: the forward speed comes off first, at hover
        # height, and only a helicopter that has stopped is let down.
        # The flare: the rate comes off under FLARE_AGL_FT so the skids
        # meet the ground rather than the airframe meeting it fast.
        forward_kt = abs(self._forward_kt(state))
        ground_kt = abs(float(
            getattr(state, "ground_speed_kt", 0.0) or 0.0))
        if agl <= 8.0 and (forward_kt > 8.0 or ground_kt > 8.0):
            self._missed_approach(state, agl,
                                  float(getattr(state, "indicated_airspeed_kt",
                                                0.0) or 0.0),
                                  "speed not decayed at landing")
            return
        moving = forward_kt > 8.0
        ahead, right = self._spot_offset_m(state)
        off = math.hypot(ahead, right)
        if off > 100.0 and agl > 40.0 and self._elapsed() > 120.0:
            self._missed_approach(state, agl,
                                  float(getattr(state, "indicated_airspeed_kt",
                                                0.0) or 0.0),
                                  "spot not reached")
            return
        # Stopped short of the spot or carried past it: the last yards
        # are hover-taxied, nose where it is. Given up -- and the
        # landing made where the helicopter is -- if the spot is not
        # coming closer, since a control that answers backwards on this
        # model would otherwise be chased across the airfield.
        best = off if moving             else min(getattr(self, "_spot_best_m", off), off)
        self._spot_best_m = best
        taxi = 20.0 < off < 600.0 and agl > 6.0 \
            and self._elapsed() < 120.0 and off < best + 40.0
        self._side_want_kt = _clamp(right * 0.1, -6.0, 6.0) if taxi else 0.0
        if taxi:
            self._fly(state, agl_target=max(HOVER_AGL_FT * 0.5,
                                            min(agl, HOVER_AGL_FT)),
                      ias_target=_clamp(ahead * 0.15, -3.0, 15.0),
                      vs_target=0.0, throttle=THROTTLE_CRUISE)
        elif moving and agl > 6.0:
            self._fly(state, agl_target=max(HOVER_AGL_FT * 0.5,
                                            min(agl, HOVER_AGL_FT)),
                      ias_target=0.0, vs_target=0.0,
                      throttle=THROTTLE_CRUISE)
        else:
            vs_target = (self._profile.landing_vs_fpm
                         if agl > FLARE_AGL_FT else -120.0)
            self._fly(state, agl_target=0.0, ias_target=0.0,
                      vs_target=vs_target, throttle=THROTTLE_CRUISE)
        if self._elapsed() > 300.0:
            self._overdue(state, "landing", "")

    def _overdue(self, state, what: str, onward: str) -> None:
        """A stage that ran out of clock.

        A stage is done when the helicopter gets there, not when a clock
        says so -- and an error takes the FO's hands off the controls
        besides, which nobody's flying survives in the air. The clock is
        said once and the flight goes on to the stage that follows, or
        keeps working the one it is in.
        """
        if getattr(self, "_overdue_said", "") != what:
            self._overdue_said = what
            self._emit("warning",
                       f"Rotorcraft {what} is taking longer than planned; "
                       "continuing", "autonomous.rotorcraft.overdue")
        if onward:
            self._goto(onward)

    # -- the failure ---------------------------------------------------------

    def _demeanor(self, state) -> str:
        """How hard the axes may travel: smooth, gentle or urgent.

        The precision stages -- the hover, the approach, the landing --
        spend the last of the cyclic carefully. An autorotation, an
        engine that has stopped, or an emergency the aeroplane's FO has
        declared gets everything the clamps allow.
        """
        if self.state.stage == "autorotate" or self._engine_lost(state) \
                or getattr(self.owner.state, "emergency", ""):
            return "urgent"
        if self.state.stage in ("hover", "approach", "landing"):
            return "gentle"
        return "smooth"

    def _engine_lost(self, state) -> bool:
        """Whether every engine the sim reports has stopped, airborne.

        The rotor's stored energy does not mean the engines are still
        burning: an engine failure is judged on the published combustion
        flags, and the autorotation starts now, not after Nr decays past
        the phantom-flag threshold. Every slot up to the reported engine
        count must confirm out so an unpublished combustion flag on a
        multi-engine helicopter is never mistaken for all-engine loss.
        The short debounce below still rejects a single noisy frame.
        """
        if getattr(state, "on_ground", True):
            self._engine_lost_since = 0.0
            return False
        out, seen = self.owner._engines_out(state)
        count = int(getattr(state, "engine_count", 0) or 0)
        expected = max(count, seen)
        master_running = getattr(state, "engines_running", None)
        lost = (
            (expected > 0 and out >= expected)
            or (seen > 0 and out >= seen and master_running is False)
        )
        if not lost and seen == 0:
            # No combustion flags published at all: fall back to a collapse
            # of the rotor speed the model does publish, debounced the same
            # way so a transient droop is not treated as an engine failure.
            rpm = _rotor_rpm(state)
            if rpm is not None:
                nr_min = float(getattr(self._limits, "nr_min_pct", 0.0)
                               or 90.0)
                lost = rpm < max(50.0, nr_min - 25.0)
        if not lost:
            self._engine_lost_since = 0.0
            return False
        now = time.monotonic()
        if not getattr(self, "_engine_lost_since", 0.0):
            self._engine_lost_since = now
            return False
        # X-Plane combustion flags can flicker through the liftoff torque
        # transient. One frame is not a powerplant failure, and treating it
        # as one switched the live S76 into autorotation--centring every
        # attitude input--in the middle of its first successful capture.
        return now - self._engine_lost_since >= 2.0

    def _autorotate(self, state) -> None:
        """The engine-out landing: the rotor's energy spent to touch down.

        A real autorotation is three moves -- the collective goes down at
        once to keep the rotor turning, the cyclic holds the speed the
        rotor likes (near the type's approach figure), and at the bottom
        the flare trades speed for rotor and the collective comes up to
        spend what is left against the last few feet. That is flown here:
        low collective and approach speed down to FLARE_AGL_FT, the flare
        and the pull under it, then the ground.
        """
        self._fence_fast_if_active()
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if getattr(state, "on_ground", False):
            # Down: collective all the way, the rest centred, parking
            # brake on (every landing path must leave the rotorcraft
            # secured, not only the powered one), the leg over.
            self._collective(0.0)
            self._direct_longitudinal(0.0)
            self._direct_lateral(0.0)
            self._direct_pedal(0, immediate=True)
            self._send(STEERING_SET, 0)
            self._send(b"PARKING_BRAKE_SET", 1)
            self._checklist("after_landing")
            self._goto("shutdown")
            return
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        comb = _combustion_state(state)
        any_lit = comb is True
        # An engine that relights or is still burning: restore flight idle
        # rather than cutting fuel. With height and speed to fly, leave
        # the autorotation for a recovery stage; the next tick's stage
        # law owns the lever again.
        if any_lit and ((agl >= 100.0 and ias >= 20.0) or agl >= 300.0):
            self._throttle(self._governed_throttle(
                state, THROTTLE_FLIGHT_IDLE,
                float(getattr(self, "_collective_last_pct", 8.0) or 8.0)))
            stage_from = getattr(self, "_autorotate_from", "") or ""
            if agl >= 250.0 and ias >= 25.0:
                target = ("approach"
                          if stage_from in ("approach", "landing", "hover", "")
                          else "climb")
            else:
                target = "approach"
            self._autorotate_from = ""
            self._engine_lost_since = 0.0
            self._goto(target)
            return
        if any_lit:
            self._throttle(self._governed_throttle(
                state, THROTTLE_FLIGHT_IDLE,
                float(getattr(self, "_collective_last_pct", 8.0) or 8.0)))
        elif comb is False or (
            comb is None and getattr(state, "engines_running", None) is False
        ):
            self._throttle(0)
        prof = self._profile
        hover_coll = float(getattr(prof, "hover_coll_pct", 0.0) or 0.0)
        if hover_coll <= 0.0:
            hover_coll = float(getattr(self.state, "coll_trim", COLL_TRIM_PCT)
                               or COLL_TRIM_PCT)
        hover_coll = _clamp(hover_coll, 10.0, 85.0)
        low_coll = 8.0
        rpm = _rotor_rpm(state)
        limits = getattr(self, "_limits", None)
        nr_auto_min = float(getattr(limits, "nr_auto_min_pct", 0.0) or 90.0)
        nr_auto_max = float(getattr(limits, "nr_auto_max_pct", 0.0) or 110.0)
        nr_want = _clamp(nr_auto_min + 5.0, 90.0, nr_auto_max)
        vs_fpm = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        sink_fps = max(0.0, -vs_fpm) / 60.0
        flare_agl = float(getattr(prof, "auto_flare_ft", 0.0)
                          or FLARE_AGL_FT)
        flare_agl = max(flare_agl, sink_fps * 2.0)
        pull_agl = max(10.0, sink_fps * 0.5)
        # Rotor energy gates the flare pull: pulling full hover pitch
        # into a slow rotor stalls it and drops the aircraft. Low Nr
        # keeps most of the collective stowed while the cyclic flare and
        # the rotor's stored energy rebuild speed.
        if rpm is None:
            nr_factor = 1.0
        else:
            nr_floor = max(0.0, nr_auto_min - 5.0)
            nr_full = nr_auto_min + 5.0
            nr_factor = _clamp(
                (rpm - nr_floor) / max(1.0, nr_full - nr_floor),
                0.15, 1.0)
        # A high sink rate needs a taller flare and more pull authority.
        pull_margin = _clamp(4.0 + sink_fps * 0.08, 4.0, 12.0)
        pull_target = low_coll + (
            hover_coll + pull_margin - low_coll) * nr_factor
        pull_target = _clamp(pull_target, low_coll, 95.0)
        if agl > flare_agl:
            coll = low_coll
            if rpm is not None:
                if self._use_pids:
                    try:
                        coll += self._pid("rotor").update(
                            rpm - nr_want, learn=False)
                    except TypeError:
                        coll += self._pid("rotor").update(rpm - nr_want)
                else:
                    coll += _clamp((rpm - nr_want) * 0.5, -4.0, 10.0)
            coll = _clamp(coll, 2.0, max(low_coll, min(40.0,
                                                       hover_coll + 5.0)))
            self._collective(coll)
            auto_kt = self._profile.auto_kt or self.state.ias_approach_kt
            err = auto_kt - ias
            if self._use_pids:
                try:
                    axis = CYCLIC_TRIM_AIRBORNE - self._pid("cyclic") \
                        .update(err, measurement=ias, learn=False)
                except TypeError:
                    axis = CYCLIC_TRIM_AIRBORNE - self._pid("cyclic") \
                        .update(err, measurement=ias)
            else:
                axis = CYCLIC_TRIM_AIRBORNE - CYCLIC_KT_PER_AXIS * err
            self._direct_longitudinal(_clamp(axis, -CYCLIC_MAX, CYCLIC_MAX))
            self._direct_lateral(self._lateral_trim_axis(state))
            want_hdg = self._desired_track(state)
            if want_hdg is not None:
                err_h = heading_error_deg(
                    want_hdg, float(getattr(state, "heading_true", 0.0)
                                    or 0.0))
                err_h, self._turn_commit = committed_error(
                    err_h, getattr(self, "_turn_commit", 0))
                gs_h = float(getattr(state, "ground_speed_kt", 0.0)
                             or 0.0)
                demand = int(_clamp(PEDAL_DEG_PER_AXIS * err_h
                                    * _clamp(PEDAL_AUTH_NOMINAL
                                             / _pedal_authority_at(
                                                 self, gs_h), 0.5, 2.0),
                                    -PEDAL_MAX, PEDAL_MAX))
                _pedal_check(self, demand, float(
                    getattr(state, "heading_true", 0.0) or 0.0), gs_h)
                pedal = demand * _pedal_dir(self)
                self._direct_pedal(pedal)
        elif agl > pull_agl:
            progress = _clamp(
                (flare_agl - agl) / max(1.0, flare_agl - pull_agl),
                0.0, 1.0)
            coll = low_coll + (pull_target - low_coll) * progress
            self._direct_longitudinal(_clamp(
                -CYCLIC_TRIM_AIRBORNE + 40.0 * ias, 0, CYCLIC_MAX))
            self._collective(coll)
        else:
            self._collective(pull_target)
            self._direct_longitudinal(0.0)
            self._direct_lateral(0.0)
        if self._elapsed() > 300.0:
            self._overdue(state, "autorotation", "")

    # -- shutdown -----------------------------------------------------------

    def _shutdown(self, state) -> None:
        """Wait for settled ground state, run shutdown checklist, cool down, and cut."""
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        on_ground = bool(getattr(state, "on_ground", True))
        if not on_ground or gs > 2.0:
            if not self.state.shutdown_sent:
                # Bounce/flicker before the engine was cut: do not chop
                # collective/throttle and slam the parking brake while
                # airborne. Return to the landing law and recover/land.
                self._touchdown_committed = False
                self._ground_contact_ticks = 0
                self._ground_contact_since = 0.0
                self.state.shutdown_at = 0.0
                with contextlib.suppress(Exception):
                    self.owner.state.shutdown_at = 0.0
                self._goto("landing")
                return
            # The shutdown event is already out; leave the controls alone
            # rather than driving a low/airborne helicopter into the ground.
            return
        self._fence_fast_if_active()
        rpm = _rotor_rpm(state)
        running_state = _combustion_state(state)
        running = running_state is True
        unknown_running = running_state is None
        if not self.state.shutdown_at:
            self.state.shutdown_at = time.monotonic()
            with contextlib.suppress(Exception):
                self.owner.state.shutdown_at = self.state.shutdown_at
            self._checklist("shutdown")
            self._throttle(0)
            self._collective(0.0)
            self._direct_longitudinal(0.0)
            self._direct_lateral(0.0)
            self._direct_pedal(0, immediate=True)
            self._send(b"PARKING_BRAKE_SET", 1)
            self._engine_stop_retry_at = 0.0
        elapsed = time.monotonic() - self.state.shutdown_at
        if not self.state.rotor_brake_sent \
                and _rotor_brake_available(state) \
                and rpm is not None and 0.0 <= rpm < ROTOR_BRAKE_BELOW_PCT \
                and (self._send(ROTOR_BRAKE_ON, 0)
                     or self._send(ROTOR_BRAKE, 1)):
            # ROTOR_BRAKE is a stepper; the explicit ON goes first and the
            # stepper is the fallback for a model that maps neither. The
            # RPM and combustion-off interlocks prevent braking a running rotor.
            self.state.rotor_brake_sent = True
        itt = float(getattr(state, "eng_itt_c", 0.0) or 0.0)
        idle_itt = self._limits.itt_idle_c
        cooled = (elapsed >= SHUTDOWN_COOLDOWN_S
                  or (rpm is not None and rpm < 30.0)
                  or (idle_itt and 0.0 < itt <= idle_itt))
        coll_pos = _collective_position(state)
        low_collective = (coll_pos is None
                          or coll_pos <= SHUTDOWN_ENGINE_COLLECTIVE_PCT)
        settled_fn = getattr(self.owner, "_checklists_settled", None)
        settled = bool(settled_fn()) if callable(settled_fn) else True
        if (running or unknown_running) and cooled and low_collective:
            if not self.state.shutdown_sent:
                if not settled and elapsed < SHUTDOWN_COOLDOWN_S:
                    return
                self.state.shutdown_sent = True
                self._engine_stop_retry_at = time.monotonic()
                self._send(ENGINE_STOP, 1)
                self._emit("info", "Engine shutdown requested (best effort)",
                           "autonomous.rotorcraft.shutdown")
            else:
                retry_at = float(getattr(self, "_engine_stop_retry_at", 0.0)
                                 or 0.0)
                if retry_at <= 0.0:
                    retry_at = self._engine_stop_retry_at = time.monotonic()
                elif time.monotonic() - retry_at >= ENGINE_STOP_RETRY_S:
                    self._engine_stop_retry_at = time.monotonic()
                    self._send(ENGINE_STOP, 1)
                    fallback = getattr(self.owner, "_shutdown_engines", None)
                    if callable(fallback):
                        try:
                            fallback()
                        except Exception:
                            log.debug("rotorcraft shutdown fallback failed",
                                      exc_info=True)
        # Securing electrics needs positive stopped evidence -- combustion
        # published off and a published rotor at rest -- or the conservative
        # timeout where a model simply publishes neither channel.
        rotor_stopped = rpm is not None and rpm <= 1.0
        positive_stopped = (running_state is False) and rotor_stopped
        timeout_stopped = (elapsed >= SHUTDOWN_SECURE_TIMEOUT_S
                           and running_state is not True
                           and (rpm is None or rpm <= 1.0))
        if not self.state.shutdown_secured and settled \
                and (positive_stopped or timeout_stopped
                     or (running_state is False and rpm is None
                         and elapsed >= SHUTDOWN_SECURE_TIMEOUT_S)):
            # Electrics go off only after the engines and rotor have stopped
            # and the shutdown checklist is finished. This also runs when the
            # engines were already out on arrival (an engine-out landing), so
            # the aircraft is still secured and the battery is not left alive.
            self.state.shutdown_secured = True
            self._send(b"AVIONICS_MASTER_SET", 0)
            self._send(b"MASTER_BATTERY_SET", 0)
        if self.state.shutdown_secured:
            self._goto("done")
            return
        if elapsed > 10.0 and not self.state.shutdown_warned \
                and (running or unknown_running or rpm is None):
            self.state.shutdown_warned = True
            if unknown_running or rpm is None:
                message = ("Engine or rotor state unavailable; "
                           "holding shutdown")
            else:
                message = "Engine or rotor still active; holding shutdown"
            self._emit("warning", message,
                       "autonomous.rotorcraft.shutdown_hold")

    def _done(self, state) -> None:
        """The leg is over: chain the next or finish, as the owner does."""
        if self.owner._chained:
            if self.owner.state.phase != AutonomousPhase.CHAIN_NEXT:
                self.owner._transition(AutonomousPhase.CHAIN_NEXT)
            return
        self._finish()

    def _finish(self) -> None:
        """Emit the completion once, hand off controls, and park in COMPLETE."""
        if self.owner.state.phase != AutonomousPhase.COMPLETE:
            self.handoff()
            self._emit("info", "Autonomous rotorcraft flight completed",
                       "autonomous.completed")
            self.owner._transition(AutonomousPhase.COMPLETE)

    # -- the controls -------------------------------------------------------

    def _learn_collective_trim(self, state, pos, *, cruise: bool = False) -> None:
        """Slow per-second mean-collective learning from physical telemetry.

        The update is rate * dt, not per-call, so a faster control loop
        does not learn faster; the timestamp is clamped so a pause cannot
        create an instant jump. Only a published physical lever position
        (never our own override echo) teaches the trim, and both the state
        and the stored value stay inside the physical hover/climb band.
        """
        if not self._adaptive_live():
            return
        physical = self._collective_position_for_learning(state)
        if physical is None or physical <= 5.0:
            return
        if pos is not None and not math.isfinite(pos):
            return
        now = time.monotonic()
        attr = "_coll_trim_cruise_at" if cruise else "_coll_trim_learn_at"
        last = float(getattr(self, attr, 0.0) or 0.0)
        if last <= 0.0:
            setattr(self, attr, now)
            return
        dt = min(COLL_LEARN_DT_MAX, max(0.0, now - last))
        if dt <= 0.0:
            return
        setattr(self, attr, now)
        target = self._clamp_coll_trim(physical)
        if cruise:
            old = self._clamp_coll_trim(self.state.coll_trim_cruise)
            learned = self._clamp_coll_trim(
                old + COLL_ADAPT * dt * (target - old))
            self.state.coll_trim_cruise = learned
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                adapt.set("coll.trim.cruise", round(learned, 2))
        else:
            old = self._clamp_coll_trim(self.state.coll_trim)
            learned = self._clamp_coll_trim(
                old + COLL_ADAPT * dt * (target - old))
            self.state.coll_trim = learned
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                adapt.set("coll_trim", round(learned, 2))

    def _fly(self, state, *, agl_target=None, alt_target=None,
             ias_target=None, vs_target=0.0, throttle=None) -> None:
        """One pass of the three axes, in the order a pilot thinks of them:
        collective for height, cyclic for speed, pedals for heading."""
        # A fresh slow composition supersedes the last pass's protection
        # latch; _protect re-latches below if the envelope is still exceeded.
        self._fast_protect_coll = None
        self._fast_protect_long = None
        agl = self._height_agl(state)
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        airborne = not bool(getattr(state, "on_ground", True))
        # How hard the axes may travel this pass: the precision stages
        # spend the last of the cyclic carefully; the urgent ones get
        # everything the clamps allow.
        axis_max = int(CYCLIC_MAX
                       * (0.7 if self._demeanor(state) == "gentle" else 1.0))
        pedal_max = int(PEDAL_MAX * (axis_max / CYCLIC_MAX))
        # Reduced anti-torque margin reserves pedal travel rather than
        # spending the last of the tail rotor's authority on a demand it
        # cannot hold.
        tail_margin = self._tail_rotor_margin(state)
        if tail_margin < 1.0:
            pedal_max = int(pedal_max * (0.65 + 0.35 * tail_margin))

        # H-V protection outside the departure profile: sustained
        # low-speed/low-height dwell in the transition stages climbs and
        # accelerates back out of the dead-man's curve.
        if agl_target is not None and airborne and self.state.stage in (
                "approach", "taxi") \
                and self._hv_dwell_exceeded(state, agl, ias):
            safe_agl = self._departure_safe_agl_ft()
            if agl_target < safe_agl:
                agl_target = safe_agl
            trans = max(20.0, float(
                getattr(self._profile, "transition_kt", TRANSITION_KT)
                or TRANSITION_KT))
            ias_target = max(float(ias_target or 0.0),
                             min(trans * 0.6, self._profile.max_ias_kt * 0.95))
            vs_target = max(float(vs_target or 0.0),
                            max(150.0, self._profile.climb_vs_fpm * 0.5))
            if throttle is not None:
                throttle = max(throttle, THROTTLE_CLIMB)
            if getattr(self, "_hv_warned_stage", "") != self.state.stage:
                self._hv_warned_stage = self.state.stage
                self._emit(
                    "warning",
                    "H-V exposure: climbing and accelerating out of the "
                    "low-speed/low-height region",
                    "autonomous.rotorcraft.hv_guard")

        # When AFCS is actively flying an IFR/AFCS-capable twin, yield raw cyclic/pedal writes.
        afcs_owning = bool(
            getattr(self, "_xp_hover_afcs", False)
            or (getattr(self.state, "afcs_engaged", False)
                and getattr(self._cat_profile, "afcs_capable", False)
                and getattr(state, "autopilot", False))
        )

        # -- collective: height, or rate of climb --------------------------
        if agl_target is not None:
            err = agl_target - agl
            if self.state.stage == "hover":
                # The check-hover capture is a vertical-speed capture, not a
                # step to level flight. Demanding zero rate at once made the
                # adaptive loop slash collective below deck idle after the
                # liftoff climb; the live S76 then fell back into a ground-
                # contact limit cycle. Shape a gentle rate from height error,
                # correct that rate, and keep the lever inside the narrow
                # band a pilot would use while capturing a hover.
                # Gentle outer loop: in pure vertical inertia a large
                # climb demand IS an overshoot design -- every foot of
                # height error asking sixty-plus fpm arrives at the
                # target with speed that cannot vanish. The hover
                # capture is allowed to take seconds; violence is not
                # allowed to happen at all.
                want_vs = _clamp(err * 3.5, -60.0, 90.0)
                # The learned figure, not the book figure: the adaptation
                # exists to refine the guess, and flooring it at the heavy
                # twin's number discards the refinement exactly when the
                # airframe hovers lower -- the constant excess power a
                # balloon is made of. The sane band only guards against a
                # corrupt store; inside it the loop is self-correcting,
                # because a figure too low presses the correction upward
                # and the mean-collective learning follows the need.
                base = _clamp(
                    self._collective_trim_for_height(state, agl, ias),
                    18.0, 85.0)
                now_coll = time.monotonic()
                last_at = float(getattr(self, "_vertical_coll_at", 0.0) or 0.0)
                dt_coll = max(0.05, now_coll - last_at) if last_at else 0.25
                self._vertical_coll_at = now_coll
                rate_err = want_vs - vs
                # PD, not PID. A fast integral inside this loop is the
                # porpoise's energy pump, verbatim in the live telemetry:
                # it charges to its rail through every valley and cannot
                # unwind through the peak, so the lever stays high exactly
                # when the machine needs it low -- net energy in, every
                # cycle, forever. The DC hover figure already has an
                # owner honest to the physics: the slow mean-collective
                # adaptation below, which learns the right statistic even
                # inside the oscillation. Fast loop for stability, slow
                # loop for trim; nothing in between is anything but pump.
                # Anticipation, the same cure family as the yaw band and
                # the capture's PI: proportional-on-lag is a relay by
                # construction -- the live porpoise was desired swinging
                # rail to rail on a three-to-four-second cycle, every
                # correction arriving half an oscillation late. Vertical
                # acceleration is the vertical channel's rate term: it
                # leads the speed by half a phase, so the lever starts
                # back BEFORE the climb has grown, which is the whole
                # job. The estimate is finite-differenced and half-
                # filtered -- noisy but fast, and the gain only needs it
                # directional.
                vs_prev = getattr(self, "_hover_vs_prev", None)
                vs_prev_at = float(getattr(self, "_hover_vs_prev_at", 0.0) or 0.0)
                accel = float(getattr(self, "_hover_vs_accel", 0.0) or 0.0)
                if vs_prev is not None and now_coll > vs_prev_at:
                    raw_a = _clamp((vs - float(vs_prev))
                                   / max(0.05, now_coll - vs_prev_at),
                                   -500.0, 500.0)
                    accel = 0.5 * accel + 0.5 * raw_a
                self._hover_vs_prev = vs
                self._hover_vs_prev_at = now_coll
                self._hover_vs_accel = accel
                prop = 0.04 * rate_err
                # Vertical acceleration is useful only while it is making
                # the rate error worse. Once the pull has started working,
                # the same sign-reversed term becomes a premature power cut:
                # the live R22 was still 87 fpm below its target rate yet
                # the positive acceleration it had just bought subtracted
                # fifteen per cent of collective, reversing the recovery
                # before the rate reached target. Worsening acceleration is
                # anticipation; improving acceleration is the recovery
                # itself and must not be fought.
                damp = -0.06 * accel
                if rate_err * accel >= 0.0:
                    damp = 0.0
                damp = _clamp(damp, -4.0, 4.0)
                # Small and patient in the nominal band, honest recovery
                # authority below it: a pilot hovers with the collective
                # nearly fixed and pressures of two or three points,
                # because the inflow lag turns authority into oscillation
                # -- but the same pilot, low and sinking, pulls the lever
                # decisively, and the ground effect there means the pull
                # buys climb without buying the balloon it would buy at
                # height. The trap the campaign's last four flights died
                # in was patient authority asked to do a recovery's work:
                # the correction arrived two seconds of inflow after the
                # contact it existed to prevent. Height schedules the
                # authority; the physics decides which pilot is needed.
                ceil = base + 18.0 if agl < 4.0 else base + 10.0
                desired = _clamp(base + prop + damp,
                                 base - 8.0, ceil)
                last_coll = float(getattr(self, "_collective_last_pct", desired)
                                  or desired)
                # Symmetric travel: faster up than down is an energy
                # ratchet in an oscillation -- power arrives fast and
                # leaves slow, so each cycle ends with more energy than
                # it began. A pilot's lever moves at the same rate both
                # ways, and at half the porpoise's period even this is
                # the difference between correction and commentary.
                up_slew = 35.0 * dt_coll
                down_slew = 35.0 * dt_coll
                delta = desired - last_coll
                slew = up_slew if delta > 0.0 else down_slew
                coll = last_coll + _clamp(delta, -slew, slew)
                now_log = time.monotonic()
                if now_log - float(getattr(self, "_hover_diag_at", 0.0) or 0.0) >= 1.0:
                    self._hover_diag_at = now_log
                    log.info(
                        "hover vertical: agl %.1f y %.1f ra %.1f vs %.0f "
                        "err %.1f want %.0f trim %.1f desired %.1f coll %.1f "
                        "prop %.1f damp %.1f acc %.0f ground %s release %s",
                        agl, float(getattr(state, "altitude_agl_ft", 0.0) or 0.0),
                        float(getattr(state, "radio_altitude_ft", 0.0) or 0.0),
                        vs, err, want_vs, self.state.coll_trim, desired, coll,
                        prop, damp, accel,
                        bool(getattr(state, "on_ground", True)),
                        bool(getattr(self, "_departure_release", False)))
            elif self._use_pids:
                pid = self._pid("collective")
                try:
                    corr = pid.update(err, rate=(vs_target or 0.0) - vs, learn=False)
                except TypeError:
                    corr = pid.update(err, rate=(vs_target or 0.0) - vs)
                coll = self._collective_trim_for_height(state, agl, ias) + corr
            else:
                coll = self._collective_trim_for_height(state, agl, ias) \
                    + COLL_KP_PER_FT * err \
                    + COLL_KD_PER_FPM * ((vs_target or 0.0) - vs)
            pos = self._collective_position_for_learning(state)
            # The mean collective IS the hover figure even inside the
            # porpoise: mean vertical acceleration over a cycle is zero,
            # so mean rotor thrust is the weight, and mean lever is the
            # figure that makes it. Gating the learning on small vertical
            # speed was the circular trap exactly backwards -- the
            # oscillation locked the gate, so the trim could never learn
            # because the machine oscillated, and it oscillated because
            # the trim was wrong. An unpublished lever is not a zero:
            # only a published physical position teaches the trim.
            if airborne and abs(err) < 40.0 and pos is not None \
                    and pos > 5.0 and self.state.stage == "hover":
                self._learn_collective_trim(state, pos)
        elif alt_target is not None:
            err = alt_target - alt
            limit = (min(self._profile.max_vs_fpm, abs(vs_target))
                     if vs_target else self._profile.max_vs_fpm)
            want_vs = _clamp(err * 2.0, -limit, limit)
            # Energy management before altitude management: below the
            # power-curve corner the altitude demand is exactly what
            # parks the machine in the mush -- every foot of climb the
            # loop asks for is induced power a slow rotor does not have,
            # and the lever pulled to hold height is the nose-up moment
            # that bleeds the speed further. A pilot spends the height
            # like a bank account: the descent is the price of the
            # speed, and the altitude comes back once the wing -- the
            # disc -- is flying fast again. Below the corner the climb
            # demand therefore fades out with the deficit and turns
            # into a deliberate slight descent at the worst of it.
            if ias_target and airborne and self.state.stage in (
                    "climb", "cruise", "descent"):
                corner = max(40.0, 0.55 * float(ias_target))
                if ias < corner:
                    deficit = _clamp((corner - ias) / corner, 0.0, 1.0)
                    want_vs = min(want_vs, 0.0) * (1.0 - deficit) \
                        - deficit * 300.0
            if self._use_pids:
                pid = self._pid("collective_cruise")
                try:
                    corr = pid.update(err * 0.1, rate=(want_vs - vs) * 0.1, learn=False)
                except TypeError:
                    corr = pid.update(err * 0.1, rate=(want_vs - vs) * 0.1)
                coll = self.state.coll_trim_cruise + corr
            else:
                coll = self.state.coll_trim_cruise \
                    + COLL_KP_PER_FT * err / 10.0 \
                    + COLL_KD_PER_FPM * (want_vs - vs) / 10.0
            pos = self._collective_position_for_learning(state)
            if airborne and abs(vs) < 150.0 and abs(err) < 40.0 \
                    and abs(ias - self.state.ias_cruise_kt) < 10.0 \
                    and pos is not None and pos > 5.0:
                self._learn_collective_trim(state, pos, cruise=True)
        else:
            coll = self._collective_trim_for_height(state, agl, ias)
        if self.state.stage == "hover" and agl_target is not None \
                and agl < agl_target and agl < 1.5:
            # The floor's only honest domain is the inch above the deck:
            # power below trim there is an arrival, not a correction.
            # Everywhere else it is the porpoise's pump, verbatim in the
            # live telemetry -- the height band of the whole oscillation
            # sits under the hover target, so the floor applied through
            # every peak exactly when the loop was asking to shed energy:
            # power added freely in the valleys, never removed at the
            # peaks, net energy in, every cycle, forever. The dump it once
            # protected against was the wound integral of the old loop;
            # the PD has no integral to wind down, and its downward
            # corrections in real air are the control, not the failure.
            coll = max(coll, max(COLL_TRIM_PCT, self.state.coll_trim))
        self._prev_coll = coll
        self._collective_demand_pct = coll
        if self.state.stage == "hover":
            # Keep the ground-effect ramp continuous across a bounce: its
            # next pass starts from what the airborne loop actually asked,
            # not from the lower value frozen at first weight-off.
            self._lift_coll = coll
            self._lift_coll_at = time.monotonic()
        # Even where the AFCS owns attitude, the stock X-Plane helicopter
        # mode does not own the collective: the experiment kept climbing on
        # the manual lever and descended into the ground when it was cut.
        # Meridian therefore always keeps the vertical/guidance layer.
        with self._io_lock():
            self._fast_coll = coll
        if not getattr(self, "_fast_active", False):
            self._collective(coll)

        # Attitude rates for inner-loop pitch/roll damping.
        now_att = time.monotonic()
        pitch_now = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        bank_now = float(getattr(state, "bank_deg", 0.0) or 0.0)
        prev_att = getattr(self, "_att_at", 0.0)
        pitch_rate = 0.0
        bank_rate = 0.0
        dt_att = 0.0
        if prev_att and now_att > prev_att:
            dt_att = max(0.05, now_att - prev_att)
            if getattr(self, "_pitch_last", None) is not None:
                pitch_rate = _clamp((pitch_now - self._pitch_last) / dt_att, -45.0, 45.0)
            if getattr(self, "_bank_last", None) is not None:
                bank_rate = _clamp((bank_now - self._bank_last) / dt_att, -45.0, 45.0)
        self._att_at = now_att
        self._pitch_last = pitch_now
        self._bank_last = bank_now

        want_hdg = self._desired_track(state)
        hdg_err = _heading_error(want_hdg, hdg) if want_hdg is not None else 0.0

        # -- cyclic longitudinal: airspeed ----------------------------------
        precision_fast = False
        lateral_fast = False
        if not afcs_owning:
            if ias_target is not None and airborne:
                ias_target = min(float(ias_target),
                                 self._profile.max_ias_kt * 0.95)
                slow = ias_target < 30.0
                measured = self._forward_kt(state) if slow else ias
                base = self.state.cyclic_trim
                arriving = self.state.stage in ("approach", "landing")
                fade_kt = max(30.0, self.state.ias_approach_kt) if arriving else 30.0
                if slow or (arriving and ias_target < fade_kt):
                    base = CYCLIC_TRIM_HOVER + (base - CYCLIC_TRIM_HOVER) \
                        * ias_target / fade_kt
                err = ias_target - measured
                if arriving and err < 0.0:
                    # Cruise trim is a forward-stick bias for staying fast.
                    # Carrying it into a deceleration cancels the first
                    # forty knots of aft-cyclic demand, which is exactly
                    # how a straight-in approach arrived over the spot
                    # still twenty knots hot. Deceleration starts from
                    # the hover reference instead.
                    base = max(base, CYCLIC_TRIM_HOVER)
                if arriving and err < -4.0:
                    err = -4.0 + (err + 4.0) * 8.0
                low_speed = measured < 30.0 or slow
                precision = low_speed and (self.state.stage in (
                    "hover", "approach", "landing", "taxi")
                    or (self.state.stage == "departure" and measured < 30.0)
                    or (self.state.stage in ("climb", "cruise", "descent")
                        and measured < 20.0))
                # A machine down at twenty knots in cruise is not cruising:
                # it is parked on the backside of the power curve, where
                # less translational lift needs more power, more power is
                # more nose-up, and more nose-up is less speed -- the mush
                # the live R22 keeps sinking into for whole minutes while
                # the proportional law's third-of-travel stick cannot dig
                # it out. The low-speed precision law is exactly the
                # attitude-capture built for translation at these speeds;
                # there is no third regime for it to confuse with the
                # hover's, because the speed itself decides.
                if precision:
                    # Low-speed translation is flown as a small attitude
                    # target, exactly as in the weight-off capture. The
                    # velocity error chooses the nose attitude needed to
                    # accelerate back against the drift; rate damping then
                    # captures it without the old dead handoff to a
                    # proportional-only 30-axis/kt law.
                    # The reference is the learned hover posture, bounded to
                    # the few degrees of nose-up a light helicopter actually
                    # carries in a hover. The deck pivot's fifteen-to-twenty
                    # degree pose is not that posture: the skids are reacting
                    # much of the moment there. Adopting it airborne leaves
                    # the disc pointed aft even with forward cyclic, which is
                    # precisely the backward-accelerating liftoff the live R22
                    # showed. Drift offsets ride on the bounded posture.
                    nose_down = -6.0
                    if self.state.stage in ("climb", "cruise", "descent"):
                        # Out of the hover the escape from the mush is a
                        # dive, not a posture: six degrees of nose-down at
                        # fifteen knots in a descent attitude is what the
                        # speed is bought with, and capping the dive at
                        # the hover's decorum is why the live machine
                        # wallowed for whole minutes without ever quite
                        # accelerating through the corner.
                        nose_down = -14.0
                    desired_pitch = _clamp(
                        (measured - ias_target) * 0.9 + 1.0, nose_down, 5.0)
                    # Flapback is a continuous moment, so the hover owes a
                    # continuous forward-stick DC. A pure proportional loop
                    # can only make that DC out of steady-state error: the
                    # live handoff equilibrium was thirty-to-fifty degrees
                    # nose-up because that is the error a gain of a
                    # hundred-twenty needs to equal the trim. The capture
                    # already learned the figure -- carry it in and keep
                    # integrating it here, instead of paying the nose for
                    # it a second time.
                    trim = float(getattr(self, "_capture_pitch_trim", 0.0) or 0.0)
                    axis = (trim
                            + (desired_pitch - pitch_now) * 55.0
                            - self._out_rate(pitch_rate, 50.0))
                    trim_dt = max(0.0, min(0.2, dt_att)) if dt_att else 0.0
                    if trim_dt and abs(pitch_rate) < 10.0:
                        self._capture_pitch_trim = _clamp(
                            trim + (desired_pitch - pitch_now) * 45.0 * trim_dt,
                            -6500.0, 1000.0)
                    sim_fast = getattr(self.owner, "sim", None)
                    if self._fast_values_live():
                        # The same law, the fast cadence: the attitude
                        # reference this branch just chose is the fast
                        # servo's to hold against fresh telemetry.
                        self._ensure_fast_loop()
                        with self._io_lock():
                            self._fast_des_pitch = desired_pitch
                            self._fast_trim_long = trim
                            self._fast_att_long = True
                            self._fast_until = now_att + 0.8
                            self._fast_active = True
                        precision_fast = True
                elif self._use_pids:
                    try:
                        axis = (base - self._pid("cyclic").update(
                            err, measurement=measured, learn=False))
                    except TypeError:
                        axis = (base - self._pid("cyclic")
                                .update(err, measurement=measured))
                else:
                    axis = base - CYCLIC_KT_PER_AXIS * err
                # Pitch attitude rate damper softens phugoid/ballooning.
                # Positive axis is aft/nose-up, so positive theta-rate must
                # reduce the demand; adding it fed the phugoid instead.
                axis_base = axis
                if not precision:
                    axis -= pitch_rate * 45.0
                if ias < 45.0 and agl > 200.0 and not slow:
                    axis -= 1500
                    axis_base -= 1500
                if abs(err) < 3.0 and abs(vs) < 200.0 and not slow \
                        and not (ias < 45.0 and agl > 200.0) \
                        and self._adaptive_live():
                    learned = self._clamp_cyclic_trim(
                        self.state.cyclic_trim
                        + (axis - self.state.cyclic_trim) * 0.05)
                    self.state.cyclic_trim = learned
                    adapt = getattr(self, "_adapt", None)
                    if adapt is not None:
                        adapt.set("cyclic.trim", round(learned, 1))
                elif not self._use_pids and not slow and abs(err) >= 3.0 \
                        and abs(ias - self.state.last_ias_kt) < 0.15:
                    self.state.cyclic_trim = self._clamp_cyclic_trim(
                        self.state.cyclic_trim
                        - _clamp(err, -20.0, 20.0) * 1.5)
                demand = int(_clamp(axis, -axis_max, axis_max))
                self._axis_long_dbg = demand
                _cyclic_check(self, demand, pitch_now)
                if not precision_fast:
                    sim_np = getattr(self.owner, "sim", None)
                    if airborne and self._fast_values_live():
                        # Forward flight gets the damper without an
                        # attitude reference: publish the undamped base
                        # axis so the 12 Hz servo applies rate damping once.
                        self._ensure_fast_loop()
                        with self._io_lock():
                            self._fast_att_long = False
                            self._fast_trim_long = float(
                                int(_clamp(axis_base, -axis_max, axis_max)))
                            self._fast_until = now_att + 0.8
                            self._fast_active = True
                        precision_fast = True
                if not precision_fast:
                    self._send(CYCLIC_LONG_SET, demand * _cyclic_dir(self))
            elif not airborne:
                self._send(CYCLIC_LONG_SET, CYCLIC_TRIM_HOVER)

            # -- cyclic lateral: bank-to-turn in cruise + drift/roll damping ----
            lat = self._lateral_trim_axis(state)
            lat_base = lat
            if airborne and ias >= 25.0 and (self.state.stage in (
                    "departure", "climb", "cruise", "descent")
                    or (self.state.stage == "approach" and ias >= 30.0)):
                # Coordinated bank-to-turn on turns > 5 deg, damped on roll rate.
                bank_want = _clamp(hdg_err * 0.7, -20.0, 20.0) if abs(hdg_err) > 5.0 else 0.0
                raw_hdg_t = getattr(state, "heading_true", None)
                hdg_t = float(raw_hdg_t if raw_hdg_t is not None else 0.0)
                raw_trk_t = getattr(state, "track_true", None)
                trk_t = float(raw_trk_t if raw_trk_t is not None else hdg_t)
                drift = _heading_error(hdg_t, trk_t)
                lat_undamped = ((bank_want - bank_now) * 140.0
                                + _clamp(drift * 80.0, -1000.0, 1000.0))
                lat_base += int(_clamp(lat_undamped, -2500.0, 2500.0))
                lat += int(_clamp(lat_undamped - bank_rate * 35.0,
                                  -2500.0, 2500.0))
            elif airborne and (self.state.stage in (
                    "hover", "approach", "landing", "taxi")
                    or (self.state.stage == "departure" and ias < 30.0)):
                # Precision flight keeps its own lateral loop even when a
                # capture transient has already bought fifteen knots. The
                # generic moderate-speed branch below has no bank-position
                # term at all; choosing it merely because the divergence is
                # fast abandons the roll capture exactly when it is needed.
                gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
                track = getattr(state, "track_true", None)
                if track is not None and gs >= 1.0:
                    sideways = gs * math.sin(math.radians(float(track) - hdg))
                else:
                    sideways = 0.0
                sideways -= getattr(self, "_side_want_kt", 0.0)
                hang_bank = _clamp(float(getattr(self, "_hang_bank", 0.0) or 0.0),
                                   -8.0, 8.0)
                desired_bank = _clamp(
                    hang_bank - sideways * 1.8, -15.0, 15.0)
                anti_torque = _clamp(
                    float(getattr(self, "_yaw_trim_err", 0.0) or 0.0)
                    / 50.0 * PEDAL_MAX,
                    -PEDAL_MAX * 0.8, PEDAL_MAX * 0.8)
                lat += int(_clamp(
                    anti_torque * 0.15
                    + (desired_bank - bank_now) * 60.0
                    - self._out_rate(bank_rate, 50.0),
                    -4000.0, 4000.0))
                sim_fast = getattr(self.owner, "sim", None)
                if self._fast_values_live():
                    # Lateral half of the same servo handoff: the slow law
                    # names the bank it wants, the fast loop holds it.
                    self._ensure_fast_loop()
                    with self._io_lock():
                        self._fast_des_bank = desired_bank
                        self._fast_bias_lat = lat - int(_clamp(
                            anti_torque * 0.15
                            + (desired_bank - bank_now) * 60.0
                            - self._out_rate(bank_rate, 50.0),
                            -4000.0, 4000.0)) + int(anti_torque * 0.15)
                        self._fast_att_lat = True
                        self._fast_until = now_att + 0.8
                        self._fast_active = True
                    lateral_fast = True
            elif airborne and ias >= 15.0:
                raw_hdg_t = getattr(state, "heading_true", None)
                hdg_t = float(raw_hdg_t if raw_hdg_t is not None else 0.0)
                raw_trk_t = getattr(state, "track_true", None)
                trk_t = float(raw_trk_t if raw_trk_t is not None else hdg_t)
                drift = _heading_error(hdg_t, trk_t)
                lat_base += int(_clamp(drift * 150.0, -2000.0, 2000.0))
                lat += int(_clamp(drift * 150.0 - bank_rate * 30.0, -2000.0, 2000.0))
            lat_demand = int(_clamp(lat, -axis_max, axis_max))
            self._axis_lat_dbg = lat_demand
            if not lateral_fast:
                sim_npl = getattr(self.owner, "sim", None)
                if airborne and self._fast_values_live():
                    self._ensure_fast_loop()
                    with self._io_lock():
                        self._fast_att_lat = False
                        self._fast_bias_lat = float(
                            int(_clamp(lat_base, -axis_max, axis_max)))
                        self._fast_until = now_att + 0.8
                        self._fast_active = True
                    lateral_fast = True
            if not lateral_fast:
                self._send(CYCLIC_LAT_SET, lat_demand)

            # -- pedals: heading (+ right yaw) + collective torque feedforward ----
            if want_hdg is not None:
                if (self.state.stage == "hover"
                        or (self.state.stage == "departure" and ias < 30.0)) \
                        and getattr(self, "_deck_hdg", None) is not None:
                    # A liftoff is a heading hold, not a turn toward the
                    # destination: the live S76's proportional pursuit let
                    # the torque swing become the shortest-way-round chase.
                    want_hdg = float(self._deck_hdg)
                err = heading_error_deg(want_hdg, hdg)
                err, self._turn_commit = committed_error(
                    err, getattr(self, "_turn_commit", 0))
                gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
                ff_pedal = 0.0
                if airborne and self.state.stage in (
                        "departure", "climb", "cruise", "descent", "approach") \
                        and ias >= 30.0:
                    # Anti-torque is not a hover-only requirement. Collective
                    # torque is present for the whole flight; without the same
                    # collective-to-pedal feedforward in forward flight, a
                    # full pedal deflection is mostly spent just holding the
                    # nose and even a modest course correction takes minutes.
                    ff_pedal = _torque_feedforward_axis(
                        self, state, float(coll or 0.0))
                precision_stage = self.state.stage in ("hover", "landing", "taxi") \
                    or (self.state.stage == "approach" and ias < 30.0) \
                    or (self.state.stage == "departure" and ias < 30.0)
                if airborne and precision_stage:
                    # The capture's learned anti-torque trim remains the
                    # steady pedal the rotor needs after the capture ends.
                    # Dropping it at the hover handoff made the post-liftoff
                    # R22 yaw through sixty degrees in five seconds even
                    # though the capture itself had just found the trim.
                    capture_ff = _clamp(
                        float(getattr(self, "_yaw_trim_err", 0.0) or 0.0)
                        / 50.0 * PEDAL_MAX,
                        -PEDAL_MAX * 0.8, PEDAL_MAX * 0.8)
                    torque_ff = _torque_feedforward_axis(
                        self, state, float(coll or 0.0))
                    forward_weight = _clamp((ias - 15.0) / 15.0, 0.0, 1.0)
                    ff_pedal = (capture_ff * (1.0 - forward_weight)
                                + torque_ff * forward_weight)
                    last_yaw_hdg = getattr(self, "_air_yaw_hdg", None)
                    last_yaw_at = float(getattr(self, "_air_yaw_at", 0.0) or 0.0)
                    yaw_rate = 0.0
                    if last_yaw_hdg is not None and now_att > last_yaw_at:
                        raw_rate = heading_error_deg(hdg, float(last_yaw_hdg)) \
                            / max(0.05, now_att - last_yaw_at)
                        yaw_rate = 0.65 * float(getattr(self, "_air_yaw_rate", 0.0) or 0.0) \
                            + 0.35 * _clamp(raw_rate, -120.0, 120.0)
                    self._air_yaw_hdg = hdg
                    self._air_yaw_at = now_att
                    self._air_yaw_rate = yaw_rate
                    # Precision flight is a rate-command heading hold. The
                    # old proportional-only law only saturated after angular
                    # momentum existed, then fell through the wrap to zero
                    # while the live S76 continued round the circle.
                    want_rate = _clamp(err * 0.8, -20.0, 20.0)
                    demand_base = int(_clamp(
                        want_rate / 20.0 * PEDAL_MAX * 0.35 + ff_pedal,
                        -pedal_max, pedal_max))
                    demand = int(_clamp((want_rate - yaw_rate) / 20.0
                                        * PEDAL_MAX * 0.35 + ff_pedal,
                                        -pedal_max, pedal_max))
                else:
                    auth_scale = _clamp(PEDAL_AUTH_NOMINAL
                                        / _pedal_authority_at(self, gs), 0.5, 2.0)
                    if self._use_pids:
                        try:
                            pid_out = self._pid("pedals").update(
                                err, measurement=hdg, learn=False)
                        except TypeError:
                            pid_out = self._pid("pedals").update(
                                err, measurement=hdg)
                        demand = int(_clamp(pid_out + ff_pedal,
                                            -pedal_max, pedal_max))
                    else:
                        forward_bank_turn = airborne and ias >= 25.0 \
                            and self.state.stage in (
                                "departure", "climb", "cruise", "descent", "approach")
                        pedal_heading_gain = 0.0 if forward_bank_turn else PEDAL_DEG_PER_AXIS
                        demand = int(_clamp(
                            pedal_heading_gain * err + ff_pedal, -pedal_max, pedal_max))
                    demand = int(_clamp(demand * auth_scale, -pedal_max, pedal_max))
                    demand_base = demand
                if not airborne and self.state.stage in ("hover", "departure"):
                    # Skids in contact: no pedal input meters heading
                    # against friction, so a heading-error demand built
                    # while the skids are stuck is pure windup -- the
                    # instant the machine lightens it breaks free and the
                    # stored pedal whips it round (the live R22 spun
                    # through 100 deg/s on the pad without ever flying).
                    # A pilot holds the pedals steady on the deck; the
                    # heading is squared away once airborne. The rate
                    # damper below still answers real rotation.
                    demand = int(_clamp(
                        float(getattr(self, "_yaw_trim_err", 0.0) or 0.0)
                        / 50.0 * PEDAL_MAX, -pedal_max, pedal_max))
                    demand_base = demand
                if tail_margin < 1.0:
                    margin_scale = 0.65 + 0.35 * tail_margin
                    demand = int(_clamp(
                        demand * margin_scale, -pedal_max, pedal_max))
                    demand_base = int(_clamp(
                        demand_base * margin_scale, -pedal_max, pedal_max))
                _pedal_check(self, demand, hdg, gs)
                pedal = demand * _pedal_dir(self)
                pedal_base = demand_base * _pedal_dir(self)
                measured_yaw = float(getattr(state, "yaw_rate_degs", 0.0) or 0.0)
                if (self.state.stage in ("hover", "approach", "landing", "taxi")
                        or (self.state.stage == "departure" and ias < 30.0)) \
                        and abs(measured_yaw) > 3.0:
                    # Rate damping is a safety inner loop even when a skid
                    # touch or capture-window edge changes the outer mode:
                    # the live S76 released the pedals while still spinning
                    # at more than 100 deg/s. Never do that.
                    rate_pedal = int(_clamp(
                        -measured_yaw / DECK_PEDAL_AUTHORITY
                        * PEDAL_MAX * 0.6 * _pedal_dir(self),
                        -PEDAL_MAX, PEDAL_MAX))
                    if (rate_pedal < 0) == (pedal < 0) or abs(rate_pedal) > abs(pedal):
                        pedal = rate_pedal if abs(rate_pedal) > abs(pedal) else pedal
                self._axis_pedal_dbg = pedal
                sim_pw = getattr(self.owner, "sim", None)
                if airborne and self._fast_values_live():
                    # Publish the undamped base command so the 12 Hz loop
                    # owns yaw-rate damping without double-counting it.
                    self._ensure_fast_loop()
                    with self._io_lock():
                        self._fast_pedal_base = float(pedal_base)
                        self._fast_pedal_live = True
                        self._fast_until = now_att + 0.8
                        self._fast_active = True
                else:
                    self._send_tail_rotor(pedal)
                if not airborne and self._is_wheeled():
                    self._send(STEERING_SET, int(pedal * _nws_fade(gs)))
                else:
                    self._send(STEERING_SET, 0)

        now_axis_log = time.monotonic()
        if now_axis_log - float(getattr(self, "_axis_diag_at", 0.0) or 0.0) >= 0.5:
            self._axis_diag_at = now_axis_log
            log.info(
                "fly axes: stage %s long %s lat %s pedal %s ias %.1f/%.1f "
                "pitch %.1f bank %.1f hdg %.1f yr %.1f afcs %s airborne %s",
                self.state.stage,
                getattr(self, "_axis_long_dbg", None),
                getattr(self, "_axis_lat_dbg", None),
                getattr(self, "_axis_pedal_dbg", None),
                ias, float(ias_target or -1.0), pitch_now, bank_now,
                hdg, float(getattr(state, "yaw_rate_degs", 0.0) or 0.0),
                afcs_owning, airborne)

        # -- throttle ---------------------------------------------------------
        if throttle is not None:
            used_throttle = throttle
            top_ceiling = float(getattr(self._limits, "top_max_ias_kt", 0.0)
                                or 0.0)
            if top_ceiling > 0.0 and self.state.stage in (
                    "hover", "departure", "climb") \
                    and throttle > THROTTLE_CRUISE and ias >= top_ceiling:
                # Takeoff power cannot be held past the published IAS
                # ceiling: fall back to max-continuous metering.
                used_throttle = THROTTLE_CRUISE
            self._throttle(self._governed_throttle(state, used_throttle, coll))

        # -- envelope -----------------------------------------------------------
        self._protect(state, vs, ias, agl)
        self.state.last_agl_ft = agl
        self.state.last_ias_kt = ias
        self._last_air_vs_fpm = vs

    def _govern_deck_throttle(self, state) -> None:
        """Hold Nr with the software governor while the rotor turns on deck.

        X-Plane's throttle override bypasses the model's turbine governor:
        a latched full-throttle use value with flat collective ran the live
        S76's free turbine to 189% Nr. That overspeed torque, not pedal
        sign or authority, was what spun the airframe. Until the collective
        is loaded, the throttle itself is the governor.
        """
        rpm = _rotor_rpm(state)
        if not getattr(state, "on_ground", True) \
                or not (_engines_turning(state)
                        or (rpm is not None and rpm > 1.0)):
            return
        collective = float(getattr(self, "_collective_last_pct", 5.0) or 5.0)
        # Scheduled feedforward: power must arrive with blade pitch, not
        # only after Nr has already drooped. Between flat pitch and the
        # hover figure, blend the deck base toward the hover base; the
        # feedback governor still trims around that schedule.
        load = _clamp((collective - 5.0) / 50.0, 0.0, 1.0)
        base = int(THROTTLE_DECK + (THROTTLE_HOVER - THROTTLE_DECK) * load)
        self._throttle(self._governed_throttle(state, base, collective))

    def _collective(self, pct: float, *, update_reference: bool = True) -> bool:
        pct = _clamp(float(pct), 0.0, 100.0)
        self._collective_last_pct = pct
        # Direct collective writers also update the fast servo's reference:
        # a stale cached value must never survive a mode change and be
        # restored by the next inner-loop tick. The fast servo itself is the
        # exception -- its rate-damped output is a correction around that
        # reference, not a new reference; writing it back made every zoom
        # permanently ratchet the lever downward.
        if update_reference:
            self._fast_coll = pct
        state = self._last_state
        xplane = self._source_xplane(state)
        sent = send_collective(self._send, pct, xplane=xplane)
        if not sent:
            log.debug("collective %.1f%% not accepted by any event", pct)
        return sent

    def _direct_longitudinal(self, axis: float) -> None:
        axis = int(_clamp(float(axis), -AXIS_MAX, AXIS_MAX))
        self._fast_trim_long = float(axis)
        self._fast_protect_long = None
        self._send(CYCLIC_LONG_SET, axis * _cyclic_dir(self))

    def _direct_lateral(self, axis: float) -> None:
        axis = int(_clamp(float(axis), -AXIS_MAX, AXIS_MAX))
        self._fast_bias_lat = float(axis)
        self._send(CYCLIC_LAT_SET, axis)

    def _direct_pedal(self, pedal: float, *, immediate: bool = False) -> None:
        pedal = int(_clamp(float(pedal), -AXIS_MAX, AXIS_MAX))
        self._fast_pedal_base = float(pedal)
        self._send_tail_rotor(pedal, immediate=immediate)

    def _oge_coll_margin_pct(self) -> float:
        hover = float(getattr(self._profile, "hover_coll_pct", 0.0) or 0.0)
        if hover <= 0.0:
            hover = float(getattr(self.state, "coll_trim", COLL_TRIM_PCT)
                          or COLL_TRIM_PCT)
        return _clamp(hover * OGE_TRIM_MARGIN_FRAC, 2.0, 8.0)

    def _collective_trim_for_height(self, state, agl: float,
                                    ias: float = 0.0) -> float:
        """Scheduled IGE/OGE/translational-lift collective trim baseline.

        The learned ``coll_trim`` is the in-ground-effect hover lever. Once
        the machine climbs out of the cushion it needs the type's OGE power
        margin; translational lift recovers part of that penalty above the
        transition speed. The schedule is continuous at the hover height
        (zero offset in ground effect) and rises as the aircraft leaves it,
        so departure does not have to rely on the altitude loop to discover
        the missing power after the skids are already high.
        """
        ige = float(getattr(self.state, "coll_trim", COLL_TRIM_PCT)
                    or COLL_TRIM_PCT)
        oge_stored = float(getattr(self.state, "coll_trim_oge", 0.0) or 0.0)
        oge = oge_stored if oge_stored > 0.0 \
            else ige + self._oge_coll_margin_pct()
        top = max(IGE_FADE_AGL_FT, HOVER_AGL_FT + 5.0)
        height_frac = _clamp(
            (top - agl) / max(1.0, top - HOVER_AGL_FT), 0.0, 1.0)
        trans_kt = max(10.0, float(
            getattr(self._profile, "transition_kt", TRANSITION_KT)
            or TRANSITION_KT))
        trans_frac = _clamp((ias - 10.0) / max(1.0, trans_kt - 10.0),
                            0.0, 1.0)
        exposed = _clamp(1.0 - height_frac, 0.0, 1.0) \
            * (1.0 - 0.35 * trans_frac)
        return ige + (oge - ige) * exposed

    def _rotor_governor(self):
        """The power-on rotor-speed governor for this type, lazily built."""
        if self._governor is None:
            from .rotor import RotorSpeedGovernor
            nr_min = self._limits.nr_min_pct or 95.0
            nr_max = self._limits.nr_max_pct or 104.0
            target = (nr_min + nr_max) / 2.0
            self._governor = RotorSpeedGovernor(
                target_pct=target, min_pct=nr_min, max_pct=nr_max,
                deadband_pct=max(0.3, (nr_max - nr_min) * 0.08),
                # Corrected Nr is a slow rotor measurement, not the free
                # turbine. The first live gains treated a few per cent of
                # droop as a near-full-throttle emergency; torque reached
                # five times the flat-pitch figure before the skids unloaded,
                # beyond any tail rotor. Keep the correction bounded in the
                # band where a real governor is progressive.
                proportional=0.018, trim_rate=0.004,
                feedforward=0.020, max_corr=0.30,
                correction_rate=0.08)
        return self._governor

    def _is_turbine(self, state) -> bool:
        """Turbine or piston: the engine type where the sim publishes it,
        the type's own profile where it does not. A helicopter with no
        evidence either way is treated as a turbine -- the machine the
        throttle bypass was built for -- because the piston's failure is
        the louder one."""
        raw = getattr(state, "engine_type", None)
        try:
            engine_type = int(raw) if raw is not None else -1
        except (TypeError, ValueError):
            engine_type = -1
        if engine_type >= 0:
            return engine_type != SIM_PISTON
        return True

    def _governed_throttle(self, state, base_axis: int,
                           collective_pct: float) -> int:
        """The stage's throttle demand with bounded rotor-speed correction.

        The deterministic phase still owns the base demand. The governor only
        trims it when rotor RPM is reported outside a narrow deadband, and a
        persistent excursion is surfaced as an explicit underspeed/overspeed
        fault. In autorotation and shutdown the rotor is deliberately not
        governed by throttle.
        """
        if self.state.stage in ("autorotate", "shutdown", "done"):
            return base_axis
        if isinstance(getattr(self.owner, "sim", None), XPlaneSource) \
                and self._is_turbine(state):
            # X-Plane's turbine helicopters already have a rotor governor
            # behind the condition lever. The live S76 held 99-100% Nr
            # through a full collective ramp only after Meridian stopped
            # overriding that path; command flight throttle and let the
            # model meter fuel. A piston helicopter has no such machine:
            # the R22's correlator is a linkage, not a governor, and full
            # throttle into it is the over-speed then bog the live
            # airframe oscillated through -- the software governor below
            # is what a piston rotor gets instead.
            return AXIS_MAX
        rpm = _rotor_rpm(state)
        if rpm is None or rpm <= 1.0:
            return base_axis
        now = time.monotonic()
        previous = getattr(self, "_governor_at", 0.0)
        dt = 0.25 if not previous else max(0.0, min(1.0, now - previous))
        self._governor_at = now
        governor = self._rotor_governor()
        out = governor.update(base_axis / AXIS_MAX, rpm, dt,
                              collective_pct=collective_pct)
        if out.fault != self._governor_fault:
            self._governor_fault = out.fault
            if out.fault:
                self._emit("warning",
                           f"Rotor {out.fault} ({rpm:.0f}%): "
                           "governor correcting the throttle",
                           "autonomous.rotorcraft.governor_fault")
            else:
                log.info("rotor governor fault cleared at %.1f%%", rpm)
        return int(out.throttle * AXIS_MAX)

    def _throttle(self, value: int) -> None:
        """The helicopter throttle events, best effort: the axis where the
        model has it, the named events where it does not. The axis is
        signed -- a unipolar value leaves the lowest throttle at half."""
        value = int(_clamp(value, 0, AXIS_MAX))
        now = time.monotonic()
        last = getattr(self, "_throttle_last", None)
        last_at = float(getattr(self, "_throttle_at", 0.0) or 0.0)
        if last is not None and value > last:
            # Metered fuel is not a lever slam: torque follows it almost
            # immediately, while the rotor and the governor lag by seconds.
            # Opening may therefore slew; closing stays immediate so an
            # overspeed correction is never delayed.
            dt = max(0.0, now - last_at)
            value = min(value, int(last + AXIS_MAX * 0.20 * dt))
        self._throttle_last = value
        self._throttle_at = now
        axis = int(-16383.0
                   + value / AXIS_MAX * 32766.0)
        if not self._send(HELI_THROTTLE_SET, axis):
            self._send(THROTTLE_ALL_SET, value)
        if value >= AXIS_MAX * 0.995:
            self._send(THROTTLE_ALL_FULL, 0)

    def _rating_is_takeoff(self, state) -> bool:
        """Whether the legally active power rating is takeoff, not continuous."""
        check = getattr(self.owner, "_takeoff_rating_active", None)
        if callable(check):
            try:
                return bool(check(state))
            except Exception:
                pass
        return self.state.stage in ("hover", "departure")

    def _torque_reading(self, state) -> float | None:
        """Published torque per cent when finite and physically plausible."""
        if "eng_torque_pct" in _unavailable(state):
            return None
        raw = getattr(state, "eng_torque_pct", None)
        if raw is None:
            return None
        try:
            torque = float(raw)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(torque) or torque <= 0.0 or torque > 200.0:
            return None
        return torque

    def _wind_components(self, state, heading: float | None = None
                         ) -> tuple[float, float, float, float]:
        """(speed, headwind, crosswind, tailwind) in knots on a heading."""
        unavailable = _unavailable(state)
        if "ambient_wind_velocity" in unavailable \
                or "ambient_wind_direction" in unavailable:
            return 0.0, 0.0, 0.0, 0.0
        try:
            speed = float(getattr(state, "ambient_wind_velocity", 0.0) or 0.0)
            direction = float(
                getattr(state, "ambient_wind_direction", 0.0) or 0.0) % 360.0
            if heading is None:
                heading = float(getattr(state, "heading_true", 0.0) or 0.0)
            heading = float(heading) % 360.0
        except (TypeError, ValueError):
            return 0.0, 0.0, 0.0, 0.0
        if not math.isfinite(speed) or not math.isfinite(direction) \
                or speed <= 0.0:
            return 0.0, 0.0, 0.0, 0.0
        off = math.radians((direction - heading) % 360.0)
        head = speed * math.cos(off)
        cross = abs(speed * math.sin(off))
        return speed, max(0.0, head), cross, max(0.0, -head)

    def _profile_wind_limits(self) -> tuple[float, float, float]:
        """(crosswind, tailwind, total) limits for this rotorcraft."""
        prof = self._profile
        cross = float(getattr(prof, "max_crosswind_kt", 16.0) or 16.0)
        tail = float(getattr(prof, "max_tailwind_kt", 9.0) or 9.0)
        total = float(getattr(prof, "max_wind_kt", 35.0) or 35.0)
        imm = getattr(getattr(self.owner, "config", None), "immersion", None)
        if imm is not None:
            for attr, key in (
                ("autonomous_heli_crosswind_kt", "cross"),
                ("autonomous_heli_tailwind_kt", "tail"),
                ("autonomous_heli_max_wind_kt", "total"),
            ):
                raw = getattr(imm, attr, None)
                try:
                    val = float(raw) if raw is not None else 0.0
                except (TypeError, ValueError):
                    val = 0.0
                if math.isfinite(val) and val > 0.0:
                    if key == "cross":
                        cross = val
                    elif key == "tail":
                        tail = val
                    else:
                        total = val
        return cross, tail, total

    def _check_wind_limits(self, state, context: str, *,
                           heading: float | None = None,
                           warn: bool = True) -> bool:
        """Check total/crosswind/tailwind limits and warn once per context."""
        speed, _head, cross, tail = self._wind_components(state, heading)
        xlim, tlim, total_lim = self._profile_wind_limits()
        ok = (speed <= total_lim + 1e-6 and cross <= xlim + 1e-6
              and tail <= tlim + 1e-6)
        warned = getattr(self, "_wind_warned", None)
        if warned is None:
            warned = self._wind_warned = {}
        if ok:
            warned.pop(context, None)
            return True
        if warn and context not in warned:
            warned[context] = True
            reasons = []
            if speed > total_lim:
                reasons.append(f"wind {speed:.0f} kt > {total_lim:.0f} kt total")
            if cross > xlim:
                reasons.append(f"crosswind {cross:.0f} kt > {xlim:.0f} kt")
            if tail > tlim:
                reasons.append(f"tailwind {tail:.0f} kt > {tlim:.0f} kt")
            self._emit(
                "warning",
                f"Wind beyond rotorcraft limits during {context}: "
                + "; ".join(reasons),
                "autonomous.rotorcraft.wind_limit")
        return False

    def _update_landing_wind_heading(self, state) -> None:
        """Keep the landing heading pointed into wind, re-tracking shifts."""
        speed, _head, _cross, _tail = self._wind_components(state)
        if speed >= 3.0:
            try:
                wind_dir = float(
                    getattr(state, "ambient_wind_direction", 0.0) or 0.0
                ) % 360.0
            except (TypeError, ValueError):
                return
            if not math.isfinite(wind_dir):
                return
            previous = getattr(self, "_land_hdg", None)
            shifted = (previous is None
                       or abs(_heading_error(wind_dir, float(previous)))
                       >= LANDING_WIND_SHIFT_DEG
                       or abs(speed - float(getattr(
                           self, "_land_wind_speed", 0.0) or 0.0))
                       >= LANDING_WIND_SHIFT_KT)
            if shifted:
                self._land_hdg = wind_dir
                self._land_wind_dir = wind_dir
                self._land_wind_speed = speed
                if previous is not None \
                        and abs(_heading_error(wind_dir, float(previous))) \
                        >= LANDING_WIND_SHIFT_DEG:
                    self._emit(
                        "info",
                        f"Wind shifted to {wind_dir:.0f} at {speed:.0f} kt: "
                        "re-aligning the landing into wind",
                        "autonomous.rotorcraft.wind_shift")
        elif getattr(self, "_land_hdg", None) is None:
            self._land_hdg = float(
                getattr(state, "heading_true", 0.0) or 0.0) % 360.0

    def _tail_rotor_margin_factors(self, state) -> tuple[float, str]:
        """Remaining anti-torque authority margin 0..1 and its limiting cause."""
        margin = 1.0
        reasons: list[str] = []
        takeoff = self._rating_is_takeoff(state)
        lim = self._limits
        tq_red = ((getattr(lim, "tq_takeoff_pct", 0.0)
                   if takeoff else getattr(lim, "tq_cont_pct", 0.0))
                  or getattr(lim, "tq_cont_pct", 0.0)
                  or getattr(lim, "tq_takeoff_pct", 0.0))
        torque = self._torque_reading(state)
        if torque is not None and tq_red:
            ratio = torque / float(tq_red)
            if ratio > 0.85:
                margin *= _clamp(1.0 - (ratio - 0.85) * 2.0, 0.55, 1.0)
                reasons.append("high torque")
        rpm = _rotor_rpm(state)
        if rpm is not None and rpm > 1.0:
            nr_min = float(getattr(lim, "nr_min_pct", 0.0) or 90.0)
            if rpm < nr_min:
                # Inside the published power-on green band Nr is normal, not
                # a degraded tail-rotor margin. Scaling down merely for being
                # below min+2 is harmless on wide-band twins but brands the
                # R22's correct 101-102% governing band as "low Nr" and caps
                # the collective at hover pitch forever. Degrade authority
                # only once the rotor is actually below the published floor.
                margin *= _clamp((rpm - (nr_min - 6.0)) / 6.0, 0.45, 1.0)
                reasons.append("low Nr")
        try:
            pa = float(getattr(state, "pressure_altitude_ft", 0.0)
                       or getattr(state, "altitude_ft", 0.0) or 0.0)
            oat = float(getattr(state, "ambient_temperature_c", 15.0)
                        if getattr(state, "ambient_temperature_c", None)
                        is not None else 15.0)
            da = pa + 120.0 * (oat - 15.0)
        except (TypeError, ValueError):
            da = 0.0
        if math.isfinite(da) and da > 6000.0:
            margin *= _clamp(1.0 - (da - 6000.0) / 12000.0, 0.65, 1.0)
            reasons.append("high density altitude")
        _speed, _head, cross, _tail = self._wind_components(state)
        if cross > 15.0:
            margin *= _clamp(1.0 - (cross - 15.0) / 40.0, 0.60, 1.0)
            reasons.append("crosswind")
        return _clamp(margin, 0.0, 1.0), ", ".join(reasons)

    def _tail_rotor_margin(self, state) -> float:
        return self._tail_rotor_margin_factors(state)[0]

    def _in_hv_avoid(self, agl: float, ias: float) -> bool:
        """Whether this height/speed sits inside the H-V dead-man's curve."""
        if agl <= HOVER_AGL_FT + 5.0:
            return False
        safe = self._departure_safe_agl_ft()
        if agl >= safe:
            return False
        trans = max(20.0, float(
            getattr(self._profile, "transition_kt", TRANSITION_KT)
            or TRANSITION_KT))
        return ias < max(25.0, 0.75 * trans)

    def _hv_dwell_exceeded(self, state, agl: float, ias: float,
                           *, limit: float = HV_DWELL_LIMIT_S) -> bool:
        """True once low-speed/low-height H-V exposure has persisted."""
        now = time.monotonic()
        stage = self.state.stage
        airborne = not bool(getattr(state, "on_ground", True))
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        descending_final = stage in ("approach", "landing") and vs < -50.0
        if airborne and self._in_hv_avoid(agl, ias) and not descending_final:
            if getattr(self, "_hv_dwell_stage", "") != stage \
                    or not getattr(self, "_hv_dwell_since", 0.0):
                self._hv_dwell_stage = stage
                self._hv_dwell_since = now
            return now - float(getattr(self, "_hv_dwell_since", now)) >= limit
        self._hv_dwell_stage = stage
        self._hv_dwell_since = 0.0
        return False

    def _vrs_condition(self, state, ias: float, vs: float, agl: float,
                       lever: float, stage: str) -> bool:
        """Low-speed, high-power, steep-sink vortex-ring-state condition."""
        if stage in ("autorotate", "shutdown", "done", "preflight",
                     "clearance", "start", "taxi"):
            return False
        if getattr(state, "on_ground", True) or agl < VRS_MIN_AGL_FT:
            return False
        trans = max(20.0, float(
            getattr(self._profile, "transition_kt", TRANSITION_KT)
            or TRANSITION_KT))
        speed_limit = max(15.0, min(VRS_SPEED_KT, 0.55 * trans))
        if ias > speed_limit:
            return False
        sink_limit = max(VRS_SINK_FPM,
                         0.45 * float(self._profile.max_vs_fpm or 1200.0))
        if vs > -sink_limit:
            return False
        hover = float(getattr(self._profile, "hover_coll_pct", 0.0)
                      or self.state.coll_trim or COLL_TRIM_PCT)
        return lever >= max(25.0, 0.75 * hover)

    def _missed_approach(self, state, agl: float, ias: float,
                         reason: str) -> None:
        """Climb away from a low/slow or fast/low arrival and accelerate."""
        self._spot_nearest_nm = 99.0
        self._spot_best_m = 1e9
        self._land_hdg = None
        self._final_hdg = None
        self._approach_speed_cap = None
        target_agl = max(agl + 120.0, self._departure_safe_agl_ft())
        ias_target = max(float(self._profile.ias_approach_kt),
                         float(self._profile.transition_kt) * 0.8)
        vs_target = max(300.0, float(self._profile.climb_vs_fpm) * 0.75)
        self._fly(state, agl_target=target_agl, ias_target=ias_target,
                  vs_target=vs_target, throttle=THROTTLE_CLIMB)
        now = time.monotonic()
        if now - float(getattr(self, "_go_around_said_at", 0.0) or 0.0) >= 5.0:
            self._go_around_said_at = now
            self._emit(
                "warning",
                f"Missed approach / go-around ({reason}): climbing away "
                "to regain the profile",
                "autonomous.rotorcraft.go_around")
        if self.state.stage == "landing":
            self._goto("climb")

    def _protect_collective(self, pct: float) -> None:
        """Apply a protection collective and make it the fast loop's too."""
        pct = float(_clamp(pct, 0.0, 100.0))
        self._fast_coll = pct
        self._fast_protect_coll = pct
        self._collective(pct)

    def _protect_longitudinal(self, axis: float) -> None:
        """Apply a protection cyclic and keep the fast servo from undoing it."""
        axis = float(_clamp(axis, -CYCLIC_MAX, CYCLIC_MAX))
        self._fast_trim_long = axis
        self._fast_protect_long = axis
        self._send(CYCLIC_LONG_SET, int(axis) * _cyclic_dir(self))

    def _protect(self, state, vs: float, ias: float, agl: float) -> None:
        """The envelope: never more than the type's max VS either way,
        never above its max IAS, never a big collective at skid height --
        and never past the torque the engine is rated for, where the
        model reports it."""
        stage = self.state.stage
        if getattr(self, "_warn_stage", "") != stage:
            self._warn_stage = stage
            self._tq_warned = False
            self._nr_warned = ""
            self._vrs_warned = False
            self._tail_margin_warned = False
            self._wind_warned = {}
        autorotating = stage == "autorotate"
        on_ground = bool(getattr(state, "on_ground", True))
        # Ground operations keep their own flat-pitch/ramp schedule; the
        # flight envelope guards still run on deck where an overspeed,
        # overtorque or over-temperature is real, but vertical-speed
        # collective commands do not fight the deck crew.
        ground_ops = stage in _GROUND_OPS_STAGES
        in_flight = not on_ground and not ground_ops
        self._fast_protect_coll = None
        self._fast_protect_long = None
        coll_pos = _collective_position(state)
        lever_guess = max(float(getattr(self, "_collective_last_pct", 0.0) or 0.0),
                          float(coll_pos) if coll_pos is not None else 0.0)
        lim = self._limits
        coll_overrode = False
        if not autorotating and self._vrs_condition(
                state, ias, vs, agl, lever_guess, stage):
            coll_overrode = self._protect_vrs(state, lever_guess) or coll_overrode
        else:
            if vs > -VRS_SINK_FPM:
                self._vrs_warned = False
            if self._protect_vertical_speed(
                    state, vs, in_flight, autorotating):
                coll_overrode = True
        self._protect_airspeed(state, ias, stage, ground_ops, autorotating)
        if self._protect_torque(
                state, stage, on_ground, in_flight, lever_guess,
                autorotating, lim):
            coll_overrode = True
        if self._protect_tail_rotor_authority(
                state, stage, lever_guess, autorotating):
            coll_overrode = True
        if self._protect_rotor_speed(
                state, stage, lim, on_ground, lever_guess, autorotating):
            coll_overrode = True
        if self._protect_settled_landing(state, stage, agl, vs):
            coll_overrode = True
        if self._protect_engine_cap(state, stage, autorotating):
            coll_overrode = True
        if self._protect_g_load(state, stage, autorotating):
            coll_overrode = True
        if coll_overrode:
            for ch in ("collective", "collective_cruise"):
                pid = getattr(self, "_pids", {}).get(ch)
                if pid is not None:
                    pid.reset()
        self._protect_serial = getattr(self, "_tick_serial", 0)

    def _protect_vrs(self, state, lever_guess: float) -> bool:
        # VRS: pulling collective deepens the vortex. Reduce pitch and
        # fly forward out of the sink instead of the generic sink pull.
        current = max(lever_guess, self.state.coll_trim)
        target = max(5.0, min(self.state.coll_trim, current) - 12.0)
        self._protect_collective(target)
        self._protect_longitudinal(-CYCLIC_MAX * 0.6)
        if not getattr(self, "_vrs_warned", False):
            self._vrs_warned = True
            self._emit(
                "warning",
                "Vortex ring state: lowering collective and flying "
                "forward out of the sink",
                "autonomous.rotorcraft.vrs")
        self._vrs_since = time.monotonic()
        return True

    def _protect_vertical_speed(self, state, vs: float, in_flight: bool,
                                autorotating: bool) -> bool:
        if not in_flight:
            return False
        max_vs = self._profile.max_vs_fpm
        if vs > max_vs:
            self._protect_collective(max(0.0, self.state.coll_trim - 10.0))
            return True
        if vs < -max_vs and not autorotating:
            # A sink past the envelope is met with collective -- except in
            # the autorotation, where the steep descent is the design.
            self._protect_collective(min(100.0, self.state.coll_trim + 15.0))
            return True
        return False

    def _protect_airspeed(self, state, ias: float, stage: str,
                          ground_ops: bool, autorotating: bool) -> None:
        if ias > self._profile.max_ias_kt and not autorotating:
            # Aft cyclic, nose up: the speed comes off.
            self._protect_longitudinal(CYCLIC_MAX)
        top_ias = float(getattr(self._limits, "top_max_ias_kt", 0.0) or 0.0)
        if top_ias > 0.0 and not autorotating and not ground_ops \
                and stage in ("hover", "departure", "climb") \
                and ias > top_ias:
            # Takeoff-power airspeed ceiling: if it is reached at climb
            # power the speed still comes off (the caller also drops to
            # max-continuous throttle once the ceiling is passed).
            self._protect_longitudinal(CYCLIC_MAX)

    def _protect_torque(self, state, stage: str, on_ground: bool,
                        in_flight: bool, lever_guess: float,
                        autorotating: bool, lim) -> bool:
        torque = self._torque_reading(state)
        takeoff_rating = self._rating_is_takeoff(state)
        tq_takeoff = float(getattr(lim, "tq_takeoff_pct", 0.0) or 0.0)
        tq_cont = float(getattr(lim, "tq_cont_pct", 0.0) or 0.0)
        tq_red = (tq_takeoff if takeoff_rating and tq_takeoff > 0.0
                  else tq_cont) or tq_takeoff or tq_cont
        if torque is not None and tq_red > 0.0 and not autorotating \
                and stage not in ("shutdown", "done") \
                and tq_red * 0.97 <= torque <= tq_red * 1.80:
            # At red line the collective comes off, whatever else wants.
            # On deck the target eases from the lever actually raised,
            # never jumping up to the hover trim from flat pitch.
            if on_ground and not in_flight:
                torque_target = max(
                    0.0, min(self.state.coll_trim, lever_guess) - 8.0)
            else:
                torque_target = max(0.0, self.state.coll_trim - 8.0)
            self._protect_collective(torque_target)
            if not self._tq_warned:
                self._tq_warned = True
                self._emit("info",
                           f"Torque {torque:.0f}% at the limit "
                           f"({tq_red:.0f}%): easing the collective",
                           "autonomous.rotorcraft.torque")
            return True
        if torque is not None and tq_red > 0.0 and torque < tq_red * 0.90:
            self._tq_warned = False
        return False

    def _protect_tail_rotor_authority(self, state, stage: str,
                                      lever_guess: float,
                                      autorotating: bool) -> bool:
        # Tail-rotor / LTE authority margin: high torque, low Nr, high
        # density altitude or a large crosswind leave little anti-torque
        # reserve, so the collective and pedal authority are capped and
        # the condition is named.
        if autorotating or bool(getattr(state, "on_ground", True)) \
                or stage in _GROUND_OPS_STAGES:
            return False
        margin, why = self._tail_rotor_margin_factors(state)
        if margin < TAIL_ROTOR_MARGIN_WARN:
            if not getattr(self, "_tail_margin_warned", False):
                self._tail_margin_warned = True
                self._emit(
                    "warning",
                    f"Tail-rotor authority margin low "
                    f"({margin * 100.0:.0f}%"
                    + (f": {why}" if why else "") + ")",
                    "autonomous.rotorcraft.tail_rotor_margin")
            cap = max(5.0, min(100.0, self.state.coll_trim
                               * (0.65 + 0.35 * margin)))
            current = max(lever_guess,
                          float(getattr(self, "_collective_last_pct", 0.0)
                                or 0.0))
            if current > cap + 0.5:
                self._protect_collective(cap)
                return True
        elif margin >= TAIL_ROTOR_MARGIN_WARN:
            self._tail_margin_warned = False
        return False

    def _protect_rotor_speed(self, state, stage: str, lim,
                             on_ground: bool, lever_guess: float,
                             autorotating: bool) -> bool:
        rpm = _rotor_rpm(state)
        nr_min = float(getattr(lim, "nr_min_pct", 0.0) or 90.0)
        nr_max = float(getattr(lim, "nr_max_pct", 0.0) or 104.0)
        if rpm is None:
            rpm = 0.0
        # Droop relief is for a loaded rotor. Spooling on the deck below
        # flat pitch is not a droop to unload from; only once the lever
        # is off the flat-pitch stop (or the aircraft is airborne).
        loaded_rotor = (not on_ground) or lever_guess > 15.0
        if not autorotating and loaded_rotor and 40.0 < rpm < nr_min:
            # Down-collective is the right answer to a bogging rotor, but
            # a fixed twelve-point step for being a fraction below the
            # power-on floor is an envelope oscillation of its own: the
            # hover loop immediately asks for the pitch back, the droop
            # watch strips it again, and the aircraft porpoises into the
            # ground while the slower throttle governor never gets a clean
            # rotor to recover. Scale the unload to the deficit: a deep
            # droop still gets the full step, a marginal one only relief.
            deficit = nr_min - rpm
            relief = min(12.0, max(2.0, deficit * 3.0))
            self._protect_collective(max(0.0, self.state.coll_trim - relief))
            if self._nr_warned != "droop":
                self._nr_warned = "droop"
                self._emit("info",
                           f"Rotor droop ({rpm:.0f}% < {nr_min:.0f}%): "
                           "collective down to recover",
                           "autonomous.rotorcraft.droop")
            return True
        if not autorotating and rpm > nr_max:
            if not on_ground and loaded_rotor:
                # Airborne loaded rotor: adding pitch is the overspeed's
                # aerodynamic brake.
                self._protect_collective(
                    min(100.0, self.state.coll_trim + 10.0))
                if self._nr_warned != "overspeed":
                    self._nr_warned = "overspeed"
                    self._emit("info",
                               f"Rotor overspeed ({rpm:.0f}% > "
                               f"{nr_max:.0f}%): loading the rotor",
                               "autonomous.rotorcraft.overspeed")
                return True
            # Grounded / flat-pitch spool: never load a rotor on deck.
            # Reduce throttle/governor instead and warn.
            last = getattr(self, "_throttle_last", None)
            base = int(last) if last is not None else int(THROTTLE_DECK)
            down = int(max(0, base - AXIS_MAX * 0.25))
            if last is None or down < int(last):
                self._throttle(down)
            if self._nr_warned != "overspeed_ground":
                self._nr_warned = "overspeed_ground"
                self._emit(
                    "warning",
                    f"Rotor overspeed on deck ({rpm:.0f}% > "
                    f"{nr_max:.0f}%): reducing throttle",
                    "autonomous.rotorcraft.overspeed")
            return False
        if nr_min <= rpm <= nr_max:
            self._nr_warned = ""
        return False

    def _protect_settled_landing(self, state, stage: str, agl: float,
                                 vs: float) -> bool:
        if stage == "landing" and agl < 10.0 and abs(vs) < 40.0:
            now = time.monotonic()
            since = getattr(self, "_settled_at", None)
            if since is None:
                self._settled_at = now
            elif now - since > 4.0:
                self._protect_collective(min(self.state.coll_trim, 30.0))
                return True
        else:
            self._settled_at = None
        return False

    def _protect_engine_cap(self, state, stage: str,
                            autorotating: bool) -> bool:
        # Turbine temperature, gas-producer and crankshaft limits do not
        # have a lever of their own here: the collective is what asks the
        # engine for that power. When the shared engine watch has walked
        # the power ceiling down, this tick's collective demand is reduced
        # by the same fraction without ever raising an already-low lever.
        if autorotating or stage in ("shutdown", "done"):
            return False
        cap_for = getattr(self.owner, "_engine_limit_cap", None)
        if not callable(cap_for):
            return False
        try:
            rating_for = getattr(self.owner, "_takeoff_rating_active", None)
            takeoff = (bool(rating_for(state))
                       if callable(rating_for)
                       else stage in ("hover", "departure"))
            cap = float(cap_for(state, takeoff=takeoff))
        except Exception:
            cap = 1.0
        if 0.0 < cap < 1.0:
            demand = getattr(self, "_collective_demand_pct",
                             self.state.coll_trim)
            allowed = demand * cap
            if getattr(self, "_collective_last_pct", 0.0) > allowed:
                self._protect_collective(allowed)
                return True
        return False

    def _protect_g_load(self, state, stage: str,
                        autorotating: bool) -> bool:
        raw_g = getattr(state, "g_force", None)
        if raw_g is None:
            return False
        g = float(raw_g)
        if not getattr(self.owner, "_envelope_protection", True) \
                or autorotating \
                or bool(getattr(state, "on_ground", True)) \
                or "g_force" in getattr(state, "unavailable", ()):
            return False
        overrode = False
        if g > self._profile.pos_g * 0.85:
            self._protect_collective(max(0.0, self.state.coll_trim - 8.0))
            overrode = True
            if not getattr(self, "_g_warned", False):
                self._g_warned = True
                self._emit("info",
                           f"High rotor load ({g:.1f} G): easing the collective",
                           "autonomous.rotorcraft.g_limit")
        if g < self._profile.low_g:
            self._protect_longitudinal(CYCLIC_TRIM_HOVER + 2000.0)
            if not getattr(self, "_low_g_warned", False):
                self._low_g_warned = True
                self._emit("info",
                           f"Low G ({g:.1f}): gentle aft cyclic",
                           "autonomous.rotorcraft.low_g")
        if g < self._profile.pos_g * 0.7 \
                and g > self._profile.low_g + 0.1:
            self._g_warned = False
            self._low_g_warned = False
        return overrode

    def _apply_envelope_guard(self, state) -> None:
        """Run the envelope guard from a control path outside ``_fly``.

        Start, deck, ramp and weight-off capture write the lever directly
        rather than through ``_fly``; the torque, ITT/max-continuous cap,
        Nr and G limits still govern those phases, so every such path ends
        with this pass. Ground/idle exclusions live inside ``_protect``.
        """
        if state is None:
            return
        try:
            vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
            ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
            agl = self._height_agl(state)
            self._protect(state, vs, ias, agl)
            self.state.last_agl_ft = agl
            self.state.last_ias_kt = ias
        except Exception:
            log.debug("rotorcraft envelope guard failed", exc_info=True)

    def _lateral_trim_axis(self, state=None) -> int:
        """The model's own lateral cyclic trim as an axis value.

        ROTOR LATERAL TRIM PCT is the trim the model carries; 50 is
        centred, and the departure from it is the bias a wings-level
        hover needs. UNVERIFIED: the sign and the scale are the
        simulator's, and a wrong one shows as a slow roll, not a departure.
        """
        if state is None:
            state = self.get_state()
        trim = float(getattr(state, "rotor_lateral_trim_pct", 0.0)
                     or 0.0) if state is not None else 0.0
        # Only a value that could be a percent is trusted; anything else
        # is a unit the conversion did not expect.
        if not 0.0 < trim < 100.0:
            return 0
        return int(_clamp((trim - 50.0) * 163.84, -3000, 3000))

    def _height_agl(self, state) -> float:
        """Height for low-level rotorcraft control.

        X-Plane's y_agl is the aircraft origin above terrain. During the
        liftoff rotation it can read tens of feet while the skids are still
        in ground effect; the live S76 therefore entered the hover height
        loop and unloaded collective before it had actually climbed. The
        radio altimeter measures the airframe height the hover is flown on.
        Use it whenever it is plausibly in range, with y_agl as the high-
        altitude/fallback source.
        """
        y_agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        radio = float(getattr(state, "radio_altitude_ft", 0.0) or 0.0)
        if isinstance(getattr(self.owner, "sim", None), XPlaneSource) and (
                radio > 0.0 or y_agl < 100.0
                or bool(getattr(state, "on_ground", True))):
            if radio > 0.0:
                return min(y_agl, radio)
            # No radio altimeter is not a zero-height measurement. X-Plane
            # publishes zero forever on airframes without the sensor; treating
            # that as truth suppressed y_agl entirely, so the live R22 climbed
            # hundreds of feet while the liftoff logic still believed it was
            # on the deck and never entered the capture.
            return y_agl
        return y_agl

    # -- navigation ---------------------------------------------------------

    def _destination_point(self) -> tuple[float, float] | None:
        """The single destination coordinate used by distance, spot and nose."""
        lat = getattr(self.state, "dest_lat", None)
        lon = getattr(self.state, "dest_lon", None)
        if lat is not None and lon is not None:
            return float(lat), float(lon)
        dest = getattr(self.session, "destination", None)
        if dest is None:
            return None
        lat = getattr(dest, "helipad_lat", None)
        if lat is None:
            lat = getattr(dest, "lat", None)
        lon = getattr(dest, "helipad_lon", None)
        if lon is None:
            lon = getattr(dest, "lon", None)
        if lat is None or lon is None:
            return None
        return float(lat), float(lon)

    def _distance_nm(self, state) -> float | None:
        if not getattr(state, "has_position", False):
            return None
        point = self._destination_point()
        if point is None:
            return None
        return state.distance_to(point[0], point[1])

    def _spot_offset_m(self, state) -> tuple[float, float]:
        """How far the spot is ahead of the nose and to its right, in
        metres; nothing where there is no position to measure from."""
        dist = self._distance_nm(state)
        point = self._destination_point()
        if dist is None or point is None:
            return 0.0, 0.0
        rel = math.radians(
            state.bearing_to(point[0], point[1])
            - float(getattr(state, "heading_true", 0.0) or 0.0))
        return (dist * 1852.0 * math.cos(rel),
                dist * 1852.0 * math.sin(rel))

    @staticmethod
    def _forward_kt(state) -> float:
        """Speed over the ground along the nose, signed: the figure a
        hover is flown on, where the pitot reads nothing useful."""
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        track = getattr(state, "track_true", None)
        if track is None or gs < 1.0:
            return gs
        return gs * math.cos(math.radians(float(track) - hdg))

    def _weather_deviation_track(self, state) -> float | None:
        """The approved weather-deviation heading, degrees true, or None.

        The shared FO weather watch owns detection, the ATC request and the
        urgent decision. The rotorcraft machine owns the controls, so the
        clearance is flown here through the pedal loop rather than through
        the fixed-wing autopilot's heading bug.
        """
        session = self.session
        if session is None or not getattr(session, "weather_deviation_at", 0.0):
            return None
        owner = self.owner
        clear_weather = getattr(owner, "_clear_weather_deviation", None)
        if not getattr(owner, "_weather_reactions", True):
            if callable(clear_weather):
                clear_weather(session)
            return None
        if getattr(state, "on_ground", True) \
                or self.state.stage not in (
                    "departure", "climb", "cruise", "descent"):
            return None
        if getattr(session, "assigned_heading", None) is not None:
            if callable(clear_weather):
                clear_weather(session)
            self._emit("info",
                       "Weather deviation ended: ATC assigned a new heading",
                       "autonomous.weather.deviation_amended")
            return None

        elapsed = time.monotonic() - float(session.weather_deviation_at)
        scan_after = 60.0
        clear = True
        rejoin_valid = False
        if elapsed >= scan_after:
            scan = getattr(owner, "_weather_rejoin_clear", None)
            if callable(scan):
                try:
                    clear, rejoin_valid = scan(state, session)
                except Exception:
                    clear = False
            else:
                clear = False
        if elapsed >= scan_after and clear:
            rejoin = getattr(session, "weather_deviation_rejoin", "") or ""
            if rejoin and rejoin_valid:
                session.route_direct = rejoin
            if callable(clear_weather):
                clear_weather(session)
            say = getattr(owner, "_fo_say", None)
            if callable(say):
                say("clear_of_weather")
            self._emit("info",
                       "Clear of the weather deviation: resuming the route",
                       "autonomous.weather.deviation_complete")
            return None
        if elapsed >= scan_after and not clear:
            last = float(getattr(self, "_weather_reclearance_at", 0.0) or 0.0)
            say = getattr(owner, "_fo_say", None)
            if elapsed >= 300.0 and time.monotonic() - last >= 90.0 \
                    and callable(say) and say("weather_deviation"):
                self._weather_reclearance_at = time.monotonic()

        degrees = int(getattr(session, "weather_deviation_degrees", 0) or 30)
        side = (getattr(session, "weather_deviation_side", "") or "left").lower()
        sign = -1.0 if side.startswith("l") else 1.0
        raw_course = getattr(session, "weather_deviation_course", None)
        course = -1.0 if raw_course is None else float(raw_course)
        if course < 0.0:
            raw_trk = getattr(state, "track_true", None)
            if raw_trk is not None and "track_true" not in (
                    getattr(state, "unavailable", ()) or ()):
                course = float(raw_trk)
            else:
                course = float(getattr(state, "heading_true", 0.0) or 0.0)
        if elapsed >= scan_after and not clear:
            # Probe progressively smaller offsets back toward the rejoin leg
            # and fly the tightest one still clear, rather than hold a
            # parallel heading forever.
            try:
                from ..weather.enroute import scan_route
                route_scan = owner._weather_route_scan_course
                cells_for = owner._enroute_weather_cells
                rejoin_course, ahead_nm = route_scan(state, session)
                cells = cells_for(state)
                for fraction in (0.25, 0.5, 0.75, 1.0):
                    candidate = int(round(degrees * fraction))
                    probe = (rejoin_course + sign * candidate + 360.0) % 360.0
                    hits, _coverage = scan_route(
                        cells, state.latitude, state.longitude, probe,
                        getattr(state, "altitude_ft", 0.0),
                        ahead_nm=ahead_nm, width_nm=10.0)
                    if not hits:
                        degrees = candidate
                        course = rejoin_course
                        break
            except Exception:
                pass
        return (course + sign * degrees + 360.0) % 360.0

    def _desired_track(self, state) -> float:
        """Where to point in degrees true: landing spot, assigned heading, route, or dest."""
        if self.state.stage == "taxi" \
                and getattr(self, "_taxi_want_hdg", None) is not None:
            return float(self._taxi_want_hdg)
        if self.state.stage == "landing" \
                and getattr(self, "_land_hdg", None) is not None:
            return self._land_hdg
        if self.state.stage == "approach" \
                and getattr(self, "_final_hdg", None) is not None:
            # Short final is a stable approach course, not a pursuit of a
            # bearing that flips through 180 degrees as the helicopter
            # crosses the spot. Chasing that bearing is the powered orbit
            # the no-sim R22 otherwise flies around the pad.
            return float(self._final_hdg)
        owner_state0 = getattr(self.owner, "state", None)
        if owner_state0 is not None:
            raw_avoid = getattr(owner_state0, "avoid_heading", None)
            avoid = -1.0 if raw_avoid is None else float(raw_avoid)
            raw_avoid_until = getattr(owner_state0, "avoid_until", None)
            avoid_until = float(raw_avoid_until) if raw_avoid_until is not None else 0.0
            if avoid >= 0.0 and raw_avoid_until and time.monotonic() < avoid_until:
                return avoid
        assigned = getattr(self.session, "assigned_heading", None)
        if assigned is not None:
            if getattr(state, "has_position", False):
                from ..navdata.magvar import to_true, variation
                return to_true(float(assigned),
                               variation(state.latitude, state.longitude))
            return float(assigned)
        weather = getattr(self, "_weather_track", None)
        if weather is not None:
            return weather
        # Follow active route waypoints en-route before flying direct to destination.
        brain = getattr(self.owner, "brain", None)
        route = getattr(brain, "route", None) if brain is not None else None
        if route is not None and getattr(state, "has_position", False) \
                and self.state.stage in ("departure", "climb", "cruise", "descent"):
            waypoints = list(getattr(route, "fixes", None)
                             or getattr(route, "waypoints", None) or ())
            if waypoints:
                wp_idx = int(getattr(self, "_heli_wp_index", 0) or 0)
                if wp_idx < 0:
                    wp_idx = 0
                while wp_idx < len(waypoints):
                    wp = waypoints[wp_idx]
                    wlat = getattr(wp, "lat", None)
                    wlon = getattr(wp, "lon", None)
                    if wlat is None or wlon is None:
                        wp_idx += 1
                        continue
                    wlat_f, wlon_f = float(wlat), float(wlon)
                    if state.distance_to(wlat_f, wlon_f) <= 1.0:
                        wp_idx += 1
                        continue
                    self._heli_wp_index = wp_idx
                    return state.bearing_to(wlat_f, wlon_f) % 360.0
                self._heli_wp_index = wp_idx
        point = self._destination_point()
        if not getattr(state, "has_position", False) or point is None:
            return float(getattr(state, "heading_true", 0.0) or 0.0)
        return state.bearing_to(point[0], point[1]) % 360.0

    def _engage_xplane_hover_afcs(self) -> bool:
        """Whether to hand the capture to X-Plane's stock hover AFCS.

        The native mode is deliberately not used: even its first servos-on
        stage disturbs the collective/cyclic path at exactly the ten-foot
        capture, and repeated live S76 runs collapsed there before the mode
        had finished arming. Meridian's own attitude, drift, yaw and vertical
        loops are the hover autopilot here.
        """
        return False

    def _hold_hover(self, state) -> None:
        """Skids light on deck lift via trim; once airborne, hold check-hover closed-loop."""
        self._release_surface_brakes(state)
        height = self._height_agl(state)
        vs_now = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        # XP12's legacy UDP stream has no reliable per-wheel contact or
        # gear-force telemetry on the S76: both can report weight-on-wheels
        # for the whole liftoff. Height above the surface plus positive
        # rate is the physical weight-off evidence the capture needs.
        # The contact flag can flicker off merely as the skids unload or
        # the suspension rebounds; treating that alone as weight-off latches
        # the capture, abandons the lever ramp a moment later, and leaves the
        # hover vertical loop capped against the ground. Weight-off requires
        # physical height/climb evidence.
        # A gentle liftoff may never show the first foot of height before
        # the lever war decides it: the height-only threshold leaves a
        # limbo in which the hover loop -- asked for zero climb at ground
        # level -- fights the liftoff back onto the skids, the exact
        # porpoise the plant and the live R22 both fly. The contact flag
        # flickers, but a sustained absence of contact is not flicker:
        # debounce it and let it be the weight-off evidence it is.
        on_now = bool(getattr(state, "on_ground", True))
        # A momentary contact-flag flicker is not weight-off. The live R22
        # lost the flag at one inch while still sliding on a skid; treating
        # that as flight handed the lever to the capture exactly when the
        # deck skate rejection was supposed to lower it. Only physical
        # height/climb evidence may latch the capture.
        # Latch as soon as the machine is demonstrably going up, not after
        # a foot of height: the gentle R22 liftoff skates light-on-skids
        # for seconds below the old threshold while the deck ramp keeps
        # opening the lever, and every foot of the delay is overpower the
        # capture then has to buy back. Sustained positive rate with the
        # contact flag gone is physically unambiguous; the capture's own
        # commit logic exists for exactly the semi-contact regime it is
        # being handed, and the ramp's overshoot is the zoom every crash
        # trace shows in the first airborne seconds.
        # The skate is weight-off evidence too. A light machine goes
        # light-on-skids for whole seconds below every height and rate
        # threshold above, and the deck ramp keeps opening the lever for
        # the entire skate -- the live R22 left the ground effect band
        # at better than thirty per cent against a seventeen-per-cent
        # hover, which is the zoom no capture can buy back. The latch
        # cost of a false positive is already owned below: a machine
        # that settles back to the deck without a climb abandons the
        # latch and the ramp resumes, so the only thing an early latch
        # can waste is a second of pull.
        airborne = height > 0.8 or (height > 0.5 and vs_now > 100.0) \
            or (not on_now and vs_now > 40.0) \
            or (height > 0.3 and vs_now > 30.0) \
            or (not on_now and height > 0.05)
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        bank = float(getattr(state, "bank_deg", 0.0) or 0.0)
        # The stock AFCS cannot be armed against the skids, nor merely at
        # the first airborne foot. In the live S76 it captured while the
        # helicopter was already translating and pitching through ground
        # effect, then owned -- and froze -- exactly the cyclic needed to
        # stop that motion. Hand over only a real near-hover: level, slow,
        # and with the vertical capture already small.
        # The stock hover AFCS is useful only once Meridian has already
        # captured the liftoff transient. Arm it from a sustained near-hover,
        # never from a single pass through level: the earlier instant gate
        # froze the axes exactly while torque and flapback were diverging.
        pr_abs = abs(float(getattr(state, "pitch_rate_degs", 0.0) or 0.0))
        br_abs = abs(float(getattr(state, "roll_rate_degs", 0.0) or 0.0))
        gs_now = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        near_hover = (airborne and 2.0 < height < 25.0
                      and abs(pitch) < 10.0 and abs(bank) < 8.0
                      and pr_abs < 6.0 and br_abs < 6.0
                      and gs_now < 6.0 and abs(vs_now) < 250.0)
        if near_hover:
            first = float(getattr(self, "_afcs_ready_since", 0.0) or 0.0)
            if not first:
                first = self._afcs_ready_since = time.monotonic()
            afcs_ready = time.monotonic() - first > 0.5
        else:
            self._afcs_ready_since = 0.0
            afcs_ready = False
        afcs_hover = (self._engage_xplane_hover_afcs() if afcs_ready
                      else getattr(self, "_xp_hover_afcs", False))
        if airborne:
            since = float(getattr(self, "_weightless_since", 0.0) or 0.0)
            if not since:
                since = self._weightless_since = time.monotonic()
            sustained = time.monotonic() - since > 0.8
        else:
            self._weightless_since = 0.0
            sustained = False
        if sustained and not getattr(self, "_weightoff_at", 0.0):
            # First flicker is not liftoff: a semi-contact bounce reads
            # airborne for tenths at a lever the machine cannot fly at,
            # and inferring the hover power there floors the commit
            # several points low -- the live R22's lever then sagged
            # through its own climb and slapped back down. The figure
            # physics vouches for is the lever at SUSTAINED weight-off.
            self._weightoff_at = time.monotonic()
            self._hover_vs_integral = None
            self._commit_done = False
            self._capture_done = False
            self._capture_quiet_at = 0.0
            # Input continuity across the latch: on the deck the pivot
            # feedforward holds real forward cyclic -- the disc levelled
            # while the fuselage hangs. If the capture opens with zero
            # trim, that input vanishes in one tick and the disc swings
            # back to mast-perpendicular, sixteen degrees aft: the
            # impulsive pitch-up plus backward shove every crash trace
            # shows in the first airborne second, with everything quiet
            # before. Disc leveling is not a deck need -- it is a
            # permanent need -- so the capture's trim starts where the
            # deck's hand actually was.
            if not getattr(self, "_capture_pitch_trim", 0.0):
                # Half the deck's hand, not all of it: the deck
                # equilibrium includes the skid contact reacting part of
                # the moment, so the full preload overcorrects a free
                # pendulum -- crash twenty's violent nose-down oscillation
                # -- while zero input is the disc swinging aft -- crash
                # nineteen's pitch-up explosion. The series brackets the
                # answer between the two; the adaptation refines from
                # wherever it starts, so start in the middle.
                self._capture_pitch_trim = _clamp(
                    float(getattr(self, "_deck_long_axis", 0.0) or 0.0) * 0.5,
                    -6500.0, 1000.0)
            pos = _collective_position(state)
            lever_ref = (float(pos) if pos is not None else float(
                getattr(self, "_lift_coll", 0.0)
                or getattr(self, "_collective_last_pct", 0.0)
                or self.state.coll_trim or COLL_TRIM_PCT))

            # The friction share vanishes in this instant: whatever part of
            # the torque reaction the loaded skids were carrying is the
            # pedal's now, and the deck-learned trim never included it.
            # Feed it forward in the direction the trim has already learned
            # -- the torque's direction does not change when the skids
            # leave -- scaled by how much lever the capture is flying.
            learned = float(getattr(self, "_yaw_trim_err", 0.0) or 0.0)
            if abs(learned) > 1.0:
                bump = min(15.0, abs(learned) * 0.5) \
                    * (1.0 if learned > 0.0 else -1.0) \
                    * max(0.4, min(1.2, lever_ref / 50.0))
                self._yaw_trim_err = _clamp(learned + bump, -50.0, 50.0)
            # The lever at weight-off IS the hover figure -- the skids
            # leave exactly when the rotor thrust equals the weight, and
            # physics does not permit otherwise. A hard floor at 58 is
            # the heavy twin's number written into every airframe: the
            # R22 given it zoomed twenty-one feet in a second at seven
            # hundred feet a minute, energy no attitude law has the
            # first seconds to spend. Capture what the airframe itself
            # just proved it lifts at, and hold exactly that: the wallow
            # a ground-effect liftoff can meet above its cushion is the
            # hover vertical loop's to answer once the capture window
            # ends, not a margin's to pre-empt with the zoom's energy.
            # The first airborne flicker is not proof of the hover figure:
            # it often arrives while the ramp is still in the thirties, and
            # X-Plane's collective telemetry is the commanded actuator
            # position under Meridian's own override rather than a torque/
            # thrust measurement. Treat it only as lower evidence. The slow
            # mean-collective adaptation is the better DC estimate: it was
            # learned airborne, where mean rotor thrust really is weight.
            # Without that floor the live R22 captured a 30-per-cent
            # "hover" figure from the flicker, spent the next seconds
            # lowering the lever toward it, and settled back into the
            # semi-contact band it had just left.
            # The learned figure cannot outrank the lever the airframe
            # has just proven: the store's R22 figure was learned inside
            # the porpoise, where the up-ratchet biased the mean high, and
            # flooring the capture at it zoomed the live machine through
            # its ten-foot target at nine hundred feet a minute. The
            # skids leave at exactly the in-ground-effect hover lever --
            # physics admits no other reading -- so the capture holds that
            # lever plus the few points the climb out of the cushion
            # costs, and the hover trim is re-seeded from the same honest
            # number. The slow adaptation refines from there; a porpoise-
            # poisoned store no longer survives first contact with the
            # airframe it claims to describe.
            learned = float(getattr(self.state, "coll_trim", 0.0) or 0.0)
            # The learned figure is trusted only inside the physically
            # honest band above the liftoff lever: ground effect is worth
            # a handful of points, never twenty-five. A store that claims
            # the machine hovers twenty-five points above the lever it
            # just left the skids at was learned inside the porpoise,
            # where the up-ratchet biases every mean high, and reflooring
            # the capture at it is the zoom the live R22 keeps dying in.
            # The margin above the lever the machine just went light at
            # is the zoom's seed corn: a machine light on its skids has
            # BY PHYSICS already reached the in-ground-effect hover
            # figure, and anything above it is overpower the capture then
            # owns. The few points the climb out of the cushion costs is
            # all the margin physics admits; the rest is what the trim
            # integrator is for. The live R22's capture proved the shape
            # of the failure: a poisoned forty-per-cent inference floored
            # the power band at thirty-four, and the machine climbed for
            # twenty minutes at +400 fpm with the lever frozen on it.
            coll_ceil = min(100.0, max(
                85.0,
                float(getattr(self._profile, "hover_coll_pct", 0.0) or 0.0)
                + 10.0))
            if pos is not None:
                proven = learned if 15.0 < learned < pos + 4.0 else pos + 2.0
                proven = _clamp(proven, 15.0, coll_ceil)
                self._liftoff_coll = proven
                # The poisoned store is corrected, the honest one is not
                # touched: a learned figure inside the ground-effect band of
                # the proven lever is real knowledge from prior flight, and
                # overwriting it re-learns the same lesson every leg. Only a
                # trim physically inconsistent with the lever the machine has
                # just flown off the skids is rewritten -- the porpoise-biased
                # mean the live R22 kept re-importing.
                learned_trim = float(getattr(self.state, "coll_trim", 0.0) or 0.0)
                if learned_trim > pos + 10.0 or learned_trim < 18.0:
                    self.state.coll_trim = proven
            else:
                # No published collective telemetry: do not infer a 15%
                # hover figure from the AircraftState default zero. Seed
                # only from our own commanded/learned figure and leave
                # coll_trim untouched.
                fallback = learned if learned > 15.0 else lever_ref
                self._liftoff_coll = _clamp(fallback, 15.0, coll_ceil)
        if getattr(self, "_weightoff_at", 0.0):
            now = time.monotonic()
            # A transient ground-effect/telemetry pulse must not retire the
            # lever ramp forever. If the supposed weight-off settles back at
            # deck height without a climb, abandon the latch and let the ramp
            # resume; a real liftoff will re-latch as height and climb build.
            if height > 2.5:
                self._weightoff_confirmed = True
            # Once height has genuinely been achieved the machine is a
            # flying machine for good: the porpoise valleys were cycling
            # the latch, and the deck ramp, the capture and the hover took
            # turns writing the lever -- every writer's input discarded by
            # the next one's initialization, the exact gap the telemetry
            # shows between the loop's desire and the lever the sim
            # receives. A valley's intermittent contact is a flying
            # machine touching down, and the flying law owns the lever.
            if not getattr(self, "_weightoff_confirmed", False) \
                    and now - self._weightoff_at < 5.0 and height < 0.4 \
                    and abs(vs_now) < 80.0:
                low_since = float(getattr(self, "_weightoff_low_since", 0.0) or 0.0)
                if not low_since:
                    low_since = self._weightoff_low_since = now
                if now - low_since > 1.5:
                    self._weightoff_at = 0.0
                    self._weightoff_low_since = 0.0
                    self._afcs_ready_since = 0.0
            else:
                self._weightoff_low_since = 0.0
        if getattr(self, "_weightoff_at", 0.0):
            now = time.monotonic()
            yaw_now = abs(float(getattr(state, "yaw_rate_degs", 0.0) or 0.0))
            capture_pending = (abs(pitch) > 15.0 or abs(bank) > 10.0
                               or gs_now > 8.0 or yaw_now > 15.0)
            # The first seconds always belong to the capture. After that the
            # handoff is earned by a quiet machine, not granted by a clock:
            # the live R22 reached fifteen seconds still translating at
            # twenty-three knots with eighteen degrees of bank, and the
            # timeout handed that divergence to the gentler hover loops.
            # Seven knots at the eighth second is not quiet either: it is
            # merely under the emergency threshold for one sample, and the
            # tail-rotor sideways force keeps accelerating it after the
            # capture has been retired. Quiet means slow as well as level,
            # sustained long enough not to be a threshold crossing.
            quiet_capture = (abs(pitch) < 10.0 and abs(bank) < 8.0
                             and gs_now < 4.0 and yaw_now < 8.0
                             and abs(vs_now) < 200.0)
            if quiet_capture:
                quiet_at = float(getattr(self, "_capture_quiet_at", 0.0) or 0.0)
                if not quiet_at:
                    quiet_at = self._capture_quiet_at = now
                quiet_for = now - quiet_at
            else:
                self._capture_quiet_at = 0.0
                quiet_for = 0.0
            in_window = now - self._weightoff_at < 8.0 or capture_pending \
                or quiet_for < 1.0
            if not in_window:
                # Once the capture is handed off it stays handed off: in
                # the porpoise the attitude wandered across the pending
                # thresholds and the machine churned between the capture's
                # PI and the hover's PD, two compositions trading the
                # lever mid-cycle. One owner, decisively.
                self._capture_done = True
            if in_window and not getattr(self, "_capture_done", False):
                # ``_liftoff_coll`` is where the lever is going, not a step
                # to apply at the first airborne inch. The deck ramp may
                # only have reached the twenties when the skids unload;
                # snapping from there to sixty per cent in one frame is a
                # torque/pitch impulse, which is exactly the +35-degree
                # weight-off rotation repeated by the live S76. Continue
                # the same smooth lever travel through the capture.
                lever = float(getattr(self, "_lift_coll", 0.0) or 0.0)
                lever_at = float(getattr(self, "_lift_coll_at", 0.0) or 0.0)
                dt_coll = max(0.0, now - lever_at) if lever_at else 0.0
                if lever <= 0.0:
                    lever_pos = _collective_position(state)
                    lever = (float(lever_pos) if lever_pos is not None
                             else float(getattr(self, "_collective_last_pct", 5.0)
                                        or 5.0))
                # Commit with handoff, the design the series bracketed:
                # crash twenty-two showed the slew never releasing (the
                # zoom sustained), crash twenty-three showed no slew at
                # all (the machine starving in semi-contact for ninety
                # seconds). The slew toward the figure is the commit --
                # it pushes through the flickering semi-contact regime,
                # where the climb-rate loop cannot tell skids-holding
                # from wallow -- and it dies the instant the machine is
                # demonstrably flying, where the closed loop becomes the
                # sole owner of the lever. Before that handoff the skids
                # restrain any zoom by contact, so the two laws cannot
                # fight; after it the slew no longer exists to fight.
                # The handoff at a foot and a half is the flicker
                # trap: h1.5 is exactly the semi-contact band, and
                # once the commit dies there the guards zero every
                # upward correction the loop owns -- crash five's
                # machine peeked at h2, lost the slew, and settled
                # back into the band it could never leave: unable
                # to climb because it is low, low because it cannot
                # climb. The commit owes the machine a real exit:
                # clear of the contact regime entirely, where the
                # closed loop's authority actually exists.
                # The commit figure aims a margin PAST the bare liftoff
                # figure: at the exact figure thrust equals weight
                # and nothing can climb; the height-aware loop and
                # the hard cap are the zoom's keepers now, so the
                # margin buys the exit speed instead of the zoom.
                # The margin tapers with height: full at the weight-off
                # moment, where crossing into real air is the whole job,
                # fading to nothing by four feet so the machine arrives at
                # the handoff flying the loop's own figure rather than
                # coasting on the commit's. Held flat it fed the lever for
                # the whole window -- the yield condition almost never
                # trips because the low-height climb target is hot -- and
                # the machine crossed into free air at a hundred seventy
                # feet a minute: a rocket no loop can inherit.
                margin = 8.0 * max(0.0, 1.0 - height / 4.0)
                commit_fig = float(self._liftoff_coll) + margin
                if not getattr(self, "_commit_done", False) \
                        and height > 4.0:
                    self._commit_done = True
                # Once the skids are a few feet clear, the capture is an
                # attitude capture, not a continued zoom climb. Holding or
                # slightly easing the lever there keeps torque, drift and
                # the transition tumble out of the first correction.
                # The zoom is the series' killer, and it is born in this
                # window: violent vertical acceleration yanks the mast
                # upward while the pendulum's mass lags, and that is a
                # direct pitch-up injection no attitude law can out-vote
                # -- every crash trace shows +200 to +850 fpm in the first
                # airborne seconds before the rotation. The capture's hold
                # is therefore not unconditional: above a gentle climb the
                # lever comes back at pilot rate, whatever the proven
                # figure says. The wallow below is the hover loop's
                # business; the zoom above is nobody's but this cap's.
                # The threshold cap reacts too late by design -- crash
                # sixteen zoomed through +250 in the first airborne second
                # while the cap still waited at its gate. The capture's
                # vertical channel is a continuous loop instead: lever rate
                # proportional to the climb-rate error against a gentle
                # +120 fpm, so the wallow gets power exactly as fast as the
                # zoom loses it, with no gate in between. At +500 the lever
                # comes back at better than pilot rate; at +96 it still
                # eases -- the first sample of the zoom is already the
                # correction, not the trigger.
                # The vertical target is a height-aware approach profile,
                # never a bare climb rate: a constant +120 demand has no
                # answer to the overshoot because the error stays positive
                # the whole way up -- the live S76's seven-second unopposed
                # zoom to +161 fpm and h14.6 was the loop OBEYING its
                # target, not failing it. The climb demand tapers as the
                # hover height nears and goes negative above it, so the
                # proportional correction opposes the zoom structurally,
                # early, and from both sides.
                # The delivery's heat is this gain: twenty-five per foot
                # asks a hundred-plus fpm of climb from the first inches,
                # and inertia does not care that the target decays later
                # -- every flight began inside the cycle because the
                # capture itself threw the machine at the hover. A small
                # proportional gain shapes an arrival instead: fast when
                # honestly low, gentle as the height closes, never more
                # than a walk.
                vs_target = _clamp((HOVER_AGL_FT - height) * 8.0,
                                   -100.0, 55.0)
                vs_err = vs_target - vs_now
                wo_at = float(getattr(self, "_weightoff_at", 0.0) or 0.0)
                # The hard ceiling the zoom cannot live past: power wound
                # against a low-altitude sink persists when the sink
                # reverses, and crash twenty-five is the integrated lever
                # arriving as +518 fpm in one second -- faster than any
                # slew can pull back. The proven hover figure is in the
                # trim: nothing below a few feet may exceed it by more
                # than a small margin, whatever the loop asks. A zoom is
                # physically impossible when the power for it does not
                # exist.
                hover_fig = float(getattr(self.state, "coll_trim", 0.0) or 0.0)
                prof_hover = float(
                    getattr(self._profile, "hover_coll_pct", 0.0) or 0.0)
                hard_cap = float(self._liftoff_coll) + 5.0
                if hover_fig > 30.0:
                    hard_cap = min(hard_cap, max(hover_fig, prof_hover) + 6.0)
                # PI, not pure I. A lever that only ever slews at a rate
                # proportional to the error is an integrator flying an
                # inflow-lagged plant -- a vertical phugoid by
                # construction, the live S76's nine-second porpoise whose
                # amplitude GREW: +45, -4, -33, -72, -46, +28. The trim
                # still learns the hover figure slowly -- the DC the
                # airframe needs -- but the correction is proportional
                # and immediate: the first hundred feet per minute of
                # error is lever movement now, not leverage accumulating
                # across half an oscillation.
                trim = float(getattr(self, "_capture_vs_trim", 0.0) or 0.0)
                if trim <= 1.0:
                    trim = float(self._liftoff_coll)
                trim_input = _clamp(vs_err, -150.0, 150.0)
                # The trim is the slow DC estimate only. Two per cent a
                # second is not slow: the live R22 arrived above the
                # hover gate with energy already in the airframe, the
                # saturated error held the integrator against it for the
                # whole capture, and the learned 51-per-cent hover figure
                # became thirty before the handoff. The machine then
                # descended into the ground while its attitude capture
                # was otherwise converging. Proportional correction owns
                # the immediate energy error; this term may only wander
                # toward the power the airframe proves over many seconds.
                itrim = _clamp(trim_input * 0.002, -0.2, 0.2) * dt_coll
                if itrim > 0.0 and on_now:
                    # Semi-contact is not wallow: the skids are what is
                    # holding the machine down, and power learned against
                    # them is the release-instant zoom.
                    itrim = 0.0
                if itrim > 0.0 and wo_at and now - wo_at < 1.5:
                    # Zero climb in the first airborne seconds is inertia,
                    # not wallow -- the machine has not answered the lever
                    # it already has.
                    itrim = 0.0
                if itrim > 0.0 and trim >= hard_cap - 1.0:
                    itrim = 0.0
                # The floor is a share under the liftoff figure, not a
                # constant: twenty-five per cent is below the hover power
                # of the heavy types the starvation rule was written from,
                # but the R22 flies the hover at seventeen-to-twenty -- a
                # 25% floor IS five-to-eight per cent of permanent excess
                # power there, which is a +300 fpm climb that no vertical
                # loop can ever capture against. The live flight proved it:
                # lever frozen at the floor, still climbing through six
                # hundred feet with the attitude capture otherwise stable.
                # Six under the proven liftoff figure still sells no
                # starvation: ground effect is worth a couple per cent,
                # never six.
                # Nor may the floor itself be the overpower: a liftoff
                # figure captured late in the ramp is a machine already
                # sliding or climbing at too much lever, and flooring the
                # band just under it is the zoom with a legalistic face.
                # Fifteen per cent is below every airframe's honest hover
                # and high enough that the rotor is never unloaded in
                # flight; the trim integrator owns everything above it,
                # which is what proportional-integral control is for.
                # A floor capped at fifteen per cent is no floor at all
                # for a machine that flies at twenty-five: the live R22's
                # lever sagged under its own climb at two and a half feet
                # and the slap followed, with the band 'floor' eleven
                # points under the sustentation figure. Once sustained
                # weight-off has proven what flight costs, an airborne
                # machine low to the ground never goes below it bar the
                # couple of points a pilot-sized correction is; before
                # the proof the floor stays at the deck's number, which
                # is what the zero liftoff figure yields here.
                if height < 15.0 and vs_now < 300.0:
                    power_floor = max(10.0, float(self._liftoff_coll) - 2.0)
                else:
                    # High up, or genuinely zooming, the energy trade is
                    # the correct answer and the lever travels free: the
                    # floor exists only for a low machine drifting toward
                    # the slap, never as a cage on the capture.
                    power_floor = 10.0
                trim = _clamp(trim + itrim, power_floor, hard_cap)
                self._capture_vs_trim = trim
                # Rotor collective is not a speed brake: most of the
                # vertical-speed error is energy already in the airframe,
                # and removing twenty-five per cent of blade pitch for a
                # one-hundred-and-fifty fpm error simply unloads the rotor
                # into the opposite half of the phugoid. The live R22 did
                # exactly that -- +300 fpm became -292 fpm in two seconds
                # after the lever collapsed from fifty-eight to twenty-five.
                # A few per cent of collective is a pilot-sized correction;
                # the height-shaped target and the trim own the rest.
                prop = _clamp(vs_err * 0.05, -8.0, 8.0)
                if prop > 0.0 and on_now:
                    prop = 0.0
                if prop > 0.0 and wo_at and now - wo_at < 1.5:
                    prop = 0.0
                target = max(power_floor, min(hard_cap, trim + prop))
                # The PI shapes the target; the lever still never steps.
                # Pilot-rate travel reaches the correction in a fraction
                # of a second -- two orders faster than the nine-second
                # phugoid it exists to damp -- while no instantaneous
                # jump can torque-impulse the mast.
                slew_up = 20.0 * dt_coll
                slew_dn = 30.0 * dt_coll
                # The commit is a floor on the target, not a second
                # slew: the rate limit governs the lever's total motion,
                # so the push through semi-contact and the loop's own
                # answer never add up to more than pilot-rate travel.
                # The floor is self-yielding: it exists to push a machine
                # that cannot climb, and a machine already climbing at
                # its target rate has no use for it -- holding it there
                # is zoom feed. No vertical-speed binary release: a
                # flicker-spike release is the starvation trap again,
                # and the gated floor re-engages the moment the climb
                # falters while the machine is still low.
                # A machine already climbing at its target has no use for
                # the commit -- the floor exists for a machine that cannot
                # climb, and pushing power into one already rising is the
                # zoom's feed. The release must be EARNED over a full
                # second: the semi-contact porpoise spikes through the
                # target for tenths at a time, and releasing on the flicker
                # is the starvation trap back again.
                if not getattr(self, "_commit_done", False)                         and vs_now >= vs_target:
                    # The commit only exists past the sustained-weight-off
                    # latch, and a machine that far is genuinely airborne:
                    # climbing at its target is proof, not noise. The
                    # flicker trap the proof interval guarded against was
                    # the semi-contact porpoise, which the latch itself now
                    # owns -- a commit that cannot release against a real
                    # climb is the zoom's feed all over again.
                    self._commit_done = True
                # The vertical-speed gate this line used to carry was the
                # flicker-release the paragraph above forbids: the live R22
                # climbed through the light point, the first genuine climb
                # spike tripped the gate, the floor vanished and the lever
                # fell back into semi-contact -- fifteen samples of sledding
                # at five knots sideways, which is where the skid trip that
                # killed it was born. The zoom is a height question, not a
                # vertical-speed one: the four-foot release and the easing
                # above it own that answer, and the transit owes the machine
                # an unbroken floor.
                if not getattr(self, "_commit_done", False) \
                        and lever < commit_fig:
                    target = max(target, commit_fig)
                lever = lever + _clamp(target - lever,
                                       -slew_dn, slew_up)
                yaw_rate_now = float(getattr(state, "yaw_rate_degs", 0.0) or 0.0)
                # Unloading the rotor is the last resort for a developed
                # spin, not the answer to the ordinary torque transient of
                # the skids coming free. That transient can exceed fifty
                # degrees a second for a few tenths even while the pedal
                # loop is already halving it; cutting collective there is
                # what dropped the otherwise converging live R22 back onto
                # the skids. Demand either truly violent rate immediately
                # or a high rate sustained long enough to prove the damper
                # is losing it.
                spin_rate = abs(yaw_rate_now)
                spin_fast = spin_rate > 45.0 and height < 30.0
                if spin_fast:
                    fast_since = float(getattr(self, "_spin_fast_since", 0.0) or 0.0)
                    if not fast_since:
                        fast_since = self._spin_fast_since = now
                    sustain = 0.2 if spin_rate > 90.0 else 1.0
                    if now - fast_since > sustain:
                        self._spin_unload = True
                else:
                    self._spin_fast_since = 0.0
                if getattr(self, "_spin_unload", False):
                    # Torque is part of the spin feedback once the fuselage is
                    # rotating. The unload must latch: releasing it as soon as
                    # the rate flickers under the threshold merely pulses the
                    # lever while the spin stays fed. Hold it until yaw and
                    # attitude are demonstrably quiet, then let the normal
                    # capture ramp reopen from the lowered lever. If the
                    # aircraft reaches the surface while still drifting, keep
                    # only enough lever to cushion; partial lift under a slide
                    # is what turns a firm arrival into dynamic rollover.
                    floor = 5.0 if height < 1.5 else 25.0
                    lever = min(lever, max(floor, lever - 25.0 * dt_coll))
                    # The unload exists to stop feeding a spin. Requiring
                    # the fuselage already to be level before reopening the
                    # lever is a catch-22: at flat pitch the rotor has no
                    # cyclic authority with which to level it. The live R22
                    # stopped translating, then rolled over at five per cent
                    # collective while the latch waited for the bank the dead
                    # rotor could not correct. Rotational quiet is the release;
                    # the attitude itself is corrected once power returns.
                    quiet = (abs(yaw_rate_now) < 5.0
                             and abs(float(getattr(state, "pitch_rate_degs", 0.0) or 0.0)) < 5.0
                             and abs(float(getattr(state, "roll_rate_degs", 0.0) or 0.0)) < 5.0)
                    if quiet:
                        since = float(getattr(self, "_spin_quiet_since", 0.0) or 0.0)
                        if not since:
                            since = self._spin_quiet_since = now
                        if now - since > 1.0:
                            self._spin_unload = False
                            self._spin_quiet_since = 0.0
                    else:
                        self._spin_quiet_since = 0.0
                self._lift_coll = lever
                self._lift_coll_at = now
                self._collective(lever)
                # Weight-off is exactly when the anti-torque and attitude
                # loops are most needed. Returning here with only the
                # collective written -- while the AFCS waited for a level
                # attitude it could not capture -- let the live S76 build
                # yaw angular momentum and pitch rotation unchecked. Hold
                # heading and make small attitude corrections until the
                # AFCS is genuinely flying.
                if not afcs_hover:
                    self._hold_deck_heading(state, damp_only=True)
                    last_pitch = getattr(self, "_lift_pitch", None)
                    last_bank = getattr(self, "_lift_bank", None)
                    last_at = float(getattr(self, "_lift_att_at", 0.0) or 0.0)
                    pitch_rate = bank_rate = 0.0
                    if last_pitch is not None and now > last_at:
                        dt_att = max(0.05, now - last_at)
                        pitch_rate = _clamp((pitch - last_pitch) / dt_att,
                                            -45.0, 45.0)
                        bank_rate = _clamp((bank - last_bank) / dt_att,
                                           -45.0, 45.0)
                    # Simulator rotational-rate telemetry is the damping
                    # term; finite differences at control-loop cadence are
                    # too delayed for a rotor, and the live S76's oscillation
                    # diverged with position-heavy feedback.
                    # XP12's live S76 telemetry shows Q positive while the
                    # nose is pitching up, whatever the nominal axis
                    # convention suggests: during the divergent flapback the
                    # raw rate was positive as theta ran 3° to 38°. Keep it
                    # in theta-rate form here; the earlier inversion made the
                    # damping term command nose-up into the flapback.
                    pitch_rate = float(getattr(state, "pitch_rate_degs", 0.0)
                                       or pitch_rate)
                    bank_rate = float(getattr(state, "roll_rate_degs", 0.0)
                                      or bank_rate)
                    self._lift_pitch = pitch
                    self._lift_bank = bank
                    self._lift_att_at = now
                    raw_hdg_now = getattr(state, "heading_true", None)
                    hdg_now = float(raw_hdg_now if raw_hdg_now is not None else 0.0)
                    raw_track = getattr(state, "track_true", None)
                    track = float(raw_track if raw_track is not None else hdg_now)
                    gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
                    rel = math.radians(_heading_error(track, hdg_now))
                    forward = gs * math.cos(rel) if gs > 0.3 else 0.0
                    sideways = gs * math.sin(rel) if gs > 0.3 else 0.0
                    # Rotor flapback is partly self-correcting once the
                    # first impulse is contained. Strong position feedback
                    # only phase-lags that recovery into the pitch/roll
                    # bang-bang seen live; use a gentle hand and let rate
                    # damping do most of the work.
                    # Translation is an outer attitude loop, not a direct
                    # stick fight: drift selects the small nose/bank attitude
                    # needed to accelerate against it, and the inner loop then
                    # captures that attitude with heavy rate damping. Treating
                    # level attitude itself as the target made the position
                    # and attitude terms cancel each other while the drift ran.
                    unstable = (abs(pitch_rate) > 8.0 or abs(bank_rate) > 8.0
                                or abs(yaw_rate_now) > 8.0
                                or getattr(self, "_spin_unload", False))
                    # The fuselage hangs from the mast, so ordinary small-angle
                    # swing is damped rather than position-corrected. That is
                    # not licence to adopt the deck pivot's large nose-up pose:
                    # once airborne, that pose points the disc aft and is the
                    # backward acceleration itself. Rates still lead, but the
                    # reference is bounded to a real hover posture.
                    hang_pitch = getattr(self, "_hang_pitch", None)
                    if unstable:
                        if hang_pitch is None:
                            # Rate damping owns the ordinary swing, but an
                            # attitude already outside the bounded hover
                            # posture is not a swing to tolerate: it is the
                            # disc accelerating the machine sideways or aft.
                            base_pitch = _clamp(pitch, -4.0, 8.0)
                            base_bank = _clamp(bank, -8.0, 8.0)
                        else:
                            base_pitch = float(hang_pitch)
                            base_bank = float(getattr(self, "_hang_bank", 0.0) or 0.0)
                        # The unstable branch is exactly where translation
                        # is born: rates are high because the machine is
                        # swinging, and the swing is the translation's first
                        # seconds. Dropping the drift terms here -- the
                        # doctrine this replaces -- damps the swing while
                        # the backward slide it is swinging from runs free,
                        # and by the first quiet sample the flapback is
                        # established past what any gentle outer loop can
                        # buy back. The drift ask rides on the damped
                        # reference throughout: nose down against backward
                        # motion even mid-swing, the way a pilot shoves
                        # through the swing to kill the slide.
                        desired_pitch = base_pitch \
                            + _clamp(forward * 1.5, -8.0, 8.0)
                        desired_bank = base_bank \
                            + _clamp(-sideways * 1.8, -6.0, 6.0)
                    else:
                        # The deck pivot's fifteen-to-twenty degree pose is
                        # contact physics, not the free hover: the skids are
                        # reacting much of the moment. Treating it as the
                        # airborne hang leaves the mast/disc pointed aft and
                        # the machine accelerating backwards even while the
                        # cyclic is already forward. The learned airborne
                        # posture is therefore bounded to the few degrees a
                        # light helicopter actually carries in a hover.
                        if hang_pitch is None:
                            # The first quiet sample is not yet a hang:
                            # adopt the settled attitude only after the
                            # rates have stayed quiet long enough that the
                            # pendulum itself is what is being measured.
                            # Until then the reference is level -- the
                            # heavy twin's hang is nearly there, and the
                            # correction toward it is gentle enough not to
                            # fight a lighter airframe's real posture for
                            # the second the adoption takes.
                            quiet_att = (abs(pitch_rate) < 5.0
                                         and abs(bank_rate) < 5.0)
                            since = float(getattr(self, "_hang_quiet_since", 0.0) or 0.0)
                            if quiet_att:
                                if not since:
                                    since = self._hang_quiet_since = now
                                if now - since > 0.8:
                                    self._hang_pitch = hang_pitch = _clamp(
                                        pitch, -4.0, 8.0)
                                    self._hang_bank = _clamp(bank, -8.0, 8.0)
                            else:
                                self._hang_quiet_since = 0.0
                        if hang_pitch is not None:
                            self._hang_pitch = hang_pitch = _clamp(
                                float(hang_pitch) + (pitch - float(hang_pitch)) * 0.02,
                                -4.0, 8.0)
                            self._hang_bank = _clamp(
                                float(getattr(self, "_hang_bank", 0.0) or 0.0)
                                + (bank - float(getattr(self, "_hang_bank", 0.0) or 0.0)) * 0.02,
                                -8.0, 8.0)
                        desired_pitch = (float(hang_pitch or 0.0)
                                         + _clamp(forward * 1.5, -8.0, 8.0))
                        # The lateral reference while the hang is still
                        # unknown is the pose the machine is already in --
                        # never zero. A single-rotor fuselage hangs tilted
                        # a few degrees by physics, and correcting that
                        # toward level before the adoption has measured it
                        # is the same swing injector the deck law had,
                        # airborne: crash seventeen is the lateral pendulum
                        # pumped to twenty-three degrees per second in one
                        # second, sign flipping between runs because a
                        # positive-feedback pump has no preferred direction.
                        hang_bank_now = getattr(self, "_hang_bank", None)
                        lateral_ref = float(hang_bank_now) if hang_bank_now is not None else bank
                        desired_bank = lateral_ref \
                            + _clamp(-sideways * 1.8, -6.0, 6.0)
                    trim_at = float(getattr(self, "_capture_pitch_trim_at", 0.0) or 0.0)
                    trim_dt = max(0.0, min(0.2, now - trim_at)) if trim_at else 0.0
                    pitch_trim = float(getattr(self, "_capture_pitch_trim", 0.0) or 0.0)
                    if trim_dt and abs(pitch_rate) < 10.0 \
                            and not getattr(self, "_spin_unload", False):
                        # Flapback is a continuous moment at climb power, not a
                        # transient disturbance. Proportional capture therefore
                        # parks at a constant nose-up equilibrium. Learn the
                        # forward stick needed to cancel it, slowly enough not
                        # to become a second fast loop.
                        pitch_trim = _clamp(
                            pitch_trim + (desired_pitch - pitch) * 45.0 * trim_dt,
                            -6500.0, 1000.0)
                    self._capture_pitch_trim = pitch_trim
                    self._capture_pitch_trim_at = now
                    if pitch > 18.0:
                        # Dynamic flapback is not a static trim problem: once
                        # the rotor blows back past the teens, the gentle hover
                        # loop is mathematically happy to sit at its old cap
                        # while the nose continues up. Use emergency forward
                        # authority only in that corner; normal capture keeps
                        # the gentler loop below.
                        long_axis = int(_clamp(
                            pitch_trim
                            + (desired_pitch - pitch) * 180.0
                            - self._out_rate(pitch_rate, 180.0),
                            -9000.0, 4500.0))
                    else:
                        long_axis = int(_clamp(
                            pitch_trim
                            + (desired_pitch - pitch) * 120.0
                            - self._out_rate(pitch_rate, 100.0),
                            -7000.0, 4500.0))
                    # Tail-rotor thrust is also a sideways force. Its sign
                    # follows the pedal actually being applied, not a fixed
                    # collective-torque assumption: the S76's anti-torque
                    # pedal is positive, so the old negative collective-based
                    # lateral bias actively rolled it into the drift.
                    # The compensation must be the anti-torque TRIM -- the
                    # steady pedal the rotor torque actually needs -- never
                    # the instantaneous pedal: in a yaw limit cycle that
                    # signal swings rail to rail twice a second, and
                    # feeding it into the lateral channel is injecting the
                    # cycle directly into the roll axis, a thousand axis
                    # units of oscillating pump.
                    pedal_now = float(getattr(self, "_yaw_dbg", (0, 0, 0, 0, 0))[1])
                    # The channel probes closed every hardware question:
                    # connectivity exact both directions, sign standard --
                    # so the instability is the loop itself, and the
                    # physics prescribes the cure. The fuselage hangs BELOW
                    # the mast: it is a pendulum, not an inverted one --
                    # passively stable in roll for small angles, needing
                    # no positional correction at all if nothing pumps it.
                    # And every positional correction in the series has
                    # been the pump. The first airborne seconds therefore
                    # fly rate damping and the tail-rotor compensation
                    # only; the positional and drift answers fade in over
                    # the seconds the pendulum takes to settle, because a
                    # loop closing on a still-swinging pendulum is a pump
                    # regardless of what it references.
                    wo_at2 = float(getattr(self, "_weightoff_at", 0.0) or 0.0)
                    # The fade-in timing is the incriminating evidence:
                    # crash twenty-seven's delivery was perfect -- bank
                    # minus two and a half, the best ever -- and the
                    # explosion arrived in the same seconds the positional
                    # answers used to engage. The pendulum is not settled
                    # in four seconds; the positional loop closing on a
                    # still-settling pendulum is the pump the series keeps
                    # measuring. Double the quiet the capture owes before
                    # positional authority exists at all.
                    settle = max(0.0, min(1.0, (now - wo_at2 - 3.0) / 5.0)) \
                        if wo_at2 else 1.0
                    # The leak and the full positional are different
                    # mechanisms on different clocks -- crash twenty-eight
                    # is the regression their coupling caused. The leak is
                    # anti-drift pure: slow enough never to pump, needed
                    # from the first airborne flicker because the deck
                    # law's leak stops exactly when the capture begins,
                    # and the flickering semi-contact machine lives in
                    # both at once. The full positional stays on the
                    # settle clock, the pendulum question.
                    lat_axis = self._lateral_trim_axis(state) + int(_clamp(
                        pedal_now * 0.25
                        - bank * 65.0
                        # Anti-drift is needed from the first airborne
                        # flicker, before the pendulum-attitude answer is
                        # allowed to close. The live R22 otherwise had
                        # eight knots of sideways motion by the time the
                        # fade-in let the loop see it.
                        + _clamp(-sideways * 220.0, -2500.0, 2500.0)
                        + (desired_bank - bank) * 70.0 * settle
                        - self._out_rate(bank_rate, 125.0),
                        -4500.0, 4500.0))
                    if now - float(getattr(self, "_capture_diag_at", 0.0) or 0.0) >= 0.5:
                        self._capture_diag_at = now
                        log.info(
                            "lift capture: h %.1f vs %.0f pitch %.1f pr %.1f "
                            "bank %.1f br %.1f fwd %.1f side %.1f long %d lat %d "
                            "lever %.1f rpm %.1f ycoll %.1f yff %.0f yfb %d ycmd %d yr %.1f",
                            height, vs_now, pitch, pitch_rate, bank, bank_rate,
                            forward, sideways, long_axis, lat_axis, lever,
                            float(getattr(state, "rotor_rpm_pct", 0.0) or 0.0),
                            *getattr(self, "_yaw_dbg", (0.0, 0.0, 0, 0, 0.0)))
                    # The capture publishes; the fast inner loop writes.
                    # Two hertz was never a cadence a light helicopter's
                    # attitude can be stabilised at -- the twenty-five-run
                    # marginal-stability series is the proof -- so the
                    # composition's fast half (attitude capture and rate
                    # damping) is evaluated against fresh telemetry in the
                    # fast thread, and this tick owes only the slow parts:
                    # the drift-free attitude reference bases, the trim
                    # integrator, and the quasi-static lateral bias. The
                    # drift terms the fast loop re-adds are reversed out
                    # of the slow composition's desired attitudes, so the
                    # loop as flown is the same law, evaluated where it
                    # can finally see the rotor.
                    sim_fast = getattr(self.owner, "sim", None)
                    if self._fast_values_live():
                        self._ensure_fast_loop()
                        with self._io_lock():
                            self._fast_des_pitch = desired_pitch
                            self._fast_des_bank = desired_bank
                            self._fast_att_long = True
                            self._fast_att_lat = True
                            self._fast_trim_long = pitch_trim
                            self._fast_bias_lat = self._lateral_trim_axis(state) + pedal_now * 0.25
                            self._fast_until = now + 0.8
                            self._fast_active = True
                    else:
                        # The fast inner loop needs the continuously
                        # refreshed UDP value cache; where the sim has
                        # none (MSFS, the no-sim plant) the slow tick
                        # writes the axes itself, as it always has.
                        self._direct_longitudinal(long_axis)
                        self._direct_lateral(lat_axis)
                self._govern_deck_throttle(state)
                self._apply_envelope_guard(state)
                return
            # A momentary skid touch after weight-off is part of the same
            # hover capture, not a new takeoff. If the deck ramp is allowed
            # to resume it keeps opening toward 85%, which the live S76
            # turned into a zoom climb followed by a cut-and-drop rollover.
            self._fly(state, agl_target=HOVER_AGL_FT, ias_target=0.0, vs_target=0.0,
                      throttle=THROTTLE_HOVER)
            return
        # Low airborne is still the liftoff, not yet the hover. Height-based
        # handoff is unreliable in the rotation: y_agl measures the rising
        # aircraft origin and the radio altimeter flares with antenna
        # geometry, so both can read many feet while the skids are still in
        # ground effect. The capture window is therefore time-based.
        # A helicopter that has not gone light at the first hover figure
        # needs the lever kept coming, the way a pilot raises it smoothly
        # until the skids unload. The same is true for the first few feet:
        # switching to the height loop at the first weight-off left the
        # ground-ramp state behind, and the live S76 bounced back onto the
        # skids with the lever frozen. Fly through ground effect before
        # handing the collective to the hover loop.
        now = time.monotonic()
        # The deck heading is captured once, at spool, and never again:
        # re-reading it through the lever raise meant the target followed
        # any drift that developed, so the steering law legitimised the
        # spin instead of opposing it -- the live log watched the target
        # swing sixty degrees as the aircraft pirouetted. A liftoff does
        # not need a particular heading; it needs a fixed one.
        if not getattr(self, "_lift_at", 0.0):
            self._lift_at = now
        # No floor under the ramp base: the heavy twin's fifty-eight was
        # written here too, and it is why every light-airframe weight-off
        # arrives at violent overpower -- the lever is already past the
        # hover figure before the skids ever unload, so the liftoff is a
        # jump the pendulum has to absorb. The extra ramp below keeps the
        # lever coming regardless; the base is only where the pull starts.
        base = max(self.state.coll_trim, 20.0)
        # Keep the lever coming while the skids still carry weight. The
        # first target is only the expected hover figure, not a stop: if
        # the helicopter is merely light-on-skids, a pilot continues the
        # smooth pull until it flies.
        # The lever keeps coming until the skids unload -- that, not the
        # base, is what finds the hover figure for whatever airframe is
        # strapped on. The capture takes over the instant weight is off,
        # so a generous ceiling here cannot zoom anything.
        extra = min(60.0, max(0.0, now - self._lift_at - 2.0) * 3.0)
        target = min(85.0, base + extra)
        last_coll = getattr(self, "_lift_coll", None)
        if last_coll is None:
            lift_pos = _collective_position(state)
            last_coll = (float(lift_pos) if lift_pos is not None else 5.0)
        last_coll_at = float(getattr(self, "_lift_coll_at", 0.0) or 0.0)
        dt = max(0.0, now - last_coll_at) if last_coll_at else 0.0
        # Blade pitch, like metered fuel, is not a step input: the live
        # S76's time-based ramp reached 83% in one frame after a bounce
        # and slapped the skids back onto the deck. Open no faster than
        # a pilot can raise the lever smoothly; closing stays immediate.
        # The successful native-powerplant probe lifted cleanly with the
        # same lever travel spread over about ten seconds. Half that rate
        # is the difference between flying off vertically and going light
        # enough to skate sideways on the skids.
        # The committed liftoff: the partial-weight regime is unwinnable.
        # Near the hover figure the rotor makes full torque while the
        # unloaded skids give up their friction, and the aerodynamic pedal
        # has nothing to bite -- the live probe showed full correct pedal
        # pinned while the spin accelerated past it. No control law wins
        # in that zone; the only move a pilot has is not to dwell in it.
        # The lever comes up gently while the skids are honestly loaded,
        # but once the pull approaches the hover figure the liftoff is
        # committed: raise decisively through the frictionless band and
        # let the capture -- which slews back down -- take the overshoot.
        commit_coll = max(
            35.0, float(getattr(self.state, "coll_trim", 0.0) or 0.0) * 0.8)
        # The commit is a ratchet, not a timer: power only rises while the
        # machine is quiet, and holds dead still while it oscillates. The
        # semi-contact regime excites a bounce oscillation of its own --
        # crash twenty-four is the passage driving straight through it,
        # weight-off catching the machine mid-swing at eighteen degrees
        # of bank, which no airborne loop can recover at one foot. Never
        # hand the air a swung machine: the oscillation damps out under
        # the rate damping while the lever waits, and the passage resumes
        # the moment the machine is quiet again.
        pitch_r = float(getattr(state, "pitch_rate_degs", 0.0) or 0.0)
        roll_r = float(getattr(state, "roll_rate_degs", 0.0) or 0.0)
        yaw_r = float(getattr(state, "yaw_rate_degs", 0.0) or 0.0)
        quiet_for_commit = (abs(bank) < 8.0 and abs(pitch_r) < 5.0
                            and abs(roll_r) < 5.0 and abs(yaw_r) < 5.0)
        rate = (18.0 if quiet_for_commit else 0.0)             if last_coll >= commit_coll else 8.0
        opening = min(target, last_coll + rate * dt)
        coll = opening if target > last_coll else target
        rpm = _rotor_rpm(state)
        if rpm is not None and rpm > 1.0:
            if rpm < 95.0:
                # Rotor speed is the lift budget. If the lever outruns the
                # engines, back the pitch off rather than drilling Nr into
                # the band where tail-rotor authority disappears.
                coll = min(coll, max(5.0, last_coll - 18.0 * dt))
            elif rpm < 98.0:
                # Transient pull-in droop is normal; hold pitch there and
                # let the scheduled throttle/governor catch up instead of
                # continuing to load a slowing rotor.
                coll = min(coll, last_coll)
        # Tail-rotor thrust is a lateral force as well as an anti-torque
        # moment. The live S76 began sliding as soon as the collective
        # unloaded the skids, long before weight-off; zero lateral cyclic
        # is therefore not hover equilibrium. Positive lateral cyclic rolls
        # right, so rightward drift and right bank require negative
        # correction.
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        track = float(getattr(state, "track_true", hdg) or hdg)
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        rel_track = math.radians(_heading_error(track, hdg))
        forward = gs * math.cos(rel_track) if gs > 0.3 else 0.0
        sideways = gs * math.sin(rel_track) if gs > 0.3 else 0.0
        bank = float(getattr(state, "bank_deg", 0.0) or 0.0)
        light_contact = not airborne or height < 1.0
        if light_contact:
            # Wheels roll. On a wheeled machine the first unloading of the
            # gear is fore-aft rolling at a fraction of a knot -- exactly
            # what the wheels are for -- and the live S76 sat for twenty
            # minutes in a war with this reject: the lever opened, the
            # wheels rolled half a knot forward, the reject slammed the
            # lever back to twenty, friction stopped the roll, repeat
            # forever. Sideways motion is a different matter on any gear:
            # it pivots the machine into a rollover whether the contact
            # points slide or roll.
            skating = (abs(sideways) > 0.4) if self._is_wheeled() \
                else (gs > 0.5)
            if abs(bank) > 10.0:
                # A helicopter rolling onto one wheel is not flown off by
                # more pitch: the pilot lowers the lever gently and puts
                # the attitude back first. The live S76's fifteen-degree
                # wheel contact was held open by the ramp until the machine
                # slid sideways into the airfield boundary.
                coll = min(coll, max(5.0, last_coll - 8.0 * dt))
            elif abs(bank) > 4.0 or skating:
                # A small skid as the machine comes light is for the cyclic
                # and pedals to answer while the pull continues. Chopping or
                # even pausing the lever there leaves the helicopter in the
                # frictionless band: enough thrust to keep sliding, not
                # enough to fly. Only a runaway slide or bank costs power.
                if skating:
                    # A skid at partial pitch is not a reason to stop the
                    # pull. Pausing there is the worst of both worlds: the
                    # rotor has unloaded enough weight for the skid to keep
                    # sliding, but not enough lift for the helicopter to fly
                    # out of it. The cyclic answers the drift while the pull
                    # continues through the frictionless band; only runaway
                    # translation or rollover evidence costs power.
                    runaway = gs > 6.0 or abs(bank) > 8.0
                    if runaway:
                        coll = min(coll, max(20.0, last_coll - 8.0 * dt))
                    if now - float(getattr(self, "_skate_log_at", 0.0) or 0.0) > 0.5:
                        self._skate_log_at = now
                        log.info("deck skate reject: gs %.2f side %.2f bank %.1f coll %.1f",
                                 gs, sideways, bank, coll)
                else:
                    coll = min(coll, last_coll + 3.0 * dt)
        self._lift_coll = coll
        self._lift_coll_at = now
        self._collective(coll)
        lat_axis = self._lateral_trim_axis(state)
        # The correction cannot be conditional on the lever being well open:
        # the live S76 rolled to fifteen degrees while the attitude governor
        # had quite properly held the lever low, so the gate then removed the
        # one input that could have put the bank back. Low collective makes
        # the cyclic less effective, not irrelevant.
        pedal_now = float(getattr(self, "_yaw_dbg", (0, 0, 0, 0, 0))[1])
        roll_rate_now = float(getattr(state, "roll_rate_degs", 0.0) or 0.0)
        # The rejection logic above keeps a skate from becoming a liftoff;
        # it is not a substitute for cyclic. Fifteen degrees of bank needs a
        # decisive input even at low collective, but rate damping keeps that
        # authority from pumping the roll while the skids still react against
        # it. The deck cap stays well below full lateral travel.
        # The lateral channel gets the pitch channel's cure, validated in
        # the same series, with the refinement the S76's gear-trap history
        # teaches: the positional bank correction is legitimate exactly as
        # long as the gear firmly constrains the airframe -- a machine
        # resting banked on its gear is not a pendulum, and the correction
        # there is what unloads the skids. As the rotor carries the weight
        # the pendulum frees, and the same correction becomes the swing
        # injector: crash fifteen is twenty degrees of bank in the first
        # airborne instant, the lateral pendulum released wound-up. Fade
        # the positional term out across the pull; what remains at liftoff
        # is the drift answer (the channel that actually matters), the
        # tail-rotor-thrust compensation, and hard rate damping.
        gear_hold = max(0.0, min(1.0, (50.0 - coll) / 20.0))
        # The fade does not reach zero: rate damping cannot correct a slow
        # drift by construction -- it answers rates, and a drift of
        # three-quarters of a degree per second is no rate at all. Crash
        # twenty-six is exactly that: nineteen seconds of near-zero rate
        # while the bank slid monotonically to thirteen degrees, the
        # weight-off catching the machine mid-drift. A gentle positional
        # leak -- one seventh of the constrained-gain -- is slow enough
        # never to pump the pendulum and present enough that the drift
        # finds an equilibrium in single digits.
        leak = 420.0 * gear_hold + 60.0 * (1.0 - gear_hold)
        lat_axis += int(_clamp(
            pedal_now * 0.25 - bank * leak - sideways * 700.0
            - roll_rate_now * 120.0,
            -4500.0, 4500.0))
        if not afcs_hover:
            # Lateral cyclic cannot wait for weight-off: tail-rotor thrust
            # unloads one side first, and the live S76 rolled fifteen degrees
            # onto a wheel while the computed correction sat unused. The
            # longitudinal channel likewise cannot wait for the wheels to
            # leave: flapback is already pitching the rotor back as the
            # skids unload, and a post hoc saturated correction cannot catch
            # a rotation that begins inside the first second. A pilot lifts
            # with a little forward cyclic and increases it if the nose
            # starts up; do the same while the gear is still there to react
            # against. Positive longitudinal cyclic is aft/nose-up, so the
            # preload is negative.
            pitch_now = float(getattr(state, "pitch_deg", 0.0) or 0.0)
            pitch_rate_now = float(getattr(state, "pitch_rate_degs", 0.0) or 0.0)
            # The fuselage's number is not the rotor disc's: a low-tail
            # skid geometry rests nose-up on the deck, and correcting the
            # raw pitch to zero spends most of the stick fighting the
            # airframe's own posture rather than the flapback. The
            # reference is the resting attitude measured while the lever
            # is still flat -- what the skids alone hold -- and the
            # correction is for departure from it.
            if coll < 25.0 and gs < 0.5:
                rest = getattr(self, "_deck_pitch", None)
                if rest is None:
                    self._deck_pitch = pitch_now
                else:
                    self._deck_pitch = rest + (pitch_now - rest) * 0.05
            deck_pitch = float(getattr(self, "_deck_pitch", 0.0) or 0.0)
            pitch_off = pitch_now - deck_pitch
            # The pivot answer is proportional feedforward, not a bigger
            # static preload: as thrust builds, the rotor lifts ahead of
            # the aft skid contact and the fuselage pivots nose-up -- the
            # live R22 rotated twenty-one degrees in 1.2 seconds on the
            # skids. Forward tilt puts a horizontal thrust component ahead
            # of the pivot, the nose-down moment that answers it; but a
            # fixed large preload is pure horizontal push on every skids
            # that does not pivot, and the plant shows the skate it makes.
            # Scale the answer with the rotation actually measured, so it
            # arrives in the first degrees rather than after saturation.
            pivot = max(0.0, pitch_off - 1.5)
            # A small static hand is enough for the clean case; the rest
            # must be measured pivot response. Sixteen hundred units was
            # not a little forward cyclic on the light R22: it was a
            # horizontal thrust component the loaded skids could not
            # answer, and every capture opened already diving and
            # translating forward. The pivot-proportional term remains
            # the large authority when flapback is real.
            preload = -(400.0 + 700.0 * min(7.0, pivot)) \
                * max(0.0, min(1.0, (coll - 20.0) / 35.0))
            # Forward preload is only there to pre-empt flapback in a clean
            # vertical liftoff. Once the airframe is already sliding, that
            # same nose-down stick is a horizontal thrust component and feeds
            # the skate; fade it out and then use aft cyclic against the
            # motion itself.
            preload *= max(0.0, 1.0 - gs / 2.0)
            # The forward stop is the whole authority against flapback:
            # the live R22 sat ninety seconds at +15 degrees with the
            # stick pinned on the old -3200 clamp -- twenty per cent of
            # the travel against a low-tail skid geometry the rotor
            # leverage is pitching over -- and the nose never came. The
            # stop is not a safety feature: the rate damping above is
            # what keeps the travel from pumping, and a helicopter whose
            # answer to saturated forward stick is eventually correct
            # needs the stick. Aft stays narrower because the deck never
            # wants the nose higher.
            # No positional correction of a nose-up rotation: that is the
            # pendulum finding its hang -- the step-response measured it
            # stable at sixteen degrees with zero input, and correcting it
            # through the pull winds the pendulum up like a spring. The
            # asymmetry matters: the same freedom cannot apply nose-DOWN
            # of the deck reference. That is not the hang; it is the
            # forward preload winning, and in the live R22 it put the nose
            # sixteen degrees down before the first capture sample. The
            # forward speed that dive bought then had to be flared out,
            # which is where the zoom climb came from. Correct only the
            # unsafe side of the reference.
            nose_down = max(0.0, -pitch_off)
            long_axis = int(_clamp(
                preload + forward * 350.0
                + nose_down * 300.0
                - pitch_rate_now * 120.0,
                -9000.0, 2400.0))
            self._deck_long_axis = long_axis
            self._direct_longitudinal(long_axis)
            self._direct_lateral(lat_axis)
            self._hold_deck_heading(state, damp_only=True)
        self._govern_deck_throttle(state)
        self._apply_envelope_guard(state)


__all__ = ["RotorcraftFlight", "HELI_THROTTLE_SET", "STAGES"]
