"""Autonomous flight for rotorcraft: the helicopter's own controller.

:class:`~meridianatc.atc.autonomous.AutonomousFlight` delegates to this when the
aeroplane in the sim is a helicopter (``aircraft_class.HELICOPTER``). It is
a separate controller rather than more branches in the fixed-wing one because
a rotorcraft is flown differently in every phase: there is no takeoff roll,
no rotation, no flaps or gear, and the "autopilot" is the pilot's own hands
on the cyclic, the collective and the pedals.

**IFR and VFR.** The rotorcraft machine does not borrow the fixed-wing
runway/ILS phases: a helicopter flies direct or vectored legs to its landing
spot. It still honours the same IFR clearance, readback, assigned-heading,
altitude and speed contract as any other aircraft, and it waits for the
departure and landing clearances a controlled field owes it. Where nobody
issues clearances, the radio announcement is the release, exactly as in the
fixed-wing machine.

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

import logging
import math
import time
from dataclasses import dataclass, replace

from ..sim.source import SimConnectSource
from ..sim.state import combustion
from .aircraft_class import HELICOPTER
from .autonomous import AutonomousPhase
from .autonomous._shared import _gs_band, _nws_fade
from .powerplant import limits_for
from .session import Phase
from .vspeeds import speeds_for

log = logging.getLogger(__name__)

# --- the axes -------------------------------------------------------------
# MSFS 2024 helicopter key events (SDK "Helicopter Specific Events"). The
# collective and the tail rotor take 0..16384; the cyclics and the steering
# axis take -16384..16384. ``_send`` masks to a DWORD, which is the
# two's-complement form SimConnect expects for the signed axes.
AXIS_MAX = 16384
COLLECTIVE_SET = b"AXIS_COLLECTIVE_SET"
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
ENGINE_START = b"ENGINE_AUTO_START"
ENGINE_STOP = b"ENGINE_AUTO_SHUTDOWN"

# --- the flight, conservatively -------------------------------------------
# UNVERIFIED everywhere: chosen inside the light singles' envelopes the
# FLIGHT Checklist profiles fly (H125, Bell 407, EC135, UH-1H).
HOVER_AGL_FT = 30.0            # the check hover, and the departure hover
TRANSITION_KT = 40.0           # out of ground effect, through the H-V curve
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
ROTOR_BRAKE_BELOW_PCT = 40.0   # apply the rotor brake under this, where fitted


def _engines_lit(state) -> bool:
    """Every reported engine combusting -- a twin (B412, S76, A139,
    A109) is only 'started' with both lit; a model that reports no
    count is judged on the engine-one flag alone, as before."""
    count = int(getattr(state, "engine_count", 0) or 0)
    flags = [getattr(state, "engines_running", None)] + [
        getattr(state, f"eng{i}_combustion", None)
        for i in range(2, count + 1)]
    seen = [f for f in flags if f is not None]
    return bool(seen) and all(seen)


def _engines_turning(state) -> bool:
    """Any combustion flag still up -- 'still turning' for the rotor
    brake and the cool-down, where a single flag misses the twin's
    number two."""
    return any(bool(f) for f in combustion(state))

# --- the controllers ------------------------------------------------------
# Collective: feet of altitude error per per-cent of collective, and the
# vertical-speed damping. UNVERIFIED gains; the clamps are the protection.
COLL_KP_PER_FT = 0.12          # per cent collective per foot of error
COLL_KD_PER_FPM = 0.04         # per cent collective per fpm of sink/climb
COLL_TRIM_PCT = 55.0           # the hover collective, guessed then adapted
COLL_ADAPT = 0.002             # how fast the trim learns, per second
# Cyclic longitudinal: axis units per knot of airspeed error. Positive
# axis is aft cyclic (nose up), as on the elevator; on MSFS the axis
# sign is UNVERIFIED against a live model.
CYCLIC_KT_PER_AXIS = 30.0
CYCLIC_MAX = 6000              # about a third of full deflection
# Pedals/steering: axis units per degree of heading error.
PEDAL_DEG_PER_AXIS = 8.0
PEDAL_MAX = 5000
# The trim the cyclic starts from each regime, in axis units: a little
# forward to fly, centred to hover.
CYCLIC_TRIM_AIRBORNE = -1500
CYCLIC_TRIM_HOVER = 0
# How hard the engines are asked for in the air: the helicopter throttle
# event, 0..16384, full for takeoff and climb, governed in cruise.
THROTTLE_CLIMB = AXIS_MAX
THROTTLE_CRUISE = int(AXIS_MAX * 0.75)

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


def _heli_profile(cruise_tas: float, approach_ias: float, roc_fpm: float,
                  ceiling_ft: float, low_g: float = 0.2,
                  auto_kt: float = 0.0,
                  auto_flare_ft: float = 40.0,
                  vne_kt: float = 0.0) -> HeliProfile:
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
    return HeliProfile(
        ias_cruise_kt=cruise,
        ias_approach_kt=approach,
        climb_vs_fpm=climb,
        max_vs_fpm=min(climb * 1.5, 2000.0),
        max_ias_kt=(vne_kt or min(cruise + 30.0, 160.0)),
        ceiling_ft=ceiling_ft,
        transition_kt=clamp(cruise * 0.4, 30.0, 60.0),
        landing_vs_fpm=-clamp(roc_fpm * 0.3, 200.0, 400.0),
        low_g=low_g, auto_kt=auto_kt, auto_flare_ft=auto_flare_ft)


DEFAULT_HELI_PROFILE = HeliProfile(
    ias_cruise_kt=80.0, ias_approach_kt=60.0, climb_vs_fpm=CLIMB_VS_FPM,
    max_vs_fpm=MAX_VS_FPM, max_ias_kt=MAX_IAS_KT, ceiling_ft=CRUISE_CAP_FT,
    transition_kt=TRANSITION_KT, landing_vs_fpm=LANDING_VS_FPM)

# Keyed by the type code the session carries; where MeridianATC's code is not
# the database's, the row is the nearest equivalent (B430 stands in for
# the AS350 family, EC35 for the EC130/135/145 family, B412 for the
# medium twins, AS32 for the Super Puma). UNVERIFIED mappings.
_HELI_PROFILES: dict[str, HeliProfile] = {
    # Robinson R44: piston, 110 kt, 1,000 fpm. Teetering rotor. The POH's
    # autorotation speed is ~65 KIAS with the flare at about 40 ft.
    "R44": _heli_profile(110, 80, 1000, 14000, low_g=0.4,
                         auto_kt=65.0, auto_flare_ft=40.0, vne_kt=130.0),
    # Robinson R22 Beta II: X-Plane 12's native rotorcraft. ~96 KIAS
    # cruise, VNE 102 KIAS, ~1,000 fpm, teetering rotor; the RFM's
    # autorotation window centres on ~70 KIAS with the flare at 40 ft.
    "R22": _heli_profile(96, 55, 1000, 14000, low_g=0.4,
                         auto_kt=70.0, auto_flare_ft=40.0, vne_kt=102.0),
    # Airbus H125 / Leonardo H125 and the AS350 family via Bell 430.
    "H125": _heli_profile(130, 60, 1400, 14600, auto_kt=65.0,
                          vne_kt=155.0),
    "B407": _heli_profile(130, 60, 1400, 14600, auto_kt=65.0,
                          vne_kt=140.0),
    "R66": _heli_profile(130, 60, 1400, 14600, low_g=0.4, auto_kt=65.0,
                         vne_kt=140.0),
    # Leonardo H145 / EC145 via the EC135 row.
    "H145": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0,
                          vne_kt=145.0),
    # Airbus H160 has no database row; EC35 is its closest published kin.
    "H160": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0,
                          vne_kt=150.0),
    # Eurocopter EC130/135/145 family.
    "EC30": _heli_profile(135, 90, 1500, 20000, vne_kt=145.0),
    "EC35": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0,
                          vne_kt=145.0),
    "EC45": _heli_profile(135, 90, 1500, 20000, auto_flare_ft=75.0,
                          vne_kt=145.0),
    # Airbus AS365 Dauphin via the medium-twin row.
    "AS50": _heli_profile(125, 60, 1300, 20000, auto_flare_ft=75.0,
                          vne_kt=145.0),
    # Bell 206 light single. Teetering rotor; the auto speed is inside
    # the 52-75 KIAS window the RFM draws.
    "B06": _heli_profile(120, 80, 1350, 13500, low_g=0.4, auto_kt=60.0,
                         vne_kt=130.0),
    # Bell 412 / Agusta A139 medium twin. The 412 is also teetering.
    "A139": _heli_profile(125, 60, 1300, 20000, auto_flare_ft=75.0,
                          vne_kt=140.0),
    "B412": _heli_profile(125, 60, 1300, 20000, low_g=0.4,
                          auto_flare_ft=75.0, vne_kt=140.0),
    # Sikorsky S-76 medium-lift twin.
    "S76": _heli_profile(150, 60, 1800, 13800, auto_flare_ft=75.0,
                        vne_kt=155.0),
    # Leonardo AW109 light-medium twin.
    "A109": _heli_profile(140, 100, 1900, 19600, vne_kt=168.0),
    # Airbus AS332 Super Puma heavy twin.
    "AS32": _heli_profile(140, 90, 1500, 17000, auto_flare_ft=75.0,
                          vne_kt=150.0),
    # Bell UH-1 utility single. Teetering rotor; the book's auto entry
    # is 75-90 KIAS.
    "UH1": _heli_profile(110, 60, 1755, 19000, low_g=0.4,
                         auto_kt=75.0, auto_flare_ft=60.0,
                         vne_kt=124.0),
}


def heli_profile_for(type_code: str) -> HeliProfile:
    """The envelope for this rotorcraft, or the conservative default."""
    return _HELI_PROFILES.get((type_code or "").strip().upper(),
                              DEFAULT_HELI_PROFILE)


# The internal machine. The owner-visible phase (AutonomousPhase) is a
# coarser view of the same flight.
STAGES = ("preflight", "clearance", "start", "hover", "departure",
          "climb", "cruise", "descent", "approach", "landing", "shutdown", "done",
          "autorotate")

# stage -> the AutonomousPhase the rest of the program sees
_STAGE_PHASE = {
    "preflight": AutonomousPhase.PREFLIGHT,
    "clearance": AutonomousPhase.REQUEST_CLEARANCE,
    "start": AutonomousPhase.PREFLIGHT,
    # Hover is the rotorcraft's pre-departure hold: the owner-visible
    # HOLDING_SHORT phase is what makes the shared radio worker call
    # "ready for departure" instead of repeatedly asking for taxi.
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
    """Flip the longitudinal cyclic's sign when the axis answers
    backwards.

    The same scheme as the pedal check: aft cyclic is a positive axis
    and raises the nose, so a sustained demand answered by the opposite
    pitch rate is the inverted-axis model -- the UNVERIFIED cyclic sign
    made self-correcting, the way the pedal's already is.
    """
    prev = getattr(self, "_cyc_demand", None)
    prev_pitch = getattr(self, "_cyc_pitch", None)
    prev_at = getattr(self, "_cyc_at", 0.0)
    now = time.monotonic()
    streak = getattr(self, "_cyc_streak", 0)
    streak = streak + 1 if prev and (demand > 0) == (prev > 0) else 0
    self._cyc_streak = streak
    self._cyc_demand = demand
    self._cyc_pitch = pitch_deg
    self._cyc_at = now
    if prev is None or prev_pitch is None or not prev_at:
        return
    dt = now - prev_at
    if dt <= 0.5:
        return
    rate = (pitch_deg - prev_pitch) / dt
    if abs(prev) < CYCLIC_MAX * 0.3 or abs(rate) < 1.5 or streak < 3:
        return
    votes = getattr(self, "_cyclic_votes", 0)
    votes += 1 if (rate > 0.0) == (prev > 0) else -1
    adapt = getattr(self, "_adapt", None)
    if votes <= -5:
        self._cyclic_flip = not getattr(self, "_cyclic_flip", False)
        votes = 3
        log.warning("cyclic axis answers backwards on this model; "
                    "cyclic sign flipped")
        if adapt is not None:
            adapt.set("cyclic.flip", 1.0 if self._cyclic_flip else 0.0)
            # The same verdict the pedals bank immediately.
            from . import adaptation
            adaptation.save(force=True)
    self._cyclic_votes = votes
    if adapt is not None:
        adapt.learn_votes("cyclic", votes)


#: The yaw figure the tuned gains assume a full pedal buys: the store
#: learns the real one per speed band, and the demand is scaled against
#: it -- a model answering at half the assumed bite gets twice the ask.
PEDAL_AUTH_NOMINAL = 45.0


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
    streak = getattr(self, "_demand_streak", 0)
    streak = streak + 1 if prev and (demand > 0) == (prev > 0) else 0
    self._demand_streak = streak
    self._pedal_demand = demand
    self._pedal_hdg = hdg
    self._pedal_at = now
    if prev is None or prev_hdg is None or not prev_at:
        return
    dt = now - prev_at
    if dt <= 0.5:
        return
    rate = _heading_error(hdg, prev_hdg) / dt
    # Gain autoadjust, the way the fixed-wing steering learns it: the
    # yaw a full pedal buys on this model, kept per speed band -- the
    # tail rotor's answer in a hover is not its answer at eighty
    # knots, and the wheel's on a runway taxi is neither's.
    if abs(prev) >= PEDAL_MAX * 0.15 and abs(rate) >= 3.0:
        sample = abs(rate) / (abs(prev) / PEDAL_MAX)
        if 5.0 <= sample <= 300.0:
            band = _gs_band(gs)
            bands = getattr(self, "_pedal_authority_b", None)
            if bands is None:
                bands = self._pedal_authority_b = {}
            learned = bands.get(band, 0.0)
            bands[band] = sample if learned <= 0.0 \
                else 0.5 * learned + 0.5 * sample
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                adapt.learn(f"pedals.authority.{band}",
                            bands[band], blend=0.5)
                adapt.learn("pedals.authority", bands[band], blend=0.5)
    # The direction the samples never see: a demand answered by much
    # less rate than the figure predicts means the figure flatters the
    # model, and every ask scaled against it stays a whisper. Weak is
    # counted the fixed-wing way -- only while the answer is absent or
    # opposing, never while it swings the demand's own way, so a hunt
    # crossing zero cannot pass for the shortfall it causes.
    est = _pedal_authority_at(self, gs)
    if abs(prev) >= PEDAL_MAX * 0.15 \
            and abs(rate) < 0.30 * (abs(prev) / PEDAL_MAX) * est \
            and (rate * prev <= 0.0 or abs(rate) <= 0.5):
        weak = getattr(self, "_weak_streak", 0) + 1
    else:
        weak = 0
    self._weak_streak = weak
    if weak >= 6:
        self._weak_streak = 0
        band = _gs_band(gs)
        bands = getattr(self, "_pedal_authority_b", None)
        if bands is not None and bands.get(band, 0.0) > 0.0:
            bands[band] = max(5.0, bands[band] * 0.85)
            learned = bands[band]
        else:
            learned = max(5.0, getattr(
                self, "_pedal_authority", 0.0) * 0.85 or PEDAL_AUTH_NOMINAL)
        self._pedal_authority = learned
        adapt = getattr(self, "_adapt", None)
        if adapt is not None:
            adapt.learn(f"pedals.authority.{band}", learned, blend=0.5)
            adapt.learn("pedals.authority", learned, blend=0.5)
    if abs(prev) < PEDAL_MAX * 0.3 or abs(rate) < 5.0 or streak < 3:
        return
    votes = getattr(self, "_pedal_votes", 0)
    votes += 1 if (rate > 0.0) == (prev > 0) else -1
    adapt = getattr(self, "_adapt", None)
    if votes <= -5:
        self._pedal_flip = not getattr(self, "_pedal_flip", False)
        votes = 3
        log.warning("pedal axis answers backwards on this model; "
                    "pedal sign flipped")
        if adapt is not None:
            adapt.set("pedals.flip", 1.0 if self._pedal_flip else 0.0)
            # The same verdict the fixed wing banks immediately: a
            # polarity that dies with a crash is re-learned by flying
            # backwards first.
            from . import adaptation
            adaptation.save(force=True)
    self._pedal_votes = votes
    if adapt is not None:
        adapt.learn_votes("pedals", votes)


def _committed_error(err: float, commit: int) -> tuple[float, int]:
    """A near-reversal committed to one side.

    At ~180 degrees of heading error the shortest way round flips on a
    degree of wobble, and a pedal loop free to re-pick yaws the machine
    left, then right, then left again around the point instead of
    through it -- the same pivot the fixed-wing steering showed on the
    apron. Once the error is genuinely big the side it first showed is
    kept until the turn is mostly made; the caller holds the commit in
    its own state between ticks.
    """
    if commit and abs(err) < 60.0:
        commit = 0
    if not commit and abs(err) > 150.0:
        commit = 1 if err > 0.0 else -1
    if commit:
        err = commit * max(60.0, abs(err))
    return err, commit


@dataclass
class HeliState:
    """What the rotorcraft controller remembers between ticks."""

    stage: str = "preflight"
    stage_entered_at: float = 0.0
    # What the flight is for.
    dest_lat: float = 0.0
    dest_lon: float = 0.0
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
    cyclic_trim: float = CYCLIC_TRIM_AIRBORNE
    last_agl_ft: float = 0.0
    last_ias_kt: float = 0.0
    # One-shots.
    systems_sent: bool = False
    start_sent: bool = False
    start_asked_at: float = 0.0
    gov_sent: bool = False
    rotor_brake_sent: bool = False
    shutdown_sent: bool = False
    # IFR was seen and downgraded, once.
    ifr_downgraded: bool = False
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
        # The type's published engine/rotor limits (atc.powerplant):
        # class-pattern figures until begin() resolves the real type.
        self._limits = limits_for("", HELICOPTER)
        self._transitioned_owner = ""
        self._last_tick = 0.0
        # The closed-loop axes follow the same switch as the fixed-wing
        # ones: immersion.autonomous_pid off returns every channel to the
        # open-loop constants above.
        self._gains = None
        self._pids: dict = {}
        # The airframe's learned store, shared with the owner: the
        # collective trim and pedal polarity a previous flight measured
        # are this one's starting figures.
        self._adapt = getattr(owner, "_adapt", None)
        self._tq_warned = False
        self._nr_warned = ""
        self._weather_track = None
        self._governor = None
        self._governor_at = 0.0
        self._governor_fault = ""
        # The situation loop runs faster than a pilot's hand can; the
        # controls are closed-loop, so a few passes a second is plenty and
        # every pass is a SimConnect round trip.
        self.TICK_S = 0.25

    @property
    def _use_pids(self) -> bool:
        """The owner's switch, read live."""
        return bool(getattr(self.owner, "_use_pids", True))

    def _pid(self, channel: str):
        """The loop on one axis, made on first use, gains the type's."""
        pids = getattr(self, "_pids", None)
        if pids is None:
            pids = self._pids = {}
        pid = pids.get(channel)
        if pid is None:
            if getattr(self, "_gains", None) is None:
                from .control_gains import rotor_gains
                code = getattr(getattr(self.session, "aircraft", None),
                               "type_code", "") or ""
                self._gains = rotor_gains(code)
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                from .adaptation import AdaptivePid
                pid = AdaptivePid(channel, adapt,
                                  getattr(self._gains, channel))
            else:
                from .control import Pid
                pid = Pid(getattr(self._gains, channel))
            pids[channel] = pid
        return pid

    # -- plumbing ---------------------------------------------------------

    def _send(self, name: bytes, value: int) -> bool:
        return self.owner._send_event(name, value)

    def _emit(self, kind: str, text: str, key: str = "") -> None:
        self.owner._emit(kind, text, key=key)

    def _goto(self, stage: str) -> None:
        self.state.stage = stage
        self._land_hdg = None
        self._spot_best_m = 1e9
        self._side_want_kt = 0.0
        if stage != "landing":
            self._spot_nearest_nm = 99.0
        self.state.stage_entered_at = time.monotonic()
        for pid in getattr(self, "_pids", {}).values():
            pid.reset()
        shown = _STAGE_PHASE.get(stage)
        if shown is not None and shown != self.owner.state.phase:
            self.owner._transition(shown)
        log.info("rotorcraft stage: %s", stage)

    def _checklist(self, name: str) -> None:
        """Request a card through the owner's single checklist sequencer.

        Rotorcraft used to duplicate the fixed-wing request/defer logic here,
        and the copies had already drifted. The owner owns challenge-response
        ordering, deferral and completion tracking for every aircraft class.
        """
        request = getattr(self.owner, "_run_checklist_for_phase", None)
        if request is not None:
            request(name)
            return
        # Reduced harnesses construct RotorcraftFlight without the full
        # owner. Preserve the direct-runner behaviour there rather than
        # making every control-law test build the whole FO.
        done = self.owner.state.checklists_completed
        if name in done:
            return
        runner = self.crew.checklists
        if runner is not None:
            runner.start(name)
        done.add(name)

    def _elapsed(self) -> float:
        return time.monotonic() - self.state.stage_entered_at

    def handoff(self) -> None:
        """The owner's disengage: the controls to neutral.

        Cyclic and pedals centre; the collective and throttle are left
        where the last tick put them -- sending the collective to zero in
        the air would be a command, not a release.
        """
        try:
            self._send(CYCLIC_LONG_SET, 0)
            self._send(CYCLIC_LAT_SET, 0)
            self._send(PEDAL_SET, 0)
            self._send(TAIL_ROTOR_SET, 0)
            self._send(STEERING_SET, 0)
        except Exception:
            log.debug("rotorcraft handoff raised", exc_info=True)

    # -- entry ------------------------------------------------------------

    def begin(self, session) -> None:
        """A new leg (or a chained one): everything is re-planned."""
        self.session = session
        self.state = HeliState()
        self._final_announced = False
        # What this airframe has taught before is the leg's starting
        # figure: the hover collective the last flight converged to,
        # and the pedal polarity it was measured to have.
        self._adapt = getattr(self.owner, "_adapt", None)
        adapt = getattr(self, "_adapt", None)
        if adapt is not None and getattr(adapt, "enabled", False):
            self.state.coll_trim = adapt.value(
                "coll_trim", COLL_TRIM_PCT)
            self.state.coll_trim_cruise = adapt.value(
                "coll.trim.cruise", self.state.coll_trim)
            self.state.cyclic_trim = adapt.value(
                "cyclic.trim", CYCLIC_TRIM_AIRBORNE)
            self._pedal_flip = adapt.value("pedals.flip", 0.0) > 0.5
            # A flip stored by a SimConnect session predates the axis
            # values being turned round at the wire -- it is the wire's
            # old mistake, not this model's wiring.
            if self._pedal_flip and isinstance(
                    getattr(self.owner, "sim", None), SimConnectSource):
                self._pedal_flip = False
            self._pedal_votes = int(adapt.signs.get("pedals", 0))
            self._cyclic_flip = adapt.value("cyclic.flip", 0.0) > 0.5
            self._cyclic_votes = int(adapt.signs.get("cyclic", 0))
            self._pedal_authority_b = {
                i: v for i in range(6)
                if (v := adapt.value(f"pedals.authority.{i}", 0.0)) > 0.0}
            # Bands with no evidence yet read the figure a whole-speed
            # measurement left behind.
            self._pedal_authority = adapt.value("pedals.authority", 0.0)
        else:
            self._pedal_flip = False
            self._pedal_votes = 0
            self._pedal_authority_b = {}
            self._pedal_authority = 0.0
            self._cyclic_flip = False
            self._cyclic_votes = 0
        # The type's own envelope where the table knows it -- an R44 and
        # an S-76 do not share a transition speed or a ceiling.
        self._profile = heli_profile_for(
            getattr(session.aircraft, "type_code", ""))
        # The published ceilings this leg's protections compare against:
        # torque and rotor RPM where the model reports them.
        self._limits = limits_for(
            getattr(session.aircraft, "type_code", ""), HELICOPTER)
        self._governor = None
        self._governor_at = 0.0
        self._governor_fault = ""
        self._tq_warned = False
        self._nr_warned = ""
        dest = session.destination
        if dest is not None:
            self.state.dest_lat = dest.lat
            self.state.dest_lon = dest.lon
            self.state.dest_elev_ft = dest.elev_ft
            self.state.dest_ident = dest.ident
        cruise = session.cruise_altitude_ft or 3000.0
        ceiling = self._profile.ceiling_ft
        try:
            state_now = self.owner.get_state()
        except Exception:
            state_now = None
        if state_now is not None:
            # The airframe file beats the type table: X-Plane's
            # acf/_max_atc_alt_ft applies to rotorcraft too, and MSFS's
            # DESIGN CRUISE ALT is the operational altitude its own ATC
            # plans against where no certified-ceiling SimVar exists.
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
            # A model that declares its own barber pole or design Vc
            # narrows the type table's never-exceed speed. The table is
            # generic; the loaded model's red line is the airframe being
            # flown, on either simulator.
            model_vne = min((v for v in (
                float(getattr(state_now, "barber_pole_kt", 0.0) or 0.0),
                float(getattr(state_now, "design_vc_kt", 0.0) or 0.0),
                float(getattr(state_now, "max_indicated_kt", 0.0) or 0.0),
            ) if v > 0.0), default=0.0)
            if model_vne > 0.0:
                self._profile = replace(
                    self._profile,
                    max_ias_kt=min(self._profile.max_ias_kt, model_vne))
        # The circuit height is above the destination's ground, not a
        # share of the cruise level. A high field wins over the type's
        # ceiling figure here: clipping the circuit back to a lower cruise
        # altitude is how a 4,500-foot strip gets a 3,000-foot pattern --
        # underground. Where the filed level is lower than the circuit,
        # the climb's target is the circuit.
        self.state.pattern_alt_ft = max(
            self.state.dest_elev_ft + PATTERN_AGL_FT, 1500.0)
        self.state.cruise_alt_ft = max(
            min(cruise, ceiling), self.state.pattern_alt_ft)
        speeds = speeds_for(getattr(session.aircraft, "type_code", ""),
                            HELICOPTER)
        # The model's or the table's approach speed first, the type's own
        # envelope for the cruise it does not declare.
        self.state.ias_approach_kt = (
            float(speeds.vapp or 0.0) or self._profile.ias_approach_kt)
        self.state.ias_cruise_kt = self._profile.ias_cruise_kt
        self._goto("preflight")

    # -- the loop ---------------------------------------------------------

    def tick(self, state) -> None:
        """One pass of the flight, at whatever rate the situation loop runs."""
        if state is None or not getattr(state, "connected", False):
            return
        # The owner gave up (a timeout, an exception): hands off, whatever
        # stage this was in.
        if self.owner.state.phase == AutonomousPhase.ERROR:
            return
        now = time.monotonic()
        if now - self._last_tick < self.TICK_S:
            return
        self._last_tick = now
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

    # -- preflight and start ----------------------------------------------

    def _preflight(self, state) -> None:
        if self.session.destination is None:
            self.owner._set_error("no destination for the rotorcraft leg")
            return
        self._checklist("preflight")
        self._checklist("before_start")
        self._goto("clearance")

    def _clearance(self, state) -> None:
        """Collect the IFR clearance or controlled-field VFR release.

        This is the rotorcraft form of the fixed-wing REQUEST_CLEARANCE
        phase. The phase machine itself is not reused because its next
        step is pushback; the radio contract underneath it -- ask, wait,
        read back, self-announce where nobody clears -- is identical.
        """
        now = time.monotonic()
        owner = self.owner
        if self.session.destination is None:
            self._goto("start")
            return
        # The rules are decided by the same weather/operation logic as a
        # fixed-wing flight. A chained IFR plan remains IFR where the
        # operation requires it; a light helicopter in VMC may file VFR.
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
            # Nobody clears here: the transmission is the announcement,
            # and after it has had time on the frequency the departure is
            # the pilot's own under the rules being flown.
            if (owner.state.last_radio_at > 0.0
                    and now - owner.state.last_radio_at >= 12.0) \
                    or now - owner.state.phase_entered_at \
                    > owner.CLEARANCE_TIMEOUT:
                self._goto("start")
            return
        if owner.state.clearance_asked_at \
                and now - owner.state.clearance_asked_at \
                > owner.CLEARANCE_TIMEOUT:
            owner._phase_overdue(
                "clearance", now - owner.state.clearance_asked_at, 0.0,
                "Still waiting for the rotorcraft clearance; asking again")

    def _start(self, state) -> None:
        """Best-effort engine start: the generic events, then watch."""
        if not self._checklist_ready("preflight") \
                or not self._checklist_ready("before_start"):
            # The starter is not cranked through cards still being read.
            # Deferral in the shared runner starts them one after another;
            # this gate is what makes that ordering real.
            return
        if not self.state.systems_sent:
            self.state.systems_sent = True
            if not getattr(state, "battery_master", False):
                self._send(b"MASTER_BATTERY_SET", 1)
            if not getattr(state, "avionics_master", False):
                self._send(b"AVIONICS_MASTER_SET", 1)
        if not self.state.start_sent:
            self.state.start_sent = True
            self.state.start_asked_at = 0.0
            # The governor up for the start where the model has one; the
            # clutch is the model's own decision on most turbines, so it is
            # only touched if nothing is running after a while.
            self._send(ROTOR_GOV_SET, 1)
            self.state.gov_sent = True
            self._send(ENGINE_START, 1)
            self.state.start_asked_at = time.monotonic()
            self._emit("info", "Engine start requested (best effort)",
                       "autonomous.rotorcraft.start")
        elif not _engines_turning(state) \
                and time.monotonic() - getattr(
                    self.state, "start_asked_at", 0.0) > 30.0:
            # An autostart the model ignored the first time is asked
            # again on a clock -- the same patience the fixed-wing start
            # shows the cranks.
            self.state.start_asked_at = time.monotonic()
            self._send(ENGINE_START, 1)
        running = _engines_lit(state)
        rpm = float(getattr(state, "rotor_rpm_pct", 0.0) or 0.0)
        # Rotor RPM is published by some models and not others: where it is
        # 0 all flight, engines_running and the timeout carry the phase.
        rotor_ok = rpm >= ROTOR_MIN_PCT or (rpm == 0.0 and running)
        if running and rotor_ok:
            self._checklist("after_start")
            if self._checklist_ready("after_start"):
                self._goto("hover")
            return
        if self._elapsed() > START_TIMEOUT_S \
                and getattr(self, "_start_overdue_said", "") != "start":
            # No clock gives up on the light-off either: the cranks above
            # keep re-firing, and the slow start is said about once --
            # the model may need its own start event.
            self._start_overdue_said = "start"
            self._emit(
                "warning",
                "Rotorcraft engine start is taking a while; still trying "
                "(the model may need its own start event)",
                "autonomous.rotorcraft.overdue")

    # -- the flight --------------------------------------------------------

    def _checklist_ready(self, name: str) -> bool:
        """The owner's true-completion gate when present.

        Closed-loop unit harnesses exercise this machine without the full
        checklist crew; there the card is not a gate. In the real owner the
        method always exists and the fallback is never used.
        """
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
        try:
            if station is not None and self.owner.brain.issues_clearances(station):
                return False
        except Exception:
            pass
        if getattr(station, "position", "") not in (
                "CTAF", "UNICOM", "INFO", "AFIS", "RDO", ""):
            return False
        # The shared radio worker makes ordinary calls. A rotorcraft's
        # direct final is not necessarily shaped like the fixed-wing
        # circuit that worker recognizes, so short final is announced
        # here as well; at a field that clears nobody, that call is the
        # landing clearance, exactly as it is for the fixed-wing circuit.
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
        # The shared radio worker makes the call; a fixed minimum pause
        # then lets conflicting traffic answer before the pilot self-clears.
        owner_state = getattr(self.owner, "state", None)
        if owner_state is None:
            return False
        entered = float(getattr(owner_state, "phase_entered_at", 0.0) or 0.0)
        last_radio = float(getattr(owner_state, "last_radio_at",
                                   float("-inf")) or float("-inf"))
        elapsed = time.monotonic() - entered if entered > 0.0 else self._elapsed()
        # The full radio worker provides ``last_radio_at``. Reduced control
        # harnesses do not run radios at all; there the stage's own clock is
        # the only honest elapsed time, and the absent radio is not treated
        # as a controlled tower.
        radio_ready = last_radio >= entered if entered > 0.0 \
            else self._elapsed() >= 20.0
        if not radio_ready or elapsed < 20.0:
            return False
        if what == "departure":
            self.session.cleared_takeoff = True
            self.session.cleared_takeoff_at = time.monotonic()
            self._emit("info", "No tower on this frequency; departing after "
                       "self-announcement", "autonomous.rotorcraft.depart.broadcast")
        else:
            self.session.cleared_landing = True
            self._emit("info", "No landing clearance on this frequency; "
                       "landing after the final call",
                       "autonomous.rotorcraft.land.broadcast")
        return True

    def _departure_authorized(self, state) -> bool:
        """Whether the rotorcraft may lift: clearance/readback at a
        controlled field, or the self-announcement where nobody clears."""
        if getattr(self.session, "cleared_takeoff", False) \
                or getattr(self.session, "phase", None) in (
                    Phase.LINED_UP, Phase.TAKEOFF):
            return not self._readback_pending()
        return self._broadcast_release("departure")

    def _landing_authorized(self, state) -> bool:
        """Whether the rotorcraft may land: the tower's clearance or the
        broadcast-field equivalent. A controlled field's silence is not
        permission, even for a helicopter able to hover."""
        if getattr(self.session, "cleared_landing", False):
            return not self._readback_pending()
        return self._broadcast_release("landing")

    def _assigned_altitude(self, fallback: float) -> float:
        """Controller altitude where one stands, the aircraft's plan otherwise."""
        return float(getattr(self.session, "assigned_altitude_ft", 0.0)
                     or fallback)

    def _assigned_speed(self, fallback: float) -> float:
        """Controller speed where one stands, the profile speed otherwise."""
        return float(getattr(self.session, "assigned_speed_kt", 0.0)
                     or fallback)

    def _hover(self, state) -> None:
        """The start checks: hold the spot until the rotor is flight RPM
        and the clock says the pilot has looked."""
        self._hold_hover(state)
        rpm = float(getattr(state, "rotor_rpm_pct", 0.0) or 0.0)
        rotor_ok = rpm >= ROTOR_MIN_PCT or (rpm == 0.0 and self._elapsed() > 30.0)
        self._checklist("before_takeoff")
        ready = (rotor_ok and self._elapsed() > 8.0) or self._elapsed() > 120.0
        if not ready:
            return
        if not self._checklist_ready("before_takeoff"):
            # Rotor turning, flight controls centred, card still being
            # worked: the helicopter waits on the spot rather than lifting
            # through the unanswered items.
            return
        if not self._departure_authorized(state):
            # HOLDING_SHORT (the owner-visible phase above) is what drives
            # the shared radio worker's ready-for-departure call.
            return
        self._goto("departure")

    def _departure(self, state) -> None:
        """Transition through the H-V curve: accelerate at skid height in
        ground effect to the transition speed, *then* climb away.

        The old version climbed at the profile rate the whole way, which
        is the profile for a helicopter that is already flying -- a
        departing one accelerates level first. Where the type publishes
        a takeoff-power airspeed ceiling (the H125's 40 kt), the accel
        stays under it."""
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        prof = self._profile
        accel_to = min(prof.transition_kt,
                       self._limits.top_max_ias_kt or prof.transition_kt)
        # The gate to the climb is the accel target itself, not the
        # transition figure: a type whose takeoff-power ceiling sits
        # under the transition speed (the H125's 40 kt) accelerates to
        # its own number and climbs on what it has -- gating on the
        # transition speed would hold it level for ever.
        if ias < accel_to - 2.0:
            self._fly(state, agl_target=HOVER_AGL_FT,
                      ias_target=accel_to,
                      vs_target=0.0, throttle=THROTTLE_CLIMB)
        else:
            self._fly(state, agl_target=HOVER_AGL_FT + 20.0,
                      ias_target=prof.transition_kt,
                      vs_target=prof.climb_vs_fpm, throttle=THROTTLE_CLIMB)
        if agl > 100.0 and ias >= prof.transition_kt:
            self._checklist("after_takeoff")
            self._goto("climb")
        elif self._elapsed() > 90.0:
            # Never made the transition: something the controller
            # cannot see.
            self._overdue(state, "transition", "climb")

    def _climb(self, state) -> None:
        self._fly(state, agl_target=None,
                  alt_target=self._assigned_altitude(self.state.cruise_alt_ft),
                  ias_target=self._assigned_speed(self.state.ias_cruise_kt),
                  vs_target=self._profile.climb_vs_fpm,
                  throttle=THROTTLE_CLIMB)
        if (state.altitude_ft or 0.0) >= self.state.cruise_alt_ft - 150.0 \
                and abs(getattr(state, "vertical_speed_fpm", 0.0) or 0.0) < 200:
            self._goto("cruise")
        elif self._elapsed() > 900.0:
            self._overdue(state, "climb", "cruise")

    def _cruise(self, state) -> None:
        self._checklist("cruise")
        dist = self._distance_nm(state)
        if dist is not None and dist < 5.0:
            self._checklist("descent")
            self._goto("descent")
            return
        self._fly(state, agl_target=None,
                  alt_target=self._assigned_altitude(self.state.cruise_alt_ft),
                  ias_target=self._assigned_speed(self.state.ias_cruise_kt),
                  vs_target=0.0, throttle=THROTTLE_CRUISE)

    def _descent(self, state) -> None:
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        self._fly(state, agl_target=None,
                  alt_target=self._assigned_altitude(self.state.pattern_alt_ft),
                  ias_target=self._assigned_speed(self.state.ias_approach_kt),
                  vs_target=-self._profile.climb_vs_fpm,
                  throttle=THROTTLE_CRUISE)
        dist = self._distance_nm(state)
        if agl <= PATTERN_AGL_FT and (dist is None or dist < 3.0):
            self._checklist("approach")
            self._goto("approach")
        elif self._elapsed() > 900.0:
            self._overdue(state, "descent", "approach")

    def _approach(self, state) -> None:
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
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
        height = HOVER_AGL_FT + dist * APPROACH_FT_PER_NM
        on_the_line = height < PATTERN_AGL_FT
        # The speed a steady one-knot-a-second deceleration arrives at a
        # walk from: forty-five knots still in hand at two hundred feet,
        # the corner of the height-velocity curve, and off from there.
        from .trajectory import stopping_speed_kt
        speed = stopping_speed_kt(dist, final_kt=12.0, decel_kt_s=0.9167,
                                  cap_kt=self.state.ias_approach_kt)
        # The rate the line asks for at this groundspeed, never more
        # than the profile's descent onto a spot allows near the ground.
        vs = -gs * 101.3 * (APPROACH_FT_PER_NM / 6076.0) \
            if on_the_line else 0.0
        self._fly(state, agl_target=min(PATTERN_AGL_FT, height),
                  ias_target=speed, vs_target=max(vs, -700.0),
                  throttle=THROTTLE_CRUISE)
        nearest = min(getattr(self, "_spot_nearest_nm", dist), dist)
        self._spot_nearest_nm = nearest
        over = dist <= SPOT_NM and gs < 25.0
        # Gone past it low and slow: the landing is made here, a few
        # yards on, not after a pedal turn back at hover height.
        past = dist > nearest + 0.02 and nearest < 0.15 and agl < 150.0
        if over or past:
            self._checklist("before_landing")
            if not self._checklist_ready("before_landing") \
                    or not self._landing_authorized(state):
                # A helicopter's missed-approach equivalent at the spot is
                # a stable hover, not a runway go-around: hold the height
                # already reached (at least skid height) while the last
                # checklist item or the tower's clearance is outstanding.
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
            # Touchdown: collective down, cyclic and pedals centred, and the
            # aircraft's own brakes where it has them.
            self._collective(5.0)
            self._send(CYCLIC_LONG_SET, CYCLIC_TRIM_HOVER)
            self._send(CYCLIC_LAT_SET, 0)
            self._send(PEDAL_SET, 0)
            self._send(TAIL_ROTOR_SET, 0)
            self._send(STEERING_SET, 0)
            self._send(b"PARKING_BRAKE_SET", 1)
            self._checklist("after_landing")
            self._goto("shutdown")
            return
        # The heading the landing began on is the one it is finished
        # on: a bearing to a spot that is under the aircraft swings
        # through every point of the compass.
        if getattr(self, "_land_hdg", None) is None:
            self._land_hdg = float(
                getattr(state, "heading_true", 0.0) or 0.0) or 360.0
        # A helicopter is put down from a hover, not flown on at
        # approach speed: the forward speed comes off first, at hover
        # height, and only a helicopter that has stopped is let down.
        # The flare: the rate comes off under FLARE_AGL_FT so the skids
        # meet the ground rather than the airframe meeting it fast.
        moving = abs(self._forward_kt(state)) > 8.0
        ahead, right = self._spot_offset_m(state)
        off = math.hypot(ahead, right)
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
                      ias_target=_clamp(ahead * 0.15, -8.0, 15.0),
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
        """Whether every engine the sim reports has stopped, airborne."""
        if getattr(state, "on_ground", True):
            return False
        out, seen = self.owner._engines_out(state)
        count = int(getattr(state, "engine_count", 0) or 0)
        return out > 0 and out >= max(count, seen)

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
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if getattr(state, "on_ground", False):
            # Down: collective all the way, the rest centred, the leg over.
            self._collective(0.0)
            self._send(CYCLIC_LONG_SET, 0)
            self._send(CYCLIC_LAT_SET, 0)
            self._send(PEDAL_SET, 0)
            self._send(TAIL_ROTOR_SET, 0)
            self._checklist("after_landing")
            self._goto("shutdown")
            return
        self._throttle(0)
        flare_agl = self._profile.auto_flare_ft or FLARE_AGL_FT
        # The heights are the type's for its own rate of descent. One
        # coming down faster than that is given the time instead: two
        # seconds of flare, and half a second of pull, at the rate it
        # actually has -- a quarter-second tick at twenty-four feet a
        # second otherwise spends the whole flare in four passes.
        sink_fps = max(0.0, -float(
            getattr(state, "vertical_speed_fpm", 0.0) or 0.0)) / 60.0
        flare_agl = max(flare_agl, sink_fps * 2.0)
        pull_agl = max(10.0, sink_fps * 0.5)
        if agl > flare_agl:
            # Preserving the rotor: near-bottom collective, the type's
            # autorotation speed on the cyclic, pedals holding the track
            # to the spot.
            coll = 10.0
            if self._use_pids:
                # The rotor is the engine now: where the model reports
                # Nr, a governor trades collective against it -- droop
                # unloads the blades, a windmilling rotor takes pitch.
                # The target sits just above the type's power-off floor.
                rpm = float(getattr(state, "rotor_rpm_pct", 0.0) or 0.0)
                if rpm > 0.0:
                    nr_want = max(90.0,
                                  (self._limits.nr_auto_min_pct or 90.0)
                                  + 5.0)
                    coll += self._pid("rotor").update(rpm - nr_want)
            self._collective(coll)
            ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
            auto_kt = self._profile.auto_kt or self.state.ias_approach_kt
            err = auto_kt - ias
            if self._use_pids:
                axis = CYCLIC_TRIM_AIRBORNE - self._pid("cyclic") \
                    .update(err, measurement=ias)
            else:
                axis = CYCLIC_TRIM_AIRBORNE - CYCLIC_KT_PER_AXIS * err
            self._send(CYCLIC_LONG_SET,
                       int(_clamp(axis, -CYCLIC_MAX, CYCLIC_MAX)))
            self._send(CYCLIC_LAT_SET, self._lateral_trim_axis(state))
            want_hdg = self._desired_track(state)
            if want_hdg:
                err_h = _heading_error(
                    want_hdg, float(getattr(state, "heading_true", 0.0)
                                    or 0.0))
                err_h, self._turn_commit = _committed_error(
                    err_h, getattr(self, "_turn_commit", 0))
                gs_h = float(getattr(state, "ground_speed_kt", 0.0)
                             or 0.0)
                demand = int(_clamp(-PEDAL_DEG_PER_AXIS * err_h
                                    * _clamp(PEDAL_AUTH_NOMINAL
                                             / _pedal_authority_at(
                                                 self, gs_h), 0.5, 2.0),
                                    -PEDAL_MAX, PEDAL_MAX))
                _pedal_check(self, demand, float(
                    getattr(state, "heading_true", 0.0) or 0.0), gs_h)
                pedal = demand * _pedal_dir(self)
                if not self._send(PEDAL_SET, pedal):
                    self._send(TAIL_ROTOR_SET, pedal)
        elif agl > pull_agl:
            # The flare: aft cyclic trades speed for rotor, and the
            # collective starts up to cushion what is left of the descent.
            # The more speed there is to trade, the more cyclic trades it.
            ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
            self._send(CYCLIC_LONG_SET, int(_clamp(
                -CYCLIC_TRIM_AIRBORNE + 40.0 * ias, 0, CYCLIC_MAX)))
            self._collective(45.0)
        else:
            # The pull: everything the rotor has left, against the last
            # feet -- then level the skids for the touchdown.
            self._collective(85.0)
            self._send(CYCLIC_LONG_SET, 0)
            self._send(CYCLIC_LAT_SET, 0)
        if self._elapsed() > 300.0:
            self._overdue(state, "autorotation", "")

    # -- shutdown -----------------------------------------------------------

    def _shutdown(self, state) -> None:
        """Cool-down, rotor brake where fitted, then the engine events."""
        rpm = float(getattr(state, "rotor_rpm_pct", 0.0) or 0.0)
        running = _engines_turning(state)
        if not self.state.shutdown_at:
            self.state.shutdown_at = time.monotonic()
            # The type's own shutdown flow is part of the shutdown, not
            # an optional aside after it: governor/clutch/brake order is
            # exactly what the R22 and turbine helicopter cards carry.
            self._checklist("shutdown")
            # The cool-down only means anything at idle: the last _fly
            # pass left the throttle wherever the flight put it, so it
            # is brought back before the clock starts counting -- the
            # ITT figure below cannot be reached at cruise throttle.
            self._throttle(0)
        elapsed = time.monotonic() - self.state.shutdown_at
        if running and not self.state.rotor_brake_sent \
                and getattr(state, "rotor_brake_available", False) \
                and (rpm == 0.0 or rpm < ROTOR_BRAKE_BELOW_PCT):
            # ROTOR_BRAKE is a stepper; the explicit ON goes first and the
            # stepper is the fallback for a model that maps neither.
            if not self._send(ROTOR_BRAKE_ON, 0):
                self._send(ROTOR_BRAKE, 1)
            self.state.rotor_brake_sent = True
        itt = float(getattr(state, "eng_itt_c", 0.0) or 0.0)
        idle_itt = self._limits.itt_idle_c
        cooled = (elapsed >= SHUTDOWN_COOLDOWN_S or (rpm and rpm < 30.0)
                  or (idle_itt and 0.0 < itt <= idle_itt))
        if running and cooled and not self.state.shutdown_sent:
            self.state.shutdown_sent = True
            self._send(ENGINE_STOP, 1)
            self._send(b"AVIONICS_MASTER_SET", 0)
            self._send(b"MASTER_BATTERY_SET", 0)
            self._emit("info", "Engine shutdown requested (best effort)",
                       "autonomous.rotorcraft.shutdown")
        if (not running and self.state.shutdown_sent) \
                or (self.state.shutdown_sent and elapsed > 60.0) \
                or elapsed > 300.0:
            self._goto("done")

    def _done(self, state) -> None:
        """The leg is over: chain the next or finish, as the owner does."""
        if self.owner._chained:
            if self.owner.state.phase != AutonomousPhase.CHAIN_NEXT:
                self.owner._transition(AutonomousPhase.CHAIN_NEXT)
            return
        self._finish()

    def _finish(self) -> None:
        """Emit the completion once and park the owner in COMPLETE."""
        if self.owner.state.phase != AutonomousPhase.COMPLETE:
            self._emit("info", "Autonomous rotorcraft flight completed",
                       "autonomous.completed")
            self.owner._transition(AutonomousPhase.COMPLETE)

    # -- the controls -------------------------------------------------------

    def _fly(self, state, *, agl_target=None, alt_target=None,
             ias_target=None, vs_target=0.0, throttle=None) -> None:
        """One pass of the three axes, in the order a pilot thinks of them:
        collective for height, cyclic for speed, pedals for heading."""
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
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

        # -- collective: height, or rate of climb --------------------------
        if agl_target is not None:
            err = agl_target - agl
            if self._use_pids:
                # Hover/landing: feet above the ground, damped towards the
                # wanted vertical speed rather than towards none.
                coll = self.state.coll_trim + self._pid("collective") \
                    .update(err, rate=(vs_target or 0.0) - vs)
            else:
                coll = self.state.coll_trim + COLL_KP_PER_FT * err \
                    + COLL_KD_PER_FPM * ((vs_target or 0.0) - vs)
            # Learn the trim only in a steady hover, so a climb does not
            # teach the collective the wrong number -- and only off a
            # lever that is reporting: a model that does not publish the
            # collective reads 0.0, which would bleed the trim to nothing
            # and leave the next flight holding a fistful of air.
            pos = float(getattr(state, "collective_position", 0.0) or 0.0)
            if airborne and abs(vs) < 150.0 and abs(err) < 40.0 \
                    and pos > 5.0:
                self.state.coll_trim += COLL_ADAPT * (
                    pos - self.state.coll_trim) * 0.1
                adapt = getattr(self, "_adapt", None)
                if adapt is not None:
                    adapt.set("coll_trim",
                              round(self.state.coll_trim, 2))
        elif alt_target is not None:
            # Cruise/climb/descent: feet to the level, rate of climb damped.
            # The caller's target vertical speed bounds the ask where it
            # gives one -- a climb at eight hundred feet a minute is not
            # the envelope's twelve hundred. The base is the *cruise*
            # trim, not the hover's: translational lift carries some of
            # the weight the rotor was holding alone, so the hover's
            # lever is too much at speed and the loop paid that
            # transient on every leg it was not learned for.
            err = alt_target - alt
            limit = (min(self._profile.max_vs_fpm, abs(vs_target))
                     if vs_target else self._profile.max_vs_fpm)
            want_vs = _clamp(err * 2.0, -limit, limit)
            if self._use_pids:
                coll = self.state.coll_trim_cruise \
                    + self._pid("collective") \
                        .update(err * 0.1, rate=(want_vs - vs) * 0.1)
            else:
                coll = self.state.coll_trim_cruise \
                    + COLL_KP_PER_FT * err / 10.0 \
                    + COLL_KD_PER_FPM * (want_vs - vs) / 10.0
            # Learned only in a level cruise -- a climb or a descent
            # would teach the lever the wrong regime -- and only off a
            # lever that is reporting, the way the hover's guard reads
            # it: an unpublished collective would pull the trim to zero.
            pos = float(getattr(state, "collective_position", 0.0) or 0.0)
            if airborne and abs(vs) < 150.0 and abs(err) < 40.0 \
                    and abs(ias - self.state.ias_cruise_kt) < 10.0 \
                    and pos > 5.0:
                self.state.coll_trim_cruise += COLL_ADAPT * (
                    pos - self.state.coll_trim_cruise) * 0.1
                adapt = getattr(self, "_adapt", None)
                if adapt is not None:
                    adapt.set("coll.trim.cruise",
                              round(self.state.coll_trim_cruise, 2))
        else:
            coll = self.state.coll_trim
        self._collective_demand_pct = coll
        self._collective(coll)

        # -- cyclic longitudinal: airspeed ----------------------------------
        if ias_target is not None and airborne:
            # Nothing is chased past the type's never-exceed: the target
            # itself is held under it, not merely the overspeed pulled
            # back from.
            ias_target = min(float(ias_target),
                             self._profile.max_ias_kt * 0.95)
            # Under thirty knots the pitot is not an instrument: the
            # speed that is flown is the one over the ground along the
            # nose, signed, so a helicopter drifting backwards is
            # answered with forward cyclic and not more aft. The trim
            # the loop works round fades from the forward-flight figure
            # to the hover's with the speed asked for.
            slow = ias_target < 30.0
            measured = self._forward_kt(state) if slow else ias
            base = self.state.cyclic_trim
            arriving = self.state.stage in ("approach", "landing")
            fade_kt = max(30.0, self.state.ias_approach_kt)                 if arriving else 30.0
            if slow or (arriving and ias_target < fade_kt):
                base = CYCLIC_TRIM_HOVER + (base - CYCLIC_TRIM_HOVER) \
                    * ias_target / fade_kt
            err = ias_target - measured
            if arriving and err < -4.0:
                # Faster than the approach has room for: the spot does
                # not move, so what is over the schedule is taken off
                # three times as firmly as a cruise speed is chased.
                err = -4.0 + (err + 4.0) * 3.0
            # A positive axis is aft cyclic -- the convention every
            # other write here already uses (the forward-flight trim is
            # negative, the low-G recovery's aft cyclic positive, and
            # the X-Plane bridge lands the axis on the yoke's pitch
            # ratio, where positive is nose up). Too slow is therefore
            # answered with a *negative* correction: the law used to add
            # it, which pulled the nose up on a helicopter that was
            # already slow and pushed it down on one that was fast.
            if self._use_pids:
                axis = base - self._pid("cyclic") \
                    .update(err, measurement=measured)
            else:
                axis = base - CYCLIC_KT_PER_AXIS * err
            # A helicopter cannot climb vertically forever: bleed speed
            # protection -- if the collective is asking hard and the speed
            # is low, lower the nose rather than stall in the H-V curve.
            if ias < 45.0 and agl > 200.0 and not slow:
                axis -= 1500
            # On speed and steady, the axis being commanded is the
            # forward-flight cyclic this model wants -- the trim the
            # next leg starts from, the way the collective's hover
            # figure was. Never while the bleed-speed deduction is in
            # the axis: it would teach the trim the H-V protection's
            # nose-down instead of the cruise figure.
            if abs(err) < 3.0 and abs(vs) < 200.0 and not slow \
                    and not (ias < 45.0 and agl > 200.0):
                self.state.cyclic_trim += (axis
                                           - self.state.cyclic_trim) * 0.05
                adapt = getattr(self, "_adapt", None)
                if adapt is not None:
                    adapt.set("cyclic.trim",
                              round(self.state.cyclic_trim, 1))
            elif not self._use_pids and not slow and abs(err) >= 3.0                     and abs(ias - self.state.last_ias_kt) < 0.15:
                # Off speed and no longer closing on it: the open-loop
                # law has no integral, so a model whose cruise cyclic is
                # not the guessed trim sat a steady twenty knots off its
                # speed. The trim is walked towards the error instead,
                # slowly, and only while the speed has stopped moving.
                self.state.cyclic_trim = _clamp(
                    self.state.cyclic_trim - _clamp(err, -20.0, 20.0) * 1.5,
                    -CYCLIC_MAX * 0.8, CYCLIC_MAX * 0.8)
            demand = int(_clamp(axis, -axis_max, axis_max))
            _cyclic_check(self, demand,
                          float(getattr(state, "pitch_deg", 0.0) or 0.0))
            self._send(CYCLIC_LONG_SET, demand * _cyclic_dir(self))
        elif not airborne:
            self._send(CYCLIC_LONG_SET, CYCLIC_TRIM_HOVER)
        # Cyclic lateral: the model's trim, plus a drift correction the
        # way a pilot adds a touch of into-wind cyclic -- track right of
        # the nose is wind from the left, so the answer is left bank.
        # Only forward flight: below ~15 kt a track is not a thing yet.
        # UNVERIFIED sign, like every cyclic axis.
        lat = self._lateral_trim_axis(state)
        if airborne and ias >= 15.0:
            drift = _heading_error(
                float(getattr(state, "heading_true", 0.0) or 0.0),
                float(getattr(state, "track_true", 0.0) or 0.0))
            lat += int(_clamp(drift * 150.0, -2000.0, 2000.0))
        elif airborne and self.state.stage in ("approach", "landing"):
            # At a hover the same answer is to the sideways speed
            # itself: drifting right over the ground is met with left
            # cyclic, the sign the forward-flight correction above uses.
            gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
            track = getattr(state, "track_true", None)
            if track is not None and gs >= 1.0:
                sideways = gs * math.sin(math.radians(float(track) - hdg))
            else:
                sideways = 0.0
            sideways -= getattr(self, "_side_want_kt", 0.0)
            lat -= int(_clamp(sideways * 200.0, -2000.0, 2000.0))
        self._send(CYCLIC_LAT_SET, int(_clamp(lat, -axis_max, axis_max)))

        # -- pedals: heading -------------------------------------------------
        want_hdg = self._desired_track(state)
        if want_hdg:
            err = _heading_error(want_hdg, hdg)
            err, self._turn_commit = _committed_error(
                err, getattr(self, "_turn_commit", 0))
            gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
            # The learned answer this model's pedals give at this
            # speed, against the figure the gains were tuned at: a tail
            # rotor that bites half as hard gets twice the ask, bounded
            # so a wild estimate can neither open the loop nor shut it.
            auth_scale = _clamp(PEDAL_AUTH_NOMINAL
                                / _pedal_authority_at(self, gs), 0.5, 2.0)
            if self._use_pids:
                demand = int(_clamp(-self._pid("pedals").update(err),
                                    -pedal_max, pedal_max))
            else:
                demand = int(_clamp(-PEDAL_DEG_PER_AXIS * err, -pedal_max,
                                    pedal_max))
            demand = int(_clamp(demand * auth_scale, -pedal_max, pedal_max))
            _pedal_check(self, demand, hdg, gs)
            pedal = demand * _pedal_dir(self)
            if not self._send(PEDAL_SET, pedal):
                self._send(TAIL_ROTOR_SET, pedal)
            # The nosewheel gets the same demand faded out with speed,
            # the way the fixed-wing gear's tiller does: at taxi pace it
            # is the steering, past transition the tail rotor alone is.
            self._send(STEERING_SET, int(pedal * _nws_fade(gs)))

        # -- throttle ---------------------------------------------------------
        if throttle is not None:
            self._throttle(self._governed_throttle(state, throttle, coll))

        # -- envelope -----------------------------------------------------------
        self._protect(state, vs, ias, agl)
        self.state.last_agl_ft = agl
        self.state.last_ias_kt = ias

    def _collective(self, pct: float) -> None:
        pct = _clamp(pct, 0.0, 100.0)
        self._collective_last_pct = pct
        # The collective axis is signed like a joystick's: -16383 is the
        # floor. A bare 0..16384 put zero collective at mid-stick.
        self._send(COLLECTIVE_SET, int(-16383.0 + pct / 100.0 * 32766.0))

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
                proportional=0.006, trim_rate=0.002, max_corr=0.12)
        return self._governor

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
        rpm = float(getattr(state, "rotor_rpm_pct", 0.0) or 0.0)
        if rpm <= 1.0:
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
        axis = int(-16383.0
                   + _clamp(value, 0, AXIS_MAX) / AXIS_MAX * 32766.0)
        if not self._send(HELI_THROTTLE_SET, axis):
            self._send(THROTTLE_ALL_SET, value)
        if value >= AXIS_MAX * 0.995:
            self._send(THROTTLE_ALL_FULL, 0)

    def _protect(self, state, vs: float, ias: float, agl: float) -> None:
        """The envelope: never more than the type's max VS either way,
        never above its max IAS, never a big collective at skid height --
        and never past the torque the engine is rated for, where the
        model reports it."""
        max_vs = self._profile.max_vs_fpm
        autorotating = self.state.stage == "autorotate"
        if vs > max_vs:
            self._collective(max(0.0, self.state.coll_trim - 10.0))
        elif vs < -max_vs and not autorotating:
            # A sink past the envelope is met with collective -- except in
            # the autorotation, where the steep descent is the design and
            # the rotor's stored speed is spent at the flare, not here.
            self._collective(min(100.0, self.state.coll_trim + 15.0))
        if ias > self._profile.max_ias_kt and not autorotating:
            # Aft cyclic, nose up: the speed comes off.
            self._send(CYCLIC_LONG_SET, CYCLIC_MAX)
        torque = float(getattr(state, "eng_torque_pct", 0.0) or 0.0)
        # The variable is documented as a percent but some models publish
        # torque in foot-pounds on the same scale; a figure far past what
        # any percent gauge can read is not a percent, and limiting on it
        # would hold the collective down all flight. A severe genuine
        # overtorque still counts: the cutoff is only for unit garbage,
        # not for a needle merely well past the red line.
        tq_red = self._limits.tq_takeoff_pct or 100.0
        if tq_red * 0.97 <= torque <= tq_red * 1.80:
            # At red line the collective comes off, whatever else wants.
            self._collective(max(0.0, self.state.coll_trim - 8.0))
            if not self._tq_warned:
                self._tq_warned = True
                self._emit("info",
                           f"Torque {torque:.0f}% at the limit "
                           f"({tq_red:.0f}%): easing the collective",
                           "autonomous.rotorcraft.torque")
        elif torque < tq_red * 0.90:
            self._tq_warned = False

        # Rotor speed, where the model publishes it: droop unloads the
        # blades so the governor recovers (collective down), an overspeed
        # loads the rotor to bring it back (collective up). The floors
        # are the type's power-on figures; in an autorotation the
        # rotor-PID above owns this job and the watch stands down.
        rpm = float(getattr(state, "rotor_rpm_pct", 0.0) or 0.0)
        nr_min = self._limits.nr_min_pct or 90.0
        nr_max = self._limits.nr_max_pct or 104.0
        if self.state.stage != "autorotate" and 40.0 < rpm < nr_min:
            self._collective(max(0.0, self.state.coll_trim - 12.0))
            if self._nr_warned != "droop":
                self._nr_warned = "droop"
                self._emit("info",
                           f"Rotor droop ({rpm:.0f}% < {nr_min:.0f}%): "
                           "collective down to recover",
                           "autonomous.rotorcraft.droop")
        elif self.state.stage != "autorotate" and rpm > nr_max:
            self._collective(min(100.0, self.state.coll_trim + 10.0))
            if self._nr_warned != "overspeed":
                self._nr_warned = "overspeed"
                self._emit("info",
                           f"Rotor overspeed ({rpm:.0f}% > "
                           f"{nr_max:.0f}%): loading the rotor",
                           "autonomous.rotorcraft.overspeed")
        elif nr_min <= rpm <= nr_max:
            self._nr_warned = ""
        if self.state.stage == "landing" and agl < 10.0 and abs(vs) < 40.0:
            # Effectively landed but not flagged -- a model whose height
            # is read at the mast sits on its skids at a few feet. Known
            # by having stopped coming down, not by the height: the old
            # cut at fifteen feet took the lift off a helicopter leaving
            # the ground and dropped an arriving one the rest of the way.
            now = time.monotonic()
            since = getattr(self, "_settled_at", None)
            if since is None:
                self._settled_at = now
            elif now - since > 4.0:
                self._collective(min(self.state.coll_trim, 30.0))
        else:
            self._settled_at = None

        # Turbine temperature, gas-producer and crankshaft limits are not
        # torque and do not have a lever of their own here: in a helicopter
        # the collective is what asks the engine for that power. When the
        # shared engine watch has walked the power ceiling down, the
        # collective demand is reduced by the same fraction. The reduction
        # is applied to this tick's demand rather than to a fixed trim, so
        # an already-low approach lever is never raised by the protection.
        if not autorotating and self.state.stage not in ("shutdown", "done"):
            cap_for = getattr(self.owner, "_engine_limit_cap", None)
            if callable(cap_for):
                try:
                    rating_for = getattr(self.owner,
                                         "_takeoff_rating_active", None)
                    takeoff = (bool(rating_for(state))
                               if callable(rating_for)
                               else self.state.stage in ("hover", "departure"))
                    cap = float(cap_for(state, takeoff=takeoff))
                except Exception:
                    cap = 1.0
                if 0.0 < cap < 1.0:
                    demand = getattr(self, "_collective_demand_pct",
                                     self.state.coll_trim)
                    allowed = demand * cap
                    if getattr(self, "_collective_last_pct", 0.0) > allowed:
                        self._collective(allowed)

        # The rotor's load. High G is offloaded on the collective the
        # way the torque is; low G -- the mast-bump edge on a teetering
        # rotor -- is reloaded with a gentle aft cyclic, which is the
        # recovery the Robinson POH teaches (UNVERIFIED sign, like the
        # cyclic axis it writes). An autorotation wants the rotor
        # unloaded on purpose, so the watch stands down for it.
        g = float(getattr(state, "g_force", 1.0) or 0.0)
        if getattr(self.owner, "_envelope_protection", True) \
                and self.state.stage != "autorotate" \
                and not getattr(state, "on_ground", True) \
                and "g_force" not in getattr(state, "unavailable", ()):
            if g > self._profile.pos_g * 0.85:
                self._collective(max(0.0, self.state.coll_trim - 8.0))
                if not getattr(self, "_g_warned", False):
                    self._g_warned = True
                    self._emit("info",
                               f"High rotor load ({g:.1f} G): easing the collective",
                               "autonomous.rotorcraft.g_limit")
            if g < self._profile.low_g:
                self._send(CYCLIC_LONG_SET, int(_clamp(
                    CYCLIC_TRIM_HOVER + 2000.0, -CYCLIC_MAX, CYCLIC_MAX)))
                if not getattr(self, "_low_g_warned", False):
                    self._low_g_warned = True
                    self._emit("info",
                               f"Low G ({g:.1f}): gentle aft cyclic",
                               "autonomous.rotorcraft.low_g")
            if g < self._profile.pos_g * 0.7 \
                    and g > self._profile.low_g + 0.1:
                self._g_warned = False
                self._low_g_warned = False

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

    # -- navigation ---------------------------------------------------------

    def _distance_nm(self, state) -> float | None:
        if not getattr(state, "has_position", False) \
                or not self.state.dest_lat:
            return None
        return state.distance_to(self.state.dest_lat, self.state.dest_lon)

    def _spot_offset_m(self, state) -> tuple[float, float]:
        """How far the spot is ahead of the nose and to its right, in
        metres; nothing where there is no position to measure from."""
        dist = self._distance_nm(state)
        if dist is None:
            return 0.0, 0.0
        rel = math.radians(
            state.bearing_to(self.state.dest_lat, self.state.dest_lon)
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
        the fixed-wing autopilot's heading bug. Completion and rejoin use
        the owner's same route/weather scan: a helicopter does not get a
        different clearance merely because its controls are different.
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
        course = float(getattr(session, "weather_deviation_course", -1.0) or -1.0)
        if course < 0.0:
            course = float(getattr(state, "track_true", 0.0)
                           or getattr(state, "heading_true", 0.0) or 0.0)
        if elapsed >= scan_after and not clear:
            # Probe progressively smaller offsets back toward the rejoin
            # leg and fly the tightest one still clear, rather than hold a
            # parallel heading forever. The helpers are the owner's shared
            # scan; where a reduced harness lacks them the approved offset
            # simply stands.
            try:
                from ...weather.enroute import scan_route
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
        """Where to point, in degrees true: the controller's heading, else
        the destination. An assigned heading is spoken magnetic, and the
        pedal loop steers ``heading_true`` -- without the conversion the
        pedals hold a heading off by the local variation."""
        if self.state.stage == "landing" \
                and getattr(self, "_land_hdg", None) is not None:
            return self._land_hdg
        owner_state0 = getattr(self.owner, "state", None)
        if owner_state0 is not None:
            avoid = float(getattr(owner_state0, "avoid_heading", -1.0) or -1.0)
            avoid_until = float(getattr(owner_state0, "avoid_until", 0.0) or 0.0)
            if avoid >= 0.0 and time.monotonic() < avoid_until:
                # ``_fly_avoidance`` runs in the owner for rotorcraft too;
                # fixed-wing consumes it through the heading bug, while the
                # pedal loop must consume the same true track here.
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
        # IFR or VFR, the cleared route is the lateral plan where the
        # owner's router can resolve one: active fix, route progress and
        # direct-index bookkeeping are shared rather than duplicated here.
        # ``_own_nav_heading`` speaks magnetic for the fixed-wing director;
        # the rotor pedal loop steers true, so the local variation is put
        # back before it is used.
        if self.state.stage in ("departure", "climb", "cruise", "descent") \
                and getattr(state, "has_position", False):
            owner_state = getattr(self.owner, "state", None)
            route = getattr(getattr(self.owner, "brain", None), "route", None)
            direct_index = int(getattr(owner_state, "direct_index", -1) or -1) \
                if owner_state is not None else -1
            if direct_index >= 0 and route is not None:
                # ``AutonomousFlight._fly_direct`` already owns the direct
                # clearance's state and advancement even while the rotor
                # machine owns the controls. Aim at the same fix it has
                # resolved instead of overflying it toward the destination.
                fixes = list(getattr(route, "fixes", ()) or ())
                fix = fixes[direct_index] if direct_index < len(fixes) else None
                if fix is None:
                    dest0 = getattr(self.session, "destination", None)
                    fix = dest0 if dest0 is not None else (
                        fixes[-1] if fixes else None)
                if fix is not None:
                    return state.bearing_to(fix.lat, fix.lon)
            own_nav = getattr(self.owner, "_own_nav_heading", None)
            if own_nav is not None:
                try:
                    magnetic = float(own_nav(state))
                except Exception:
                    magnetic = -1.0
                if magnetic >= 0.0:
                    from ..navdata.magvar import to_true, variation
                    return to_true(magnetic,
                                   variation(state.latitude, state.longitude))
        # The live destination, not the one begin() planned: an emergency
        # divert repoints the whole flight, and the pedals should go the
        # same way the declaration said.
        dest = getattr(self.session, "destination", None)
        lat = getattr(dest, "lat", 0.0) or self.state.dest_lat
        lon = getattr(dest, "lon", 0.0) or self.state.dest_lon
        if not getattr(state, "has_position", False) or not lat:
            return float(getattr(state, "heading_true", 0.0) or 0.0)
        return state.bearing_to(lat, lon)

    def _hold_hover(self, state) -> None:
        """Feet on the ground, rotor turning: centred controls."""
        self._collective(self.state.coll_trim)
        self._send(CYCLIC_LONG_SET, CYCLIC_TRIM_HOVER)
        self._send(CYCLIC_LAT_SET, self._lateral_trim_axis(state))
        self._send(STEERING_SET, 0)
        # The pedals centre too: torque against the spooling rotor turns
        # the machine on its wheels if the axis is left where it was.
        if not self._send(PEDAL_SET, 0):
            self._send(TAIL_ROTOR_SET, 0)


__all__ = ["RotorcraftFlight", "HELI_THROTTLE_SET", "STAGES"]
