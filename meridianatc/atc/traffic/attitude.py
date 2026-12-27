"""How the drawn aeroplane is tilted: pitch and roll for the renderer.

The positions the traffic engine integrates are translational -- where the
aeroplane is, how fast, and which way round. What a drawn aeroplane also
needs, to look flown rather than slid, is attitude: bank into its turns,
the nose coming up off the runway, a flare held over the fence, the nose
lowering again once the wheels are down. The simulator renders whatever it
is sent, so nothing banks unless this says so.

The physics is the textbook kind rather than a lookup. The bank is the
coordinated-turn bank the turn itself demands -- atan of rate times speed
over g -- so a wide gentle turn shows a few degrees and a tightened one
shows more, exactly as a real aeroplane's does. The pitch is the flight
path angle plus the angle of attack the phase carries: high on rotation
and in the flare, low in a descent, near nothing in the cruise. Neither
snaps: the aeroplane rolls and pitches at the rate its class really does,
so the attitude arrives the way the position does -- gradually.
"""

from __future__ import annotations

import math

#: Gravity, metres per second squared -- the g of the coordinated turn.
_G_MPS2 = 9.80665
#: Knots to metres per second, for the speed in the same turn.
_KT_TO_MPS = 0.514444

#: The most bank each class is allowed to show. Turns are already planned
#: inside these (``_turn_radius_nm`` assumes 25 degrees), so the cap is
#: rarely what limits them -- but a light aeroplane in a circuit banks
#: steeper than a heavy on the ILS, and a heavy never shows 45.
BANK_LIGHT_DEG = 30.0
BANK_AIRLINER_DEG = 25.0
BANK_HEAVY_DEG = 20.0

#: How fast the aeroplane rolls toward the bank it wants, degrees a
#: second. A light aeroplane rolls briskly; a widebody is deliberate.
ROLL_RATE_LIGHT_DPS = 15.0
ROLL_RATE_AIRLINER_DPS = 8.0
ROLL_RATE_HEAVY_DPS = 5.0

#: How fast the nose moves in pitch, degrees a second. Rotation off the
#: runway is the textbook three degrees a second; everything else is
#: gentler, because nothing else is a manoeuvre.
PITCH_RATE_ROTATION_DPS = 3.0
PITCH_RATE_DPS = 2.0

#: Angle-of-attack allowances on top of the flight path angle, by how the
#: aeroplane is being flown. Slow and configured carries the nose higher;
#: the cruise is nearly flat.
ALPHA_CRUISE_DEG = 2.5
ALPHA_CLIMB_DEG = 4.0
ALPHA_APPROACH_DEG = 5.0

#: The nose-up the rotation itself asks for -- transiently, before the
#: climb settles onto the path angle plus alpha. Jets rotate to the low
#: teens; a light aeroplane rather less.
ROTATE_PITCH_JET_DEG = 12.0
ROTATE_PITCH_LIGHT_DEG = 8.0

#: The flare: the nose held up as the wheels come the last few feet. A
#: light aeroplane flares nose-high; a jet rather less, because its
#: approach alpha is already most of it.
FLARE_PITCH_JET_DEG = 5.5
FLARE_PITCH_LIGHT_DEG = 7.0

#: The height the flare begins at -- the same constant the glide model
#: flares at, so the attitude and the vertical path agree.
FLARE_FT = 40.0

#: Attitude bounds: nothing invented here ever needs the aerobatic end.
PITCH_LOW_DEG = -12.0
PITCH_HIGH_DEG = 20.0


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _turn_of(prev_hdg, hdg: float, dt: float) -> float:
    """The signed turn rate between two headings, degrees a second --
    positive turning right, the way bank is signed -- or zero when there
    is no honest way to know yet."""
    if prev_hdg is None or dt <= 0.0:
        return 0.0
    delta = (hdg - prev_hdg + 540.0) % 360.0 - 180.0
    rate = delta / dt
    # More than this is a repositioning, not a turn: say nothing rather
    # than throw the aeroplane onto its wingtip for a frame.
    if abs(rate) > 30.0:
        return 0.0
    return rate


def bank_demand(turn_dps: float, speed_kt: float, cap_deg: float) -> float:
    """The coordinated-turn bank for a rate at a speed, signed like the
    turn and capped at what the class is allowed to show."""
    if not turn_dps or speed_kt < 5.0:
        return 0.0
    bank = math.degrees(math.atan(
        math.radians(abs(turn_dps)) * speed_kt * _KT_TO_MPS / _G_MPS2))
    return math.copysign(min(bank, cap_deg), turn_dps)


def class_limits(light: bool, heavy: bool) -> tuple:
    """Bank cap and roll rate for the class, degrees and degrees a second."""
    if heavy:
        return BANK_HEAVY_DEG, ROLL_RATE_HEAVY_DPS
    if light:
        return BANK_LIGHT_DEG, ROLL_RATE_LIGHT_DPS
    return BANK_AIRLINER_DEG, ROLL_RATE_AIRLINER_DPS


def pitch_target(flight, surface_ft: float, light: bool,
                 flare_ft: float = FLARE_FT) -> float:
    """The pitch the aeroplane's state asks for, degrees nose-up.

    On the ground it is nothing but the rotation itself; in the air it is
    the flight path angle plus the angle of attack the phase flies at,
    except in the flare, where the nose is simply held up.
    """
    phase = getattr(flight, "phase", "") or ""
    speed = (getattr(flight, "air_speed_kt", 0.0)
             or getattr(flight, "ground_speed_kt", 0.0) or 0.0)
    vs_fpm = getattr(flight, "vertical_rate_fpm", 0.0) or 0.0
    if getattr(flight, "on_ground", True):
        # The takeoff roll is level until rotate_at; then the nose comes
        # up to the rotation attitude and stays there through liftoff.
        if phase == "takeoff" and getattr(flight, "rotate_at", None) is not None:
            return ROTATE_PITCH_LIGHT_DEG if light else ROTATE_PITCH_JET_DEG
        return 0.0
    if phase == "final":
        raw_alt = getattr(flight, "altitude_ft", None)
        height = (surface_ft if raw_alt is None else float(raw_alt)) - surface_ft
        if height < flare_ft:
            return FLARE_PITCH_LIGHT_DEG if light else FLARE_PITCH_JET_DEG
    # The flight path angle from the vertical rate at this speed: atan of
    # climb over forward, both in the same units.
    forward_fps = max(speed, 40.0) * 1.68781
    gamma = math.degrees(math.atan2(vs_fpm / 60.0, forward_fps))
    if phase in ("takeoff", "departed", "go_around", "initial"):
        alpha = ALPHA_CLIMB_DEG
    elif phase in ("final", "inbound", "base", "downwind", "circuit"):
        alpha = ALPHA_APPROACH_DEG
    else:
        alpha = ALPHA_CRUISE_DEG
    return _clamp(gamma + alpha, PITCH_LOW_DEG, PITCH_HIGH_DEG)


def roll_target(flight, now: float, cap_deg: float) -> tuple:
    """The bank the turn demands and the measured turn rate.

    The rate is measured off the flight's own heading from one step to
    the next, so a procedure arc, a vector and a circuit turn all bank the
    way they should without any of them having to say so. The previous
    heading is remembered on the flight; the first step banks nothing.
    """
    prev = getattr(flight, "_att_prev_hdg", None)
    prev_t = getattr(flight, "_att_prev_t", None)
    hdg = getattr(flight, "heading", 0.0) or 0.0
    dt = now - prev_t if prev_t is not None else 0.0
    rate = _turn_of(prev, hdg, dt)
    flight._att_prev_hdg = hdg
    flight._att_prev_t = now
    if getattr(flight, "on_ground", True):
        return 0.0, rate
    speed = (getattr(flight, "air_speed_kt", 0.0)
             or getattr(flight, "ground_speed_kt", 0.0) or 0.0)
    return bank_demand(rate, speed, cap_deg), rate


def step(flight, surface_ft: float, now: float, light: bool,
         heavy: bool = False, dt_cap_s: float = 1.0) -> tuple:
    """Advance the drawn attitude one step and answer (pitch, roll).

    The flight carries the state -- ``att_pitch``, ``att_roll`` and the
    heading memory -- so the values are continuous from one packet to the
    next however often the injector asks. Each target is pursued at the
    class's rate rather than reached: a wing comes down into the turn and
    back up out of it, and the nose rotates instead of jumping.
    """
    pitch = getattr(flight, "att_pitch", 0.0) or 0.0
    roll = getattr(flight, "att_roll", 0.0) or 0.0
    prev_t = getattr(flight, "_att_step_t", None)
    if prev_t is not None and now <= prev_t:
        # The same tick asked twice (positions() and motion_of(), or the map
        # and the simulator both reading this frame): the attitude already
        # computed is the answer. Recomputing it with dt=0 would measure a
        # zero turn rate and snap a banked aeroplane wings-level.
        return pitch, roll
    cap, roll_rate = class_limits(light, heavy)
    target_roll, _rate = roll_target(flight, now, cap)
    target_pitch = pitch_target(flight, surface_ft, light)
    target_pitch = _clamp(target_pitch, PITCH_LOW_DEG, PITCH_HIGH_DEG)

    dt = now - prev_t if prev_t is not None else 0.0
    flight._att_step_t = now
    # A paused or sparse clock must not slew the attitude in one jump --
    # nor is it a reason to freeze it. Nothing to integrate on the first
    # step either: the first frame simply is the target.
    dt = _clamp(dt, 0.0, dt_cap_s)
    if dt > 0.0:
        rotating = target_pitch > 0.0 and target_pitch > pitch
        pitch_rate = (PITCH_RATE_ROTATION_DPS if rotating else PITCH_RATE_DPS)
        pitch += _clamp(target_pitch - pitch,
                        -pitch_rate * dt, pitch_rate * dt)
        roll += _clamp(target_roll - roll, -roll_rate * dt, roll_rate * dt)
    else:
        # No time seen yet: put the aeroplane straight on its targets so
        # a flight already turning when it is first drawn is not drawn
        # wings-level for the first second of it.
        pitch, roll = target_pitch, target_roll
    flight.att_pitch = pitch
    flight.att_roll = roll
    return pitch, roll
