"""Weight-, temperature-, and TOD-aware jet cruise step-climb helpers.

Models the core flight-deck trade-offs of real-world step climbs without
inventing data the simulator did not publish:
- optimum vs. maximum altitude from gross-weight fraction and ISA deviation
  (1.3g buffet / ~300 fpm residual climb margin sitting ~2,000 ft above OPT),
- fuel-flow burn integration fallback when gross weight or MTOW is unpublished,
- projected Top of Descent + cruise-amortization margin for the *target* level,
- RVSM (2,000 ft) vs. non-RVSM / >FL410 (4,000 ft) step sizing with a
  wrong-parity jump guard and supersonic cruise-climb handling (Concorde).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

SUPERSONIC_TYPES: frozenset[str] = frozenset({
    "CONC", "B2707", "B273", "TU14", "BOOM", "XB1",
})

# Standard ISA troposphere lapse rate (C per ft) and tropopause.
_ISA_SEA_LEVEL_C = 15.0
_ISA_LAPSE_C_PER_FT = 0.0019812
_ISA_TROPOPAUSE_FT = 36089.0
_ISA_TROPOPAUSE_C = -56.5

# Weight fraction where MAX ALT approaches certified service ceiling.
_LIGHT_WEIGHT_FRACTION = 0.58
_HOT_ISA_KNEE_C = 10.0
_HOT_ISA_PENALTY_FT_PER_C = 150.0


@dataclass(frozen=True)
class StepEnvelope:
    """Estimated optimum and maximum cruise levels for the current state."""

    opt_alt_ft: float
    max_alt_ft: float
    weight_fraction: float
    isa_dev_c: float


def _finite_pos(value) -> float:
    try:
        num = float(value or 0.0)
    except (TypeError, ValueError):
        return 0.0
    return num if math.isfinite(num) and num > 0.0 else 0.0


def isa_temp_c(pressure_alt_ft: float) -> float:
    """Standard atmosphere temperature (deg C) at ``pressure_alt_ft``."""
    alt = max(-2000.0, min(85000.0, float(pressure_alt_ft or 0.0)))
    if alt <= _ISA_TROPOPAUSE_FT:
        return _ISA_SEA_LEVEL_C - _ISA_LAPSE_C_PER_FT * alt
    return _ISA_TROPOPAUSE_C


def isa_deviation_c(state, altitude_ft: float) -> float:
    """Return clamped ISA deviation (deg C), or 0.0 if OAT looks unpublished."""
    unavailable = getattr(state, "unavailable", ()) or ()
    if "ambient_temperature_c" in unavailable:
        return 0.0
    raw_oat = getattr(state, "ambient_temperature_c", None)
    if raw_oat is None:
        return 0.0
    try:
        oat = float(raw_oat)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(oat):
        return 0.0
    p_alt = _finite_pos(getattr(state, "pressure_altitude_ft", 0.0)) or _finite_pos(altitude_ft)
    if p_alt <= 0.0:
        return 0.0
    # AircraftState defaults ambient_temperature_c to 15.0 C; at cruise
    # altitudes an exact 15.0 C is almost certainly an unpopulated default.
    if p_alt > 15000.0 and abs(oat - 15.0) < 1e-6:
        return 0.0
    dev = oat - isa_temp_c(p_alt)
    return max(-30.0, min(30.0, dev))


def is_supersonic_jet(type_code: str, cruise_kt: float = 0.0,
                      mach: float = 0.0) -> bool:
    """Whether the airframe cruises supersonically (e.g. Concorde)."""
    code = (type_code or "").strip().upper()
    return (
        code in SUPERSONIC_TYPES
        or float(mach or 0.0) >= 1.5
        or float(cruise_kt or 0.0) >= 700.0
    )


def effective_ceiling_ft(
    service_ceiling_ft: float,
    design_cruise_alt_ft: float,
    *,
    aircraft_class: str = "",
    type_code: str = "",
    supersonic: bool = False,
) -> float:
    """Certified ceiling preferred; design cruise / perftable / class fallback."""
    svc = _finite_pos(service_ceiling_ft)
    if svc > 0.0:
        return svc
    design = _finite_pos(design_cruise_alt_ft)
    if design > 0.0:
        return design
    code = (type_code or "").strip().upper()
    if code:
        try:
            from .perftable import TABLE
            row = TABLE.get(code)
            if row is not None and row.ceiling_ft > 0.0:
                return float(row.ceiling_ft)
        except Exception:
            pass
    if supersonic:
        return 60000.0
    if aircraft_class == "business_jet":
        return 45000.0
    return 41000.0


def compute_envelope(
    weight_lb: float,
    mtow_lb: float,
    ceiling_ft: float,
    *,
    aircraft_class: str = "",
    supersonic: bool = False,
    isa_dev_c: float = 0.0,
) -> StepEnvelope:
    """Estimate optimum and maximum altitude from weight ratio and ISA dev."""
    ceil = max(25000.0, _finite_pos(ceiling_ft) or 41000.0)
    w = _finite_pos(weight_lb)
    m = _finite_pos(mtow_lb)
    if w <= 0.0 or m <= 0.0:
        return StepEnvelope(
            opt_alt_ft=max(25000.0, ceil - (3000.0 if supersonic else 2000.0)),
            max_alt_ft=ceil,
            weight_fraction=1.0,
            isa_dev_c=float(isa_dev_c) if math.isfinite(float(isa_dev_c or 0.0)) else 0.0,
        )
    wf = max(0.35, min(1.0, w / m))
    isa_dev = float(isa_dev_c) if math.isfinite(float(isa_dev_c or 0.0)) else 0.0
    if supersonic:
        slope_ft = 26000.0
        opt_margin_ft = 3000.0
    elif aircraft_class == "business_jet":
        slope_ft = 16000.0
        opt_margin_ft = 2000.0
    else:
        slope_ft = 20000.0
        opt_margin_ft = 2000.0
    hot_penalty_ft = max(0.0, isa_dev - _HOT_ISA_KNEE_C) * _HOT_ISA_PENALTY_FT_PER_C
    max_alt = ceil - max(0.0, wf - _LIGHT_WEIGHT_FRACTION) * slope_ft - hot_penalty_ft
    max_alt = max(25000.0, min(ceil, max_alt))
    opt_alt = max(25000.0, max_alt - opt_margin_ft)
    return StepEnvelope(
        opt_alt_ft=opt_alt,
        max_alt_ft=max_alt,
        weight_fraction=wf,
        isa_dev_c=isa_dev,
    )


def total_fuel_flow_pph(state) -> float:
    """Live total airframe fuel flow (lb/hr), or 0.0 if unpublished."""
    est = _finite_pos(getattr(state, "est_fuel_flow_pph", 0.0))
    if est > 0.0:
        return est
    per_eng = _finite_pos(getattr(state, "eng_fuel_flow_pph", 0.0))
    if per_eng > 0.0:
        count = max(1, int(getattr(state, "engine_count", 0) or 1))
        return per_eng * count
    return 0.0


def wind_headwind_kt(state) -> float | None:
    """Longitudinal wind component (+ headwind, - tailwind) if published."""
    unavailable = getattr(state, "unavailable", ()) or ()
    if "aircraft_wind_z_kt" in unavailable:
        return None
    raw = getattr(state, "aircraft_wind_z_kt", None)
    if raw is None:
        return None
    try:
        val = float(raw)
    except (TypeError, ValueError):
        return None
    return val if math.isfinite(val) else None


def min_remaining_nm_for_step(
    target_alt_ft: float,
    field_elev_ft: float,
    cruise_kt: float,
    approach_kt: float,
    ground_speed_kt: float,
    *,
    floor_nm: float = 100.0,
    amortize_min: float = 10.0,
) -> float:
    """Minimum remaining distance to destination to justify climbing higher.

    Combines the projected 3-degree Top of Descent (plus deceleration room)
    from ``target_alt_ft`` with enough cruise time afterwards to pay back
    the climb fuel.
    """
    agl = max(0.0, float(target_alt_ft) - float(field_elev_ft or 0.0))
    cruise = _finite_pos(cruise_kt)
    approach = _finite_pos(approach_kt)
    descent_kt = max(approach, 0.85 * cruise) if cruise > 0.0 else approach
    slow_nm = max(0.0, cruise - descent_kt) / 10.0 if cruise > 0.0 else 0.0
    projected_tod = agl / 318.0 + slow_nm
    gs = _finite_pos(ground_speed_kt) or cruise
    if gs > 50.0:
        amortize_nm = max(50.0, min(120.0, gs * (amortize_min / 60.0)))
    else:
        amortize_nm = 60.0
    return max(float(floor_nm), projected_tod + amortize_nm)


def next_step_target_ft(
    assigned_ft: float,
    ceiling_ft: float,
    valid_level_fn,
    state,
    airport,
    *,
    supersonic: bool = False,
) -> tuple[float, bool]:
    """Return ``(target_ft, is_cruise_climb)`` for the next upward step."""
    if supersonic and assigned_ft >= 45000.0:
        step = 2000.0
        target = min(float(assigned_ft) + step, float(ceiling_ft))
        # Round to whole 1,000 ft above FL450 for NAT/oceanic cruise climb.
        target = math.floor(target / 1000.0) * 1000.0
        return target, True

    step = 4000.0 if assigned_ft >= 41000.0 else 2000.0
    wanted = assigned_ft + step
    try:
        target = float(valid_level_fn(wanted, state, airport, upward=True))
    except Exception:
        target = wanted
    # Wrong-parity guard above FL410: an off-parity westbound aircraft at
    # FL410 snapped from FL450 to FL470 (+6,000 ft). Try +2,000 ft first so
    # it moves to FL430 instead.
    if assigned_ft >= 41000.0 and target - assigned_ft > 4500.0:
        try:
            alt_target = float(
                valid_level_fn(assigned_ft + 2000.0, state, airport, upward=True))
            if assigned_ft + 1000.0 <= alt_target < target:
                target = alt_target
        except Exception:
            pass
    return min(target, float(ceiling_ft)), False
