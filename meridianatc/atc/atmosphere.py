"""Shared atmospheric, Mach/IAS/TAS conversion, weight scaling, and IFR level helpers."""

from __future__ import annotations

import math


def _valid_pressure_hpa(value) -> float | None:
    """A plausible altimeter setting in hPa, or None for sentinel/zero data."""
    try:
        pressure = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    if not math.isfinite(pressure) or not 800.0 <= pressure <= 1100.0:
        return None
    return pressure


def isa_temperature_c(alt_ft: float) -> float:
    """ISA temperature in Celsius at an altitude in feet (troposphere)."""
    try:
        alt = float(alt_ft)
    except (TypeError, ValueError, OverflowError):
        alt = 0.0
    if not math.isfinite(alt):
        alt = 0.0
    return 15.0 - 0.0019812 * min(36089.0, max(0.0, alt))


def pressure_altitude_ft(state) -> float:
    """Best-effort pressure altitude in feet (works at or below sea level)."""
    if state is None:
        return 0.0
    pa_raw = getattr(state, "pressure_altitude_ft", None)
    try:
        pa = float(pa_raw) if pa_raw is not None else 0.0
    except (TypeError, ValueError, OverflowError):
        pa = 0.0
    if math.isfinite(pa) and pa != 0.0:
        return pa
    try:
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
    except (TypeError, ValueError, OverflowError):
        alt = 0.0
    if not math.isfinite(alt):
        alt = 0.0
    slp = _valid_pressure_hpa(getattr(state, "sea_level_pressure_hpa", 0.0))
    if slp is None:
        slp = _valid_pressure_hpa(getattr(state, "kohlsman_hpa", 0.0))
    if slp is None:
        slp = 1013.25
    return alt + (1013.25 - slp) * 27.0


def density_altitude_from(elev_ft: float, oat_c: float) -> float | None:
    """Density altitude in feet from field elevation and outside air temp."""
    try:
        elev = float(elev_ft)
        oat = float(oat_c)
    except (TypeError, ValueError, OverflowError):
        return None
    if not (math.isfinite(elev) and math.isfinite(oat)):
        return None
    return elev + 120.0 * (oat - isa_temperature_c(elev))


def density_altitude_ft(state) -> float | None:
    """Density altitude in feet from pressure altitude and outside air temp."""
    if state is None:
        return None
    oat = getattr(state, "ambient_temperature_c", None)
    if oat is None:
        oat = getattr(state, "ambient_temp_c", None)
    if oat is None:
        return None
    try:
        oat = float(oat)
    except (TypeError, ValueError, OverflowError):
        return None
    if not math.isfinite(oat):
        return None
    pa = pressure_altitude_ft(state)
    if not math.isfinite(pa):
        return None
    return pa + 120.0 * (oat - isa_temperature_c(pa))


def _isa_temp_k(alt_ft: float, oat_c: float | None = None) -> float:
    if oat_c is not None:
        return max(180.0, float(oat_c) + 273.15)
    trop_ft = min(36089.0, max(0.0, float(alt_ft)))
    return max(216.65, 288.15 - 0.0019812 * trop_ft)


def _sigma(alt_ft: float, oat_c: float | None = None) -> float:
    """Air density ratio rho / rho_0 (ISA troposphere + lower stratosphere)."""
    alt = max(0.0, float(alt_ft))
    if alt <= 36089.0:
        t_isa = 288.15 - 0.0019812 * alt
        p_ratio = (t_isa / 288.15) ** 5.25588
    else:
        p_ratio = 0.223361 * math.exp(-0.000048063 * (alt - 36089.0))
    t_k = _isa_temp_k(alt, oat_c)
    return max(0.05, p_ratio * (288.15 / t_k))


def ias_to_tas(ias_kt: float, alt_ft: float, oat_c: float | None = None) -> float:
    """Convert KIAS to approximate KTAS at altitude and temperature."""
    if ias_kt <= 0.0:
        return 0.0
    return float(ias_kt) / math.sqrt(_sigma(alt_ft, oat_c))


def tas_to_ias(tas_kt: float, alt_ft: float, oat_c: float | None = None) -> float:
    """Convert KTAS to approximate KIAS at altitude and temperature."""
    if tas_kt <= 0.0:
        return 0.0
    return float(tas_kt) * math.sqrt(_sigma(alt_ft, oat_c))


def sound_speed_kt(alt_ft: float, oat_c: float | None = None) -> float:
    """Local speed of sound in knots."""
    t_k = _isa_temp_k(alt_ft, oat_c)
    # a = sqrt(gamma * R * T) in m/s -> knots
    a_ms = math.sqrt(1.4 * 287.05287 * t_k)
    return a_ms / 0.514444


def ias_to_mach(ias_kt: float, alt_ft: float, oat_c: float | None = None) -> float:
    """Convert KIAS to approximate Mach number."""
    if ias_kt <= 0.0:
        return 0.0
    tas = ias_to_tas(ias_kt, alt_ft, oat_c)
    return tas / max(100.0, sound_speed_kt(alt_ft, oat_c))


def mach_to_ias(mach: float, alt_ft: float, oat_c: float | None = None) -> float:
    """Convert Mach number to approximate KIAS at altitude."""
    if mach <= 0.0:
        return 0.0
    tas = float(mach) * sound_speed_kt(alt_ft, oat_c)
    return tas_to_ias(tas, alt_ft, oat_c)


def mach_crossover_ft(ias_kt: float, mach: float) -> float:
    """Approximate altitude where constant KIAS equals constant Mach."""
    if ias_kt <= 0.0 or mach <= 0.0:
        return 0.0
    lo, hi = 0.0, 65000.0
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        if mach_to_ias(mach, mid) > ias_kt:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def scale_speed_for_weight(
    v_ref_kt: float, weight_lb: float, ref_weight_lb: float
) -> float:
    """Scale V-speed by sqrt(W / W_ref) within safe bounds [0.74, 1.03]."""
    if v_ref_kt <= 0.0 or weight_lb <= 0.0 or ref_weight_lb <= 0.0:
        return float(v_ref_kt or 0.0)
    factor = math.sqrt(max(0.55, min(1.05, float(weight_lb) / float(ref_weight_lb))))
    return float(v_ref_kt) * factor


def vne_at_da(vne_sl_kt: float, da_ft: float, derate_per_1000ft: float = 3.0) -> float:
    """Rotorcraft sea-level Vne derated for density altitude above 3,000 ft."""
    if vne_sl_kt <= 0.0:
        return 0.0
    excess_kft = max(0.0, (float(da_ft) - 3000.0) / 1000.0)
    return max(vne_sl_kt * 0.65, float(vne_sl_kt) - excess_kft * derate_per_1000ft)


def valid_ifr_level(
    feet: float,
    mag_track: float | None = None,
    ta_ft: float = 18000.0,
    rvsm_capable: bool = True,
    upward: bool | None = None,
) -> float:
    """Nearest valid ICAO/FAA semicircular level (4,000 ft parity above FL410)."""
    east = True if mag_track is None else (float(mag_track) % 360.0) < 180.0
    ft = float(feet)
    if ft <= float(ta_ft):
        step, base = 1000.0, 0.0
    elif ft > 41000.0:
        # FAA/ICAO direction-of-flight levels restart above FL410:
        # eastbound FL450/490/530..., westbound FL430/470/510....
        step, base = 4000.0, (45000.0 if east else 43000.0)
    elif not rvsm_capable and 29000.0 <= ft <= 41000.0:
        step, base = 4000.0, (29000.0 if east else 31000.0)
    else:
        step, base = 2000.0, (1000.0 if east else 0.0)
    if upward is True:
        return float(math.ceil((ft - base) / step) * step + base)
    if upward is False:
        return float(math.floor((ft - base) / step) * step + base)
    # Closest without rounding above a ceiling when upward is None (round down on tie).
    down = float(math.floor((ft - base) / step) * step + base)
    up = float(math.ceil((ft - base) / step) * step + base)
    return up if abs(up - ft) < abs(ft - down) else down


__all__ = [
    "density_altitude_from",
    "density_altitude_ft",
    "isa_temperature_c",
    "ias_to_mach",
    "ias_to_tas",
    "mach_crossover_ft",
    "mach_to_ias",
    "pressure_altitude_ft",
    "scale_speed_for_weight",
    "sound_speed_kt",
    "tas_to_ias",
    "valid_ifr_level",
    "vne_at_da",
]
