"""The hour of day where the aeroplane is, not where the computer is.

A field's traffic rhythm, a purser's "the local time is", and the cabin
lights dimming for a night departure are the field's own clock's
business -- the host's timezone was reading them for wherever the PC
happened to sit, which said "good evening" at fields where it was three
in the morning. No civil timezone table is carried in the navdata, so
the hour is solar: UTC plus the longitude's fifteenth of a day. That is
inside an hour of the civil clock almost everywhere, and exact on the
meridian each timezone is pinned to. The same trick afis's sun angle
uses, pulled apart so traffic and the cabin can share it.

The UTC half of that sum is the simulator's own clock where the sim
reports one: X-Plane's ``sim/time/zulu_time_sec`` and MSFS's ``ZULU
TIME`` are seconds since Zulu midnight, published onto every state
snapshot by the engine's telemetry lane. Flying a night approach at
real-world noon then greets the field at its own night hour, not the
PC's lunch break. With no sim clock published -- a manual source, a
replay, tests -- the host's UTC stands in, exactly as before.
"""

from __future__ import annotations

import math
import threading
import time
from datetime import UTC, datetime

# The simulator's clock, written by the engine on every published
# AircraftState and read by everything time-of-day below. Seconds since
# Zulu/local midnight; None until a source that reports them connects,
# and cleared again when one that does not takes over.
_clock_lock = threading.Lock()
_zulu_seconds: float | None = None
_local_seconds: float | None = None
# Anchored UTC midnight for sim_epoch() so elapsed-time checks stay
# continuous across both sim Zulu midnight and host UTC midnight.
_epoch_day_base: float | None = None


def _coerce_seconds(value: float | None) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        secs = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    if not math.isfinite(secs):
        return None
    return secs % 86400.0


def publish_sim_time(zulu_seconds: float | None,
                     local_seconds: float | None = None) -> None:
    """Record the sim clock carried by the newest state snapshot.

    Called on every published ``AircraftState``. A source that reports
    no clock (or non-finite values) clears the pair, so a disconnected
    sim's last answer cannot keep the field on its old hour.
    """
    global _zulu_seconds, _local_seconds, _epoch_day_base
    zulu = _coerce_seconds(zulu_seconds)
    local = _coerce_seconds(local_seconds)
    with _clock_lock:
        if zulu is None:
            _epoch_day_base = None
        elif _zulu_seconds is None or _epoch_day_base is None:
            now = time.time()
            _epoch_day_base = now - now % 86400.0
        else:
            delta = zulu - _zulu_seconds
            if delta < -43200.0:
                _epoch_day_base += 86400.0
            elif delta > 43200.0:
                _epoch_day_base -= 86400.0
        _zulu_seconds = zulu
        _local_seconds = local


def sim_zulu_seconds() -> float | None:
    """Seconds since Zulu midnight on the sim's clock, or None."""
    with _clock_lock:
        return _zulu_seconds


def sim_local_seconds() -> float | None:
    """Seconds since local midnight on the sim's clock, or None."""
    with _clock_lock:
        return _local_seconds


def sim_utc_hour() -> float | None:
    """The sim's Zulu hour of day, 0.0 <= h < 24.0, or None."""
    zulu = sim_zulu_seconds()
    return None if zulu is None else zulu / 3600.0


def sim_hhmm_utc() -> int | None:
    """The sim's Zulu time as an HHMM int, for apt.dat flow windows.

    Row 1004 writes its windows as 0000-2400 clock figures; the flows
    model compares them as ints, so 14:35 Zulu is 1435 here.
    """
    zulu = sim_zulu_seconds()
    if zulu is None:
        return None
    total = int(zulu) % 86400
    return (total // 3600) * 100 + (total % 3600) // 60


def sim_utc_now() -> datetime | None:
    """A datetime on the sim's Zulu clock, or None where none is published.

    The sim reports a time of day, not a date, so today's real date is
    kept and only the clock face is the sim's -- close enough for the
    checks that read it (a flight sim's date tracks the real one; its
    hour is what the pilot sets).
    """
    zulu = sim_zulu_seconds()
    if zulu is None:
        return None
    total = int(zulu) % 86400
    now = datetime.now(UTC)
    return now.replace(hour=total // 3600, minute=(total % 3600) // 60,
                       second=total % 60, microsecond=0)


def sim_epoch() -> float:
    """``time.time()``'s shape, keeping the sim's Zulu clock.

    ``time.gmtime(sim_epoch())`` reads the sim's time of day, so a
    subsystem that keeps epochs -- a hold's issue time, the "expect
    further clearance at" a sequence says -- can keep one clock while
    the wall time it names is the field's. Elapsed-time comparisons
    stay honest: the shift moves with the sim clock, so a time-accelerated
    sim ages its holds faster, as the world does. With no sim clock
    published it is ``time.time()`` itself.
    """
    with _clock_lock:
        zulu = _zulu_seconds
        base = _epoch_day_base
    if zulu is None or base is None:
        return time.time()
    return base + zulu


def field_hour(lon_deg: float, utc_seconds: float | None = None) -> float:
    """The local hour at a longitude, 0.0 <= h < 24.0, solar.

    UTC -- the sim's Zulu clock where it reports one, else the host's,
    which is right whatever zone it is pretending to be in -- plus the
    longitude's share of a day. Only the time of day is read off the
    epoch figure, so the sim's seconds-since-midnight and a real epoch
    second answer the same.
    """
    if utc_seconds is None:
        sim = sim_zulu_seconds()
        utc_seconds = sim if sim is not None else time.time()
    utc = time.gmtime(utc_seconds)
    return (utc.tm_hour + utc.tm_min / 60.0 + utc.tm_sec / 3600.0
            + float(lon_deg or 0.0) / 15.0) % 24.0


def host_hour() -> float:
    """The computer's own local hour: the fallback when no field and no
    aeroplane can say where they are."""
    t = time.localtime()
    return t.tm_hour + t.tm_min / 60.0


__all__ = ["field_hour", "host_hour", "publish_sim_time", "sim_epoch",
           "sim_hhmm_utc", "sim_local_seconds", "sim_utc_hour",
           "sim_utc_now", "sim_zulu_seconds"]
