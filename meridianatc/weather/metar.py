"""Weather for ATIS and controller wind checks.

Two sources, in priority order:

1. **The simulator**, for the field the aircraft is at or about to touch.
   If the user has set custom weather in MSFS, or is flying a historical
   scenario, the real-world METAR is wrong and the ATIS must follow the sim.
   SimConnect reports *ambient* wind, pressure and temperature -- what is
   around the aeroplane -- so it is the field's weather only near the field
   (:func:`near_the_field`). Used everywhere, it read the jet stream out as a
   destination's surface wind.

2. **Real-world METAR** from the NOAA Aviation Weather Center, which is what
   MSFS live weather is itself derived from, or the nearest field's when this
   one does not report. Cached so a lost network connection does not stop the
   ATIS; a station that failed is not asked again for five minutes; and
   nothing on the reply path waits for a fetch.

The parser handles raw METAR text as well as the JSON API, because the raw
observation is the authoritative form and the API occasionally omits fields
that are present in it.
"""

from __future__ import annotations

import json
import logging
import math
import re
import threading
import time
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path

import requests

from ..atc.phraseology import Weather
from ..paths import data_dir

log = logging.getLogger(__name__)

AWC_URL = "https://aviationweather.gov/api/data/metar"
CACHE_PATH = data_dir() / "metar_cache.json"

HPA_PER_INHG = 33.8638866667

# Current weather for a decision: a METAR is issued at least hourly, so a
# report older than a cycle and a half is no longer trusted by the gates.
CURRENT_OBS_AGE_S = 75 * 60.0
# Cached observations survive a short network outage, but not a day.
CACHE_MAX_AGE_S = 3 * 3600.0

# A station that failed to answer is left alone for this long. Without it a
# field with no reporting station was asked on every look: one session in the
# logs asked for LFDU seventy-one times.
FAILURE_RETRY_S = 300.0

# What the observation service accepts as a station: four letters. Strips in
# the navigation data carry idents such as ES-0058 or a US "3W5", and sending
# those is a request that can only fail.
_RE_STATION = re.compile(r"[A-Z]{4}")


def reportable(station: str) -> bool:
    """Whether an ident is something the observation service could know."""
    return bool(_RE_STATION.fullmatch((station or "").strip().upper()))


def inhg_from_hpa(hpa: float) -> float:
    return float(hpa) / HPA_PER_INHG


def hpa_from_inhg(inhg: float) -> float:
    return float(inhg) * HPA_PER_INHG


# --------------------------------------------------------------------------
# raw METAR parsing
# --------------------------------------------------------------------------

_RE_WIND = re.compile(r"\b(\d{3}|VRB)(\d{2,3})(?:GP?(\d{2,3}))?(KT|MPS|KMH)\b")
_RE_WIND_VAR = re.compile(r"\b\d{3}V\d{3}\b")
_RE_VIS_SM = re.compile(r"\b([MP]?)(\d{1,2})?\s?(\d/\d)?SM\b")
_RE_TEMP = re.compile(r"\b(M?\d{2})/(M?\d{2})\b")
_RE_ALTIM_IN = re.compile(r"\bA(\d{4})\b")
_RE_ALTIM_HPA = re.compile(r"\bQ(\d{4})\b")
_RE_CLOUD = re.compile(r"\b(FEW|SCT|BKN|OVC|VV)(\d{3})(CB|TCU)?\b")
_RE_VV_UNKNOWN = re.compile(r"\bVV///\b")
_RE_WS = re.compile(r"\b(?:WS|WSH)\b")
_RE_LLWS = re.compile(r"\bLLWS\b")
_RE_CONVECTIVE = re.compile(
    r"(?:^|\s)[-+]?(?:VCTS|TS\w*|GR|SQ|FC)(?=\s|$)"
    r"|\b(?:FEW|SCT|BKN|OVC|VV)\d{3}CB\b"
)
_RE_TIME = re.compile(r"\b(\d{2})(\d{2})(\d{2})Z\b")


def _obs_epoch(raw: str, now: float) -> float | None:
    """The DDHHMMZ observation time of a METAR, as epoch seconds.

    Days are issued without a month, so the stamp that lands in the
    future is yesterday's month -- a report made on day 1 read on day
    31 belongs to last month, not tomorrow.
    """
    m = _RE_TIME.search(raw or "")
    if not m:
        return None
    day, hour, minute = (int(group) for group in m.groups())
    if not (1 <= day <= 31 and 0 <= hour <= 23 and 0 <= minute <= 59):
        return None
    try:
        parts = time.gmtime(now)
    except (OverflowError, OSError, ValueError):
        return None
    for month_back in (0, -1):
        month = parts.tm_mon + month_back
        year = parts.tm_year + (month - 1) // 12
        month = (month - 1) % 12 + 1
        try:
            stamp = datetime(year, month, day, hour, minute,
                             tzinfo=UTC).timestamp()
        except (OverflowError, ValueError):
            continue
        if stamp <= now + 3600.0:
            return stamp
    return None


def observation_age_s(observed_utc: str, now: float | None = None) -> float | None:
    """Age in seconds of a DDHHMMZ observation stamp, or None if unreadable."""
    text = str(observed_utc or "").strip().upper()
    if not re.fullmatch(r"\d{6}Z", text):
        return None
    now = time.time() if now is None else float(now)
    stamp = _obs_epoch(text, now)
    if stamp is None:
        return None
    return max(0.0, now - stamp)
# A METAR present-weather group is one whitespace token: an intensity mark
# and/or a descriptor (MI PR BC DR BL SH TS FZ), then the phenomena (DZ RA
# SN SG IC PL GR GS UP BR FG FU VA DU SA HZ PO SQ FC SS DS). "-RASN" is
# rain and snow together, not "-RA" alone; a bare TS is a thunderstorm.
# Vicinity (VC) and recent (RE) groups are kept too -- a storm ten miles
# off still counts as the weather. VC wraps the same group or stands with
# SH or TS alone ("VCSH", "VCTS"); RE takes it without the intensity mark
# ("RESHRA", "RETS").
_RE_WX = re.compile(
    r"[-+]?(?:MI|PR|BC|DR|BL|SH|TS|FZ)?"
    r"(?:DZ|RA|SN|SG|IC|PL|GR|GS|UP|BR|FG|FU|VA|DU|SA|HZ|PO|SQ|FC|SS|DS)+"
    r"|[-+]?TS"
    r"|VC(?:(?:MI|PR|BC|DR|BL|SH|TS|FZ)?"
    r"(?:DZ|RA|SN|SG|IC|PL|GR|GS|UP|BR|FG|FU|VA|DU|SA|HZ|PO|SQ|FC|SS|DS)+"
    r"|SH|TS)"
    r"|RE(?:MI|PR|BC|DR|BL|SH|TS|FZ)?"
    r"(?:DZ|RA|SN|SG|IC|PL|GR|GS|UP|BR|FG|FU|VA|DU|SA|HZ|PO|SQ|FC|SS|DS|TS)+")


def weather_tokens(body: str) -> list[str]:
    """The present/recent/vicinity weather groups in a METAR body.

    Whole tokens only, and only where weather can appear: groups follow
    the wind (or, a report without one, the observation time). That
    position is what keeps a station ident out of the list -- a four-
    letter ident can be a legal weather token: FURA reads as smoke and
    rain, DURA as dust and rain.
    """
    m = _RE_WIND.search(body) or _RE_TIME.search(body)
    if m:
        tail = body[m.end():]
    else:
        # No wind or time to anchor on: the first token is the station
        # ident, never a weather group, even when it spells one.
        parts = body.split(None, 1)
        tail = parts[1] if len(parts) > 1 else ""
    return [token for token in tail.split() if _RE_WX.fullmatch(token)]

CLOUD_WORDS = {
    "FEW": "few clouds at",
    "SCT": "scattered clouds at",
    "BKN": "broken clouds at",
    "OVC": "overcast at",
    "VV": "indefinite ceiling",
}


def _num(text: str) -> float:
    """Parse a METAR signed number, where a leading M means minus."""
    text = text.strip()
    return -float(text[1:]) if text.upper().startswith("M") else float(text)


def parse_metar(raw: str) -> Weather:
    """Parse a raw METAR observation into a :class:`Weather`."""
    wx = Weather(raw=raw or "")
    if not raw:
        return wx
    text = raw.upper()

    # Everything after RMK is a coded remark, not part of the observation.
    body = text.split(" RMK", 1)[0]
    # So is everything from the trend forecast onward. A TEMPO ceiling is
    # a forecast of what may happen inside the validity period, not the
    # sky observed in the report; parsing it as a current cloud group made
    # EBLG's "BKN045 TEMPO BKN003" a 300 ft overcast and turned VFR
    # departures away from weather that was not there yet.
    trend = re.search(r"\b(?:NOSIG|BECMG|TEMPO|PROB30|PROB40)\b", body)
    if trend:
        body = body[:trend.start()]

    m = _RE_TIME.search(body)
    if m:
        wx.observed_utc = "".join(m.groups()) + "Z"

    m = _RE_WIND.search(body)
    if m:
        direction, speed, gust, unit = m.groups()
        factor = {"KT": 1.0, "MPS": 1.94384, "KMH": 0.539957}[unit]
        wx.wind_dir = 0.0 if direction == "VRB" else float(direction)
        wx.wind_kt = float(speed) * factor
        wx.gust_kt = float(gust) * factor if gust else 0.0
        if direction == "VRB":
            # Not a wind from the north: no direction at all. Read as 360 it
            # chose the northerly runway in every light variable wind.
            wx.variable = True
            wx.remarks = (wx.remarks + " variable").strip()
    if _RE_WIND_VAR.search(body):
        # "200V290": swinging between those two directions, which is a
        # variable wind however strong the mean.
        wx.variable = True
    if _RE_WS.search(body) or _RE_LLWS.search(text):
        # A WS/WSH group (e.g. "WS ALL RWY") or a low-level windshear remark.
        wx.remarks = (wx.remarks + " windshear").strip()

    if re.search(r"\bCAVOK\b", body):
        wx.visibility_sm = 10.0
        wx.clouds = []
    else:
        vis = _parse_visibility(body)
        if vis is not None:
            wx.visibility_sm = vis

    m = _RE_TEMP.search(body)
    if m:
        wx.temperature_c = _num(m.group(1))
        wx.dewpoint_c = _num(m.group(2))

    m = _RE_ALTIM_IN.search(body)
    if m:
        wx.altimeter_inhg = float(m.group(1)) / 100.0
        wx.qnh_hpa = hpa_from_inhg(wx.altimeter_inhg)
    else:
        m = _RE_ALTIM_HPA.search(body)
        if m:
            wx.qnh_hpa = float(m.group(1))
            wx.altimeter_inhg = inhg_from_hpa(wx.qnh_hpa)

    clouds: list[tuple[str, int]] = []
    for cover, height, kind in _RE_CLOUD.findall(body):
        clouds.append((cover, int(height) * 100))
        if kind == "CB":
            wx.cb = True
    if _RE_VV_UNKNOWN.search(body):
        # Indefinite ceiling, vertical visibility not measurable.
        clouds.append(("VV", 0))
    if re.search(r"\b(?:CLR|SKC|NCD|NSC)\b", body):
        clouds = []
    wx.clouds = sorted(clouds, key=lambda c: c[1])

    wx.present = " ".join(weather_tokens(body))

    return wx


def usable_metar(raw: str) -> bool:
    """Whether raw text carries an observation time and wind worth trusting."""
    text = (raw or "").upper()
    return bool(_RE_TIME.search(text) and _RE_WIND.search(text))


def convective_weather(weather: Weather | None) -> bool:
    """Explicit thunderstorm, hail, squall, funnel or CB evidence in a report."""
    if weather is None:
        return False
    if getattr(weather, "cb", False):
        return True
    present = (getattr(weather, "present", "") or "").upper()
    body = (getattr(weather, "raw", "") or "").upper().split(" RMK", 1)[0]
    body = re.split(r"\b(?:TEMPO|BECMG|PROB\d{2})\b", body, maxsplit=1)[0]
    return bool(_RE_CONVECTIVE.search(f"{present} {body}"))


def _parse_visibility(body: str) -> float | None:
    """Visibility in statute miles, from either US or metric encoding."""
    # 9999 is the metric "ten kilometres or better" marker, but only as a
    # token of its own -- inside an RVR group (R36/9999N) it says nothing
    # about how far the pilot can see.
    if any(token in ("9999", "9999NDV") for token in body.split()):
        return 10.0
    m = _RE_VIS_SM.search(body)
    if m and (m.group(2) or m.group(3)):
        whole = float(m.group(2)) if m.group(2) else 0.0
        if m.group(3):
            num, _, den = m.group(3).partition("/")
            den_f = float(den)
            if den_f == 0.0:
                return None
            whole += float(num) / den_f
        return whole
    # Metric visibility is a bare four-digit group, but so are many other
    # things, so only accept it where a visibility group can legally appear.
    for token in body.split():
        if re.fullmatch(r"\d{4}", token):
            return float(token) / 1609.34
    return None


# --------------------------------------------------------------------------
# sources
# --------------------------------------------------------------------------


@dataclass
class WeatherSample:
    weather: Weather
    source: str            # "sim" / "metar" / "cache" / "default"
    station: str = ""
    observed_utc: str = ""
    age_s: float = 0.0


class WeatherProvider:
    """Fetches and caches weather, preferring the simulator's own conditions."""

    def __init__(
        self,
        cache_path: Path | None = None,
        refresh_s: float = 600.0,
        timeout_s: float = 8.0,
        online: bool = True,
    ):
        # Looked up when the provider is made rather than when the module is
        # read, so the test suite can put it somewhere other than the
        # pilot's own cache (tests/conftest.py).
        self.cache_path = Path(cache_path if cache_path is not None
                               else CACHE_PATH)
        self.refresh_s = refresh_s
        self.timeout_s = timeout_s
        self.online = online
        self._lock = threading.Lock()
        self._memory: dict[str, tuple[float, Weather, str]] = {}
        # When each station last failed, so it is not asked again at once.
        self._failed: dict[str, float] = {}
        # Stations being fetched on a worker, so a second caller does not
        # start a second fetch of the same one.
        self._inflight: set[str] = set()
        # Stations the service has no report for at all (an HTTP 204: no
        # METAR, TAF or station entry -- Kortrijk is one). Not asked again
        # for the rest of the session, rather than every FAILURE_RETRY_S.
        self._no_report: set[str] = set()
        self._load_cache()

    # -- cache ---------------------------------------------------------

    def _load_cache(self) -> None:
        if not self.cache_path.exists():
            return
        try:
            data = json.loads(self.cache_path.read_text(encoding="utf-8"))
        except Exception as exc:
            log.warning("could not read weather cache: %s", exc)
            return
        if not isinstance(data, dict):
            log.warning("weather cache is not a mapping; ignoring it")
            return
        now = time.time()
        for station, entry in data.items():
            if not isinstance(entry, dict):
                continue
            # METARs are issued at least hourly; a cache file surviving a
            # restart must not serve last week's sky as this hour's.
            raw = entry.get("raw", "")
            fetched = entry.get("fetched", 0.0)
            if not isinstance(raw, str) or isinstance(fetched, bool):
                continue
            if not usable_metar(raw):
                continue
            try:
                fetched_f = float(fetched or 0.0)
            except (TypeError, ValueError, OverflowError):
                continue
            if now - fetched_f > CACHE_MAX_AGE_S:
                continue
            obs = _obs_epoch(raw, now)
            if obs is None or now - obs > CACHE_MAX_AGE_S:
                continue
            wx = parse_metar(raw)
            self._memory[str(station).strip().upper()] = (fetched_f, wx, raw)

    def _save_cache(self) -> None:
        try:
            import os

            self.cache_path.parent.mkdir(parents=True, exist_ok=True)
            with self._lock:
                items = list(self._memory.items())
            payload = {
                station: {"fetched": fetched, "raw": raw}
                for station, (fetched, _wx, raw) in items
                if raw and usable_metar(raw)
            }
            tmp = self.cache_path.with_name(
                f".{self.cache_path.name}.{os.getpid()}.{threading.get_ident()}.tmp")
            tmp.write_text(json.dumps(payload, indent=1), encoding="utf-8")
            os.replace(tmp, self.cache_path)
        except Exception as exc:
            log.debug("could not write weather cache: %s", exc)

    # -- fetch ---------------------------------------------------------

    def metar(self, station: str, force: bool = False,
              wait: bool = True) -> WeatherSample:
        """Real-world observation for an ICAO station.

        ``wait=False`` is for anything on the reply path or the situation
        loop: a fetch that is due is started on a worker and whatever is
        already known is returned at once. The timeout is eight seconds, and
        a controller who answers eight seconds late has not answered.
        """
        station = (station or "").strip().upper()
        if not reportable(station):
            return WeatherSample(Weather(), "default", station)

        now = time.time()
        with self._lock:
            cached = self._memory.get(station)
            failed_at = self._failed.get(station)
        # Two different clocks: a fetch is due when the *fetch* is old,
        # since a METAR is an hourly publication and a fresh download of
        # last hour's report is still fresh -- while the report itself
        # stops counting as current weather when the *observation* is
        # older than a cycle and a half.
        obs_age = (now - (_obs_epoch(cached[2], now) or cached[0])
                   if cached else float("inf"))
        fetch_age = now - cached[0] if cached else float("inf")
        if cached and not force and fetch_age < self.refresh_s \
                and obs_age < CURRENT_OBS_AGE_S:
            return WeatherSample(cached[1], "metar", station,
                                 observed_utc=cached[1].observed_utc,
                                 age_s=obs_age)

        recently_failed = (failed_at is not None and not force
                           and (now - failed_at) < FAILURE_RETRY_S)
        with self._lock:
            unknown = station in self._no_report
        if self.online and not recently_failed and not unknown:
            if not wait:
                self._fetch_in_background(station)
            else:
                fetched = self._fetch_and_store(station)
                if fetched is not None:
                    return WeatherSample(fetched, "metar", station,
                                         observed_utc=fetched.observed_utc)

        return self._known(station, now)

    def _known(self, station: str, now: float) -> WeatherSample:
        """Whatever is already in hand, while it is still recent enough."""
        with self._lock:
            cached = self._memory.get(station)
        if cached:
            served = min(cached[0], _obs_epoch(cached[2], now) or cached[0])
            age = now - served
            if 0.0 <= age <= CACHE_MAX_AGE_S:
                return WeatherSample(cached[1], "cache", station,
                                     observed_utc=cached[1].observed_utc,
                                     age_s=age)
        return WeatherSample(Weather(), "default", station)

    def _fetch_and_store(self, station: str) -> Weather | None:
        fetched = self._fetch(station)
        now = time.time()
        if fetched is None:
            with self._lock:
                self._failed[station] = now
            return None
        raw, wx = fetched
        with self._lock:
            self._memory[station] = (now, wx, raw)
            self._failed.pop(station, None)
        self._save_cache()
        return wx

    def _fetch_in_background(self, station: str) -> None:
        with self._lock:
            if station in self._inflight:
                return
            self._inflight.add(station)

        def run() -> None:
            try:
                self._fetch_and_store(station)
            finally:
                with self._lock:
                    self._inflight.discard(station)

        try:
            threading.Thread(target=run, name=f"metar-{station}",
                             daemon=True).start()
        except RuntimeError:
            with self._lock:
                self._inflight.discard(station)

    def _get(self, station: str):
        return requests.get(
            AWC_URL,
            params={"ids": station, "format": "json"},
            timeout=self.timeout_s,
            headers={"User-Agent": "meridianatc/1.0"},
        )

    def _fetch_from_service(self, station: str) -> tuple[str, Weather] | None:
        try:
            response = self._get(station)
            response.raise_for_status()
            if response.status_code == 204:
                # No content: the service has nothing for this station, which
                # is an answer and not a failure. It used to be read as JSON
                # and logged as "METAR fetch failed ... Expecting value".
                with self._lock:
                    self._no_report.add(station)
                log.info("METAR: aviationweather.gov has no METAR for %s; "
                         "not asked again this session", station)
                return None
            rows = response.json()
        except Exception as exc:
            log.info("METAR fetch failed for %s: %s", station, exc)
            return None
        if not isinstance(rows, list) or not rows:
            return None

        row = rows[0]
        if not isinstance(row, dict):
            return None
        raw = str(row.get("rawOb") or "")
        if not usable_metar(raw):
            log.info("METAR for %s is missing or malformed; ignored", station)
            return None
        wx = parse_metar(raw)

        # The API carries a few fields more reliably than the raw text, but
        # the raw altimeter -- either Q or A -- is authoritative when present.
        raw_upper = raw.upper()
        try:
            if (row.get("altim") is not None
                    and not (_RE_ALTIM_IN.search(raw_upper)
                             or _RE_ALTIM_HPA.search(raw_upper))):
                altim = float(row["altim"])
                if math.isfinite(altim) and 800.0 <= altim <= 1100.0:
                    wx.qnh_hpa = altim
                    wx.altimeter_inhg = inhg_from_hpa(wx.qnh_hpa)
            if row.get("temp") is not None:
                temp = float(row["temp"])
                if math.isfinite(temp) and -90.0 <= temp <= 60.0:
                    wx.temperature_c = temp
            if row.get("dewp") is not None:
                dewp = float(row["dewp"])
                if math.isfinite(dewp) and -90.0 <= dewp <= 60.0:
                    wx.dewpoint_c = dewp
        except (TypeError, ValueError, OverflowError):
            pass
        return raw, wx

    # Separate names so the test suite can switch the network off by
    # replacing ``_fetch`` (tests/conftest.py) and still reach the real one.
    _fetch = _fetch_from_service

    def nearest_metar(self, lat: float, lon: float, navdb, max_nm: float = 90.0,
                      wait: bool = True) -> WeatherSample:
        """METAR from the nearest field likely to have one.

        Small strips do not report, so only fields with scheduled service or a
        published weather frequency are tried, nearest first. Without
        waiting, no more than two fetches are started per call: the next call
        finds them answered, and twelve threads for one wind is not a lookup.
        """
        candidates = navdb.nearest_airports(lat, lon, limit=12, max_nm=max_nm, min_rank=1)
        started = 0
        for airport, _d in candidates:
            if not reportable(airport.icao):
                continue
            if airport.size_rank < 2 and not airport.scheduled:
                continue
            with self._lock:
                known = airport.icao.upper() in self._memory
            if not wait and not known:
                if started >= 2:
                    continue
                started += 1
            sample = self.metar(airport.icao, wait=wait)
            if sample.source in ("metar", "cache") and sample.weather.raw:
                return sample
        return WeatherSample(Weather(), "default")


# Fields the simulator must actually have published before its ambient
# conditions may replace a real observation. AircraftState carries sensible-
# looking defaults for all of them (15 C, 1013.25 hPa, 16000 m, calm wind);
# without this gate a manual/replay aircraft or a simulator connection before
# its weather datarefs arrive looks like clear VFR and overwrites the METAR.
_SIM_WEATHER_SOURCES = frozenset(("simconnect", "xplane"))
_SIM_WEATHER_FIELDS = (
    "sea_level_pressure_hpa",
    "ambient_temperature_c",
    "ambient_visibility_m",
    "ambient_wind_direction",
    "ambient_wind_velocity",
)


def _sim_weather_published(state) -> bool:
    """Whether *state* carries ambient weather the simulator really answered."""
    source = str(getattr(state, "source", "") or "").strip().lower()
    if source not in _SIM_WEATHER_SOURCES:
        return False
    if not getattr(state, "connected", False):
        return False
    unavailable = set(getattr(state, "unavailable", ()) or ())
    return not any(field in unavailable for field in _SIM_WEATHER_FIELDS)


def weather_from_sim(state) -> Weather | None:
    """Build a :class:`Weather` from what the simulator reports.

    Returns ``None`` when the sim is not supplying usable values, so the caller
    can fall back to a real-world observation.
    """
    if state is None or not _sim_weather_published(state):
        return None
    try:
        pressure = float(getattr(state, "sea_level_pressure_hpa", 0.0) or 0.0)
        direction = float(getattr(state, "ambient_wind_direction", 0.0) or 0.0)
        speed = float(getattr(state, "ambient_wind_velocity", 0.0) or 0.0)
        temperature_raw = getattr(state, "ambient_temperature_c", None)
        temperature = 15.0 if temperature_raw is None else float(temperature_raw)
        humidity_raw = getattr(state, "ambient_humidity_pct", None)
        humidity = 60.0 if humidity_raw is None else float(humidity_raw)
        visibility_raw = getattr(state, "ambient_visibility_m", None)
        visibility_m = None if visibility_raw is None else float(visibility_raw)
    except (TypeError, ValueError, OverflowError):
        return None
    if not (math.isfinite(pressure) and 800.0 <= pressure <= 1100.0):
        return None
    if not (math.isfinite(direction) and math.isfinite(speed)
            and 0.0 <= speed <= 250.0):
        return None
    if not (math.isfinite(temperature) and -90.0 <= temperature <= 60.0):
        return None
    if not math.isfinite(humidity):
        humidity = 60.0
    humidity = max(0.0, min(100.0, humidity))
    if visibility_m is not None and (
            not math.isfinite(visibility_m) or visibility_m < 0.0):
        return None

    wx = Weather()
    wx.wind_dir = direction % 360.0
    wx.wind_kt = speed
    wx.qnh_hpa = pressure
    wx.altimeter_inhg = inhg_from_hpa(pressure)
    wx.temperature_c = temperature
    wx.dewpoint_c = wx.temperature_c - max(0.0, (100.0 - humidity) / 5.0)
    wx.visibility_sm = 10.0 if visibility_m is None else max(
        0.0, min(10.0, visibility_m / 1609.34))
    wx.raw = ""
    return wx


# How close the aeroplane has to be for the simulator's ambient values to be
# the field's: the local flying area, and about a circuit's height. Ten miles
# is still the sky the arriving aeroplane is actually flying in; beyond either
# limit the sim is reporting the wind somewhere the field's windsock is not.
NEAR_FIELD_NM = 15.0
NEAR_FIELD_AGL_FT = 2500.0
# The ambient wind is the wind at the aeroplane, and on a short final that is
# not the surface wind: below this, or on the ground, it is close enough.
SURFACE_WIND_AGL_FT = 500.0


def _above_airport_ft(state, airport) -> float:
    """Height above the field, preferring the simulator's AGL report."""
    raw_agl = getattr(state, "altitude_agl_ft", None)
    if raw_agl is not None:
        return float(raw_agl)
    elevation = float(getattr(airport, "elev_ft", 0.0) or 0.0)
    return max(0.0, float(state.altitude_ft or 0.0) - elevation)


def at_the_surface(state, airport) -> bool:
    """On the ground, or low enough that the wind here is the windsock's."""
    if not near_the_field(state, airport):
        return False
    return bool(state.on_ground) or _above_airport_ft(state, airport) <= SURFACE_WIND_AGL_FT


# The circuit: where a field with no report of its own takes the
# simulator's wind in the air as well. Kortrijk's AFIS read Lille's
# 200/32G45 to the circuit while the simulator was calm.
CIRCUIT_NM = 5.0
CIRCUIT_AGL_FT = 3000.0


def in_the_circuit(state, airport) -> bool:
    """Within 5 nm of the field and 3,000 ft above it, or on it."""
    if state is None or airport is None or not getattr(state, "has_position", False):
        return False
    if state.distance_to(airport.lat, airport.lon) > CIRCUIT_NM:
        return False
    return bool(state.on_ground) or _above_airport_ft(state, airport) <= CIRCUIT_AGL_FT


def near_the_field(state, airport) -> bool:
    """Whether the aeroplane is at a field or about to touch down on it."""
    if state is None or airport is None or not getattr(state, "has_position", False):
        return False
    if state.distance_to(airport.lat, airport.lon) > NEAR_FIELD_NM:
        return False
    return bool(state.on_ground) or _above_airport_ft(state, airport) <= NEAR_FIELD_AGL_FT


def merge_weather(sim: Weather | None, real: WeatherSample,
                  surface: bool = True, wind: bool = True) -> WeatherSample:
    """Prefer the simulator's conditions, filling gaps from the observation.

    The sim knows wind and pressure exactly, because that is what the aircraft
    is flying in. It does not report cloud layers in a form worth reading on
    an ATIS, so those come from the observation.

    ``surface=False`` is an aeroplane in the air near the field: its wind is
    close enough to the field's, its temperature is not -- two degrees a
    thousand feet is a new ATIS letter on every circuit -- so the thermometer
    stays the observation's while there is one.

    ``wind=False`` is the same for the wind: on a short final at 1500 ft the
    simulator's wind is the wind at 1500 ft, which the landing clearance read
    out as the surface wind. The observation's is kept until the aeroplane is
    on the ground or below :data:`SURFACE_WIND_AGL_FT`.
    """
    if sim is None:
        return real
    temperature, dewpoint = sim.temperature_c, sim.dewpoint_c
    if not surface and real.source != "default":
        temperature = real.weather.temperature_c
        dewpoint = real.weather.dewpoint_c
    use_sim_wind = wind or real.source == "default"
    # The simulator's ambient feed has visibility, wind, pressure and
    # temperature but no cloud layers or present-weather group; an empty
    # ``clouds``/``present`` there means "not published", never "clear".
    # Dropping the observation's ceiling or thunderstorm on that basis turned
    # OVC006 and 10SM TSRA into clear VFR. Keep the observation's obscuration
    # always; the sim still owns the fields it actually publishes.
    observed = f"{real.source} {real.station}".strip()
    observed_utc = (getattr(real.weather, "observed_utc", "") or
                    getattr(real, "observed_utc", "") or "")
    merged = Weather(
        wind_dir=sim.wind_dir if use_sim_wind else real.weather.wind_dir,
        wind_kt=sim.wind_kt if use_sim_wind else real.weather.wind_kt,
        gust_kt=sim.gust_kt if use_sim_wind else real.weather.gust_kt,
        variable=False if use_sim_wind else real.weather.variable,
        visibility_sm=sim.visibility_sm,
        altimeter_inhg=sim.altimeter_inhg,
        qnh_hpa=sim.qnh_hpa,
        temperature_c=temperature,
        dewpoint_c=dewpoint,
        clouds=real.weather.clouds,
        present=real.weather.present,
        cb=real.weather.cb,
        raw=real.weather.raw,
        wind_from=dict.fromkeys(("direction", "speed", "gust"),
                                "sim" if use_sim_wind else observed),
        observed_utc=observed_utc,
    )
    return WeatherSample(merged, "sim", real.station, observed_utc,
                         age_s=real.age_s)


def flight_category(wx: Weather) -> str:
    """VFR / MVFR / IFR / LIFR, from ceiling and visibility."""
    ceiling = 99999
    for cover, height in wx.clouds:
        if cover in ("BKN", "OVC", "VV"):
            ceiling = min(ceiling, height)
    vis = wx.visibility_sm
    if ceiling < 500 or vis < 1:
        return "LIFR"
    if ceiling < 1000 or vis < 3:
        return "IFR"
    if ceiling <= 3000 or vis <= 5:
        return "MVFR"
    return "VFR"
