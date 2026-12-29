"""Real-world weather for the no-sim chain harness.

Fetches live METARs from aviationweather.gov (free, no key) and turns
them into the plant's wind and altimeter-setting state. Stations are
cached for twenty minutes; airports without their own METAR fall back
to the nearest reporting station inside a one-degree box, which is how
most small airfields worldwide still fly real weather.
"""

import json
import math
import threading
import time
import urllib.request

_CACHE: dict = {}
_CACHE_LOCK = threading.Lock()
CACHE_SECONDS = 20 * 60.0

_API = "https://aviationweather.gov/api/data/metar?ids={}&format=json"
_API_BBOX = ("https://aviationweather.gov/api/data/metar?"
             "bbox={},{},{},{}&format=json")


def _http_json(url: str, timeout: float = 12.0):
    try:
        req = urllib.request.Request(
            url, headers={"User-Agent": "meridianatc-nosim/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8", "replace"))
    except Exception:
        return None


def _hav_nm(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 3440.065
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = (math.sin(dp / 2.0) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2)
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def _parse(rows, lat: float, lon: float):
    best = None
    for row in rows or []:
        try:
            wspd = float(row.get("wspd") or 0.0)
        except (TypeError, ValueError):
            wspd = 0.0
        try:
            wdir = row.get("wdir")
            wdir = float(wdir) if wdir is not None else 0.0
        except (TypeError, ValueError):
            wdir = 0.0
        try:
            altim = float(row.get("altim") or 0.0)
        except (TypeError, ValueError):
            altim = 0.0
        dist = _hav_nm(lat, lon,
                       float(row.get("lat") or lat),
                       float(row.get("lon") or lon))
        cand = {
            "wind_from": wdir,
            "wind_kt": wspd,
            "qnh_hpa": altim if altim > 200.0 else 1013.25,
            "station": str(row.get("icaoId") or ""),
            "raw": str(row.get("rawOb") or ""),
            "dist_nm": round(dist, 1),
        }
        if best is None or dist < best["_dist"]:
            best = dict(cand, _dist=dist)
    if best is not None:
        best.pop("_dist", None)
    return best


def metar_for(ident: str, lat: float, lon: float):
    """Wind/QNH for an airport, cached; nearest-station fallback."""
    key = str(ident or "").upper()
    now = time.time()
    with _CACHE_LOCK:
        hit = _CACHE.get(key)
        if hit and now - hit[0] < CACHE_SECONDS:
            return hit[1]
    rows = _http_json(_API.format(key))
    result = _parse(rows, lat, lon) if rows else None
    if result is None:
        rows = _http_json(_API_BBOX.format(
            lat - 1.0, lon - 1.0, lat + 1.0, lon + 1.0))
        result = _parse(rows, lat, lon) if rows else None
    if result is not None:
        with _CACHE_LOCK:
            _CACHE[key] = (now, result)
    return result
