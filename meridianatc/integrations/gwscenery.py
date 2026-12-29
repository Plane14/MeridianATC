"""X-Plane Scenery Gateway downloads: an airport's apt.dat where no local
X-Plane install describes it.

The Gateway serves the same community airport packs X-Plane's own global
airports are built from. Each airport is downloaded once into a synthetic
scenery root (``data_root()/gateway-scenery``) laid out exactly as X-Plane's
``Custom Scenery`` so :class:`XPlaneGround` reads it with no change to the
parsing path: ``GW_<ICAO>/Earth nav data/apt.dat`` per pack. Airports the
Gateway does not cover are negative-cached so they are never asked for
twice.
"""

from __future__ import annotations

import base64
import io
import json
import logging
import os
import time
import urllib.request
import zipfile
from pathlib import Path

from ..paths import data_root

log = logging.getLogger(__name__)

GATEWAY_API = "https://gateway.x-plane.com/apiv1"
NEGATIVE_TTL_S = 30 * 86400
HTTP_TIMEOUT = 45


def gateway_root() -> Path:
    """The synthetic X-Plane-like root the downloaded packs live under."""
    root = data_root() / "gateway-scenery"
    try:
        (root / "Resources" / "plugins").mkdir(parents=True, exist_ok=True)
        (root / "Custom Scenery").mkdir(parents=True, exist_ok=True)
    except OSError:
        pass
    return root


def _fetch_json(url: str) -> dict | None:
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "MeridianATC/1.0"})
        with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as resp:
            return json.loads(resp.read().decode("utf-8", "replace"))
    except Exception as exc:
        log.info("gateway: %s: %s", url.rsplit("/", 1)[-1], exc)
        return None


def _extract_apt_text(pack_bytes: bytes) -> str | None:
    try:
        zf = zipfile.ZipFile(io.BytesIO(pack_bytes))
    except zipfile.BadZipFile:
        return None
    names = zf.namelist()
    direct = [n for n in names if n.endswith("apt.dat")]
    try:
        if direct:
            return zf.read(direct[0]).decode("utf-8", "replace")
        for n in names:
            if not n.endswith(".zip"):
                continue
            try:
                inner = zipfile.ZipFile(io.BytesIO(zf.read(n)))
            except zipfile.BadZipFile:
                continue
            apt = [m for m in inner.namelist() if m.endswith("apt.dat")]
            if apt:
                return inner.read(apt[0]).decode("utf-8", "replace")
    except (OSError, KeyError, zipfile.BadZipFile):
        return None
    return None


def download_pack_text(icao: str) -> str | None:
    """The raw apt.dat text of the airport's recommended Gateway pack."""
    icao = icao.upper()
    meta = _fetch_json(f"{GATEWAY_API}/airport/{icao}")
    if meta is None:
        return None
    rec = (meta.get("airport") or {}).get("recommendedSceneryId")
    if not rec:
        return None
    scenery = _fetch_json(f"{GATEWAY_API}/scenery/{rec}")
    if scenery is None:
        return None
    blob = (scenery.get("scenery") or {}).get("masterZipBlob")
    if not blob:
        return None
    try:
        raw = base64.b64decode(blob)
    except Exception:
        return None
    return _extract_apt_text(raw)


def _negative_path(root: Path, icao: str) -> Path:
    return root / "negative" / f"{icao.upper()}.none"


def negative_cached(root: Path, icao: str) -> bool:
    try:
        marker = _negative_path(root, icao)
        return marker.exists() and time.time() - marker.stat().st_mtime < NEGATIVE_TTL_S
    except OSError:
        return False


def _mark_negative(root: Path, icao: str) -> None:
    try:
        marker = _negative_path(root, icao)
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.write_text("none", encoding="ascii")
    except OSError:
        pass


def pack_present(root: Path, icao: str) -> bool:
    return (root / "Custom Scenery" / f"GW_{icao.upper()}"
            / "Earth nav data" / "apt.dat").is_file()


def ensure_pack(root: Path, icao: str) -> bool:
    """The airport's apt.dat written into the synthetic scenery root.

    True when the pack is there afterwards (already present or just
    downloaded); False when the Gateway does not cover the field, which is
    remembered for a month so the campaign never asks twice.
    """
    icao = (icao or "").strip().upper()
    if not icao:
        return False
    if pack_present(root, icao):
        return True
    if negative_cached(root, icao):
        return False
    text = download_pack_text(icao)
    if not text or icao not in text[:6000]:
        _mark_negative(root, icao)
        return False
    folder = root / "Custom Scenery" / f"GW_{icao}" / "Earth nav data"
    try:
        folder.mkdir(parents=True, exist_ok=True)
        tmp = folder / f".apt.dat.{os.getpid()}.tmp"
        tmp.write_text(text, encoding="utf-8")
        os.replace(tmp, folder / "apt.dat")
        log.info("gateway: %s pack installed (%d kb)", icao, len(text) // 1024)
        return True
    except OSError as exc:
        log.info("gateway: %s pack not written: %s", icao, exc)
        return False
