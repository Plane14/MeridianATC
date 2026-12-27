"""Local UDP snapshot writer for the MeridianATC-XP renderer.

The plugin owns models and motion. A sent position is not confirmation: only
the plugin's ``drawn`` list admits an invented aircraft to the frequency.
"""

from __future__ import annotations

import base64
import contextlib
import json
import logging
import math
import re
import secrets
import select
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import deque

log = logging.getLogger(__name__)


def _text(value, size, required=False):
    value = str(value or "")
    if ((required and not value) or len(value.encode("utf-8")) > size
            or any(ord(c) < 32 or ord(c) == 127 for c in value)):
        raise ValueError("invalid aircraft text")
    return value


def _number(value, low, high):
    result = float(value)
    if not math.isfinite(result) or not low <= result <= high:
        raise ValueError("invalid aircraft number")
    return result


def aircraft_packet(position):
    """Translate TrafficInjector.positions(), preferring its unrounded motion."""
    p = position
    motion = p.get("motion") or {}
    if not isinstance(motion, dict):
        raise ValueError("invalid aircraft motion")
    ground = bool(motion.get("on_ground", p.get("on_ground", False)))
    phase = p.get("phase", "")
    altitude = _number(motion.get("alt", p["altitude_ft"]), -2000, 100000)
    speed = _number(motion.get("gs", p.get("ground_speed_kt", 0)), 0, 2000)
    parked = phase == "parked" or bool(p.get("static"))
    runway = phase in ("final", "takeoff", "lineup", "landed", "go_around")
    gear = ground or phase in ("final", "landed")
    if not ground and phase == "takeoff" and "surface_ft" in motion:
        gear = altitude - float(motion["surface_ft"]) < 1000
    flaps = 1.0 if phase == "final" else .3 if runway else 0.0
    defaults = {"taxi": ground and not parked and speed > 0,
                "land": not parked and (runway or not ground and altitude < 10000),
                "bcn": not parked, "strb": runway or not ground, "nav": not parked}
    supplied = p.get("lights") or {}
    if not isinstance(supplied, dict):
        raise ValueError("invalid aircraft lights")
    lights = {}
    for key, default in defaults.items():
        value = supplied.get(key, default)
        if value not in (0, 1):
            raise ValueError("invalid aircraft light")
        lights[key] = int(value)
    squawk = str(p.get("squawk") or "2000").zfill(4)
    if len(squawk) != 4 or any(c not in "01234567" for c in squawk):
        raise ValueError("invalid squawk")
    heading = _number(motion.get("heading", p["heading"]), -1e9, 1e9) % 360
    track = _number(motion.get("track", p.get("track", heading)), -1e9, 1e9) % 360
    vs = _number(motion.get("vs", p.get("vertical_rate_fpm", 0)), -30000, 30000)
    # Landing rollout only -- a departing roll is still accelerating at
    # takeoff thrust with the boards stowed and no reverser. The phase is
    # sent so the renderer can tell the two apart.
    rollout = bool(ground and phase == "landed" and speed > 45.0 and vs <= 100.0)
    packet = {
        "id": _text(p["callsign"], 64, True), "type": _text(p.get("type") or "C172", 4, True),
        "op": _text(p.get("operator"), 3), "livery": _text(p.get("livery"), 128),
        "reg": _text(p.get("registration", p.get("tail_number")), 32),
        "lat": _number(motion.get("lat", p["lat"]), -90, 90),
        "lon": _number(motion.get("lon", p["lon"]), -180, 180), "alt_ft": altitude,
        "hdg": heading,
        "pitch": _number(p.get("pitch", motion.get("pitch", 0)), -90, 90),
        "roll": _number(p.get("roll", motion.get("roll", 0)), -180, 180),
        "gs_kt": speed,
        "vs_fpm": vs,
        "gnd": ground, "gear": _number(p.get("gear", float(gear)), 0, 1),
        "flaps": _number(p.get("flaps", flaps), 0, 1), "lights": lights, "squawk": squawk,
        "phase": _text(phase, 24),
        "rollout": rollout,
        "spoilers": 1.0 if rollout else 0.0,
        "reversers": rollout,
    }
    if abs((track - heading + 180.0) % 360.0 - 180.0) > 0.5:
        packet["trk"] = track
    return packet


def _cdu_altitude_token(token):
    try:
        value = int(token)
    except (TypeError, ValueError):
        return 0
    if 30 <= value <= 590:
        return value * 100
    return value if 1000 <= value <= 59000 else 0


def parse_cdu_cruise(lines):
    """The numeric CRZ ALT on a default-FMS CDU page, or zero.

    X-Plane pads CDU text datarefs to fixed-width lines. The value can be
    beside the label or on the following line, and is commonly rendered as
    FL280 rather than 28000.
    """
    rows = [re.sub(r"\s+", " ", str(line or "").replace(chr(0), " ")).upper()
            for line in lines]
    if not any("CRZ ALT" in row for row in rows):
        return 0
    for index, row in enumerate(rows):
        if "CRZ ALT" not in row:
            continue
        after = row.split("CRZ ALT", 1)[1]
        chunks = [after]
        chunks.extend(rows[index + 1:index + 3])
        for chunk in chunks:
            for token in re.findall(r"(?<![\d/.])(?:FL\s*)?(\d{2,5})(?:\s*FT)?(?!\d)", chunk):
                value = _cdu_altitude_token(token)
                if value:
                    return value
    return 0



class XPlaneTraffic:
    HELLO_EVERY_S = 2.0
    STATUS_WITHIN_S = 3.0
    ANSWER_WITHIN_S = 10.0

    def __init__(self, enabled=True, limit=12, settle_s=3.0, smooth=True,
                 host="127.0.0.1", port=49020, timeout_s=.4,
                 live_limit=300, web_port=8086):
        self.enabled = enabled
        self.limit = max(0, min(512, int(limit)))
        # The live aeroplanes' own budget (traffic.live.limit), on top of
        # ``limit`` rather than inside it.
        self.live_limit = max(0, min(300, int(live_limit)))
        self.smooth, self.settle_s = smooth, settle_s
        self.host, self.port = host, int(port)
        self.web_port = int(web_port)
        self.timeout_s = max(0, timeout_s)
        self.viewer = None
        self.lod_models = {}
        self.ai_liveries = None
        self.liveries = None
        self.on_swapped = None
        self.on_removed = None
        self._lock = threading.RLock()
        self._socket = None
        self._endpoint = None
        self._attached_at = None
        self._last_status = float("-inf")
        self._last_hello = float("-inf")
        self._status = {}
        self._wanted = {}
        self._drawn = set()
        self._unmatched = set()
        # What the plugin drew each aeroplane as: id -> {"m","q"}, and the
        # answered match questions: (type, op, cs) -> XPMP2's own score.
        # ``_match_pending`` pairs a question's echo token with its key.
        self._models = {}
        self._match = {}
        self._match_pending = {}
        self._match_seq = 0
        self._sequence = 0
        # High-rate native-slot feedback from the plugin: callsign ->
        # (received_at, measurement). Unlike RREF, the plugin's own JSON
        # keeps the double-precision lat/lon/elevation intact.
        self._nativepos = {}
        # Commands the plugin's key bindings send back up the same
        # channel, drained by the engine each tick.
        self._commands = deque(maxlen=64)
        # METARs the plugin answers for: station -> (asked_at, text or
        # None). A None text can mean "not asked yet" or "the sim is not
        # in real-weather mode" -- asked_at distinguishes them, and an
        # empty answer is not re-asked until the station's clock runs.
        self._metars = {}
        # The X-Plane install root the plugin reports in its status, so
        # the engine can read the sim's own navdata (CIFP, earth_fix)
        # without guessing where the install lives.
        self.sysroot = ""
        # The flight plan loaded in the sim's FMS, as the plugin reads
        # it through XPLMNavigation: leg-order entries with ident, nav
        # type, position and constraint altitude. What is actually in
        # the box corroborates the route the engine thinks was filed.
        self.fms = []
        # The airliner CDU's VNAV CRZ ALT value, when X-Plane's web API
        # let a brief ground-only page probe read it. XPLM itself exposes
        # no semantic cruise-altitude dataref.
        self.fms_cruise_ft = 0
        self._cruise_probe_key = None
        self._cruise_probe_running = False
        self._cruise_probe_next_at = 0.0
        # v0.3.0 / protocol v2 state
        self._chunk_seq = secrets.randbelow(0x7FFF0000) + 1
        self._chunks = {}
        self._telemetry = {}
        self._telemetry_at = 0.0
        self._tcas = []
        self._tcas_at = 0.0
        self._weather_seq = 0
        self._weather_replies = {}
        self._fms_loaded = None
        self._ground_op_reply = None
        self._ground_op_replies = {}
        self._ground_op_seq = 0
        self._overlay_actions = deque(maxlen=32)

    @property
    def supports_v2(self) -> bool:
        """True when the connected plugin advertises protocol v2 capabilities."""
        return self.available and (
            int(self._status.get("protocol", 1) or 1) >= 2
            or bool(self._status.get("capabilities"))
        )

    def _send(self, message, chunk_if_large=False):
        try:
            wire = json.dumps(message, separators=(",", ":"), allow_nan=False).encode("utf-8")
            if chunk_if_large and len(wire) > 8192 and self.supports_v2:
                text = wire.decode("utf-8")
                # Slice on UTF-8 codepoint boundaries so every serialized chunk
                # stays well below 8192 bytes even for multibyte text.
                parts = []
                start = 0
                raw_len = len(text)
                while start < raw_len:
                    end = min(raw_len, start + 7000)
                    while end > start and len(text[start:end].encode("utf-8")) > 7000:
                        end = start + max(1, (end - start) // 2)
                    parts.append(text[start:end])
                    start = end
                total = len(parts)
                if total <= 0 or total > 64:
                    log.debug("chunked packet rejected (%d parts)", total)
                    return False
                self._chunk_seq = (self._chunk_seq + 1) & 0x7FFFFFFF or 1
                cid = self._chunk_seq
                for idx, part in enumerate(parts):
                    chunk = json.dumps(
                        {"v": 2, "t": "chunk", "id": cid, "i": idx, "n": total, "d": part},
                        separators=(",", ":"),
                        allow_nan=False,
                    ).encode("utf-8")
                    self._socket.sendto(chunk, self._endpoint)
                return True
            if len(wire) > 65507:
                return False
            self._socket.sendto(wire, self._endpoint)
            return True
        except (OSError, AttributeError, ValueError):
            return False

    def _reassemble_chunk(self, packet, now):
        cid = packet.get("id")
        idx = packet.get("i")
        total = packet.get("n")
        data = packet.get("d")
        if (type(cid) is not int or type(idx) is not int
                or type(total) is not int or not isinstance(data, str)):
            return None
        if total <= 0 or total > 64 or not (0 <= idx < total):
            return None
        for k in list(self._chunks):
            if now - self._chunks[k]["ts"] > 5.0:
                self._chunks.pop(k, None)
        bucket = self._chunks.get(cid)
        if bucket is None or bucket["n"] != total:
            if bucket is None and len(self._chunks) >= 32:
                return None
            bucket = {"n": total, "parts": [None] * total, "count": 0, "bytes": 0, "ts": now}
            self._chunks[cid] = bucket
        data_bytes = len(data.encode("utf-8"))
        if bucket["parts"][idx] is None:
            if bucket["bytes"] + data_bytes > 512 * 1024:
                self._chunks.pop(cid, None)
                return None
            bucket["parts"][idx] = data
            bucket["count"] += 1
            bucket["bytes"] += data_bytes
        bucket["ts"] = now
        if bucket["count"] == total:
            self._chunks.pop(cid, None)
            try:
                return json.loads("".join(bucket["parts"]))
            except (ValueError, RecursionError):
                return None
        return None

    def _receive(self, now):
        for _ in range(64):
            try:
                wire, sender = self._socket.recvfrom(65536)
            except (OSError, AttributeError):
                break
            if sender != self._endpoint or len(wire) > 65507:
                continue
            try:
                status = json.loads(wire)
                if (isinstance(status, dict) and status.get("v") == 2
                        and status.get("t") == "chunk"):
                    status = self._reassemble_chunk(status, now)
                    if status is None:
                        continue
                self._handle_packet(status, now)
            except (ValueError, TypeError, UnicodeError, RecursionError):
                continue

    def _handle_packet(self, status, now):
        if not isinstance(status, dict):
            return
        ver = status.get("v")
        kind = status.get("t")
        if ver == 2:
            if kind == "telemetry":
                self._telemetry = dict(status)
                self._telemetry_at = now
                return
            if kind == "tcas":
                from .xpobserved import parse_tcas_packet
                self._tcas = parse_tcas_packet(status, now)
                self._tcas_at = now
                return
            if kind == "weather_at" and type(status.get("id")) is int:
                self._weather_replies[status["id"]] = (now, dict(status))
                while len(self._weather_replies) > 64:
                    self._weather_replies.pop(next(iter(self._weather_replies)))
                return
            if kind == "fms_loaded":
                self._fms_loaded = dict(status)
                return
            if kind == "ground_op":
                reply = dict(status)
                self._ground_op_reply = reply
                qid = reply.get("id")
                if type(qid) is int and qid > 0:
                    self._ground_op_replies[qid] = reply
                    while len(self._ground_op_replies) > 64:
                        self._ground_op_replies.pop(next(iter(self._ground_op_replies)))
                return
            if kind == "overlay_action" and isinstance(status.get("action"), str):
                self._overlay_actions.append(status["action"])
                return
        if (ver == 1 and kind == "command"
                and isinstance(status.get("cmd"), str)):
            self._commands.append(status)
            return
        if (ver == 1 and kind == "metar"
                and isinstance(status.get("icao"), str)
                and len(status["icao"]) <= 8
                and isinstance(status.get("metar"), str)
                and len(status["metar"]) <= 512):
            self._metars[status["icao"]] = (now, status["metar"] or None)
            return
        if (ver == 1 and kind == "match"
                and type(status.get("q")) is int
                and type(status.get("quality")) is int):
            asked = self._match_pending.pop(status["q"], None)
            if asked is not None:
                self._match[asked] = status["quality"]
            return
        if (ver == 1 and kind == "nativepos"
                and isinstance(status.get("ac"), dict)
                and len(status["ac"]) <= 64):
            keys = ("lat", "lon", "ele", "psi", "phi", "the",
                    "v_x", "v_y", "v_z")
            valid = {}
            for ident, row in status["ac"].items():
                if (not isinstance(ident, str) or not ident
                        or len(ident.encode()) > 64
                        or not isinstance(row, list) or len(row) != 9
                        or any(type(value) not in (int, float)
                               or not math.isfinite(float(value))
                               for value in row)):
                    continue
                valid[ident] = (now, dict(zip(keys, row, strict=True)))
            if valid:
                self._nativepos.update(valid)
                cutoff = now - 5.0
                self._nativepos = {
                    ident: pair for ident, pair in self._nativepos.items()
                    if pair[0] >= cutoff or ident in valid}
            return
        if (type(ver) is not int or ver != 1 or kind != "status"
                or status.get("plugin") != "MeridianATC-XP"):
            return
        if any(type(status.get(k)) is not int or status[k] < 0
               for k in ("xplane", "csl_models", "aircraft")):
            return
        if any(not isinstance(status.get(k), str) for k in ("version", "xpmp2")):
            return
        if "sysroot" in status and not isinstance(status["sysroot"], str):
            return
        if any(not isinstance(status.get(k), list) or len(status[k]) > 512
               or any(not isinstance(s, str) or not s or len(s.encode()) > 64
                      for s in status[k])
               for k in ("drawn", "unmatched")):
            return
        native_ac = status.get("native_ac")
        if native_ac is not None and (
                not isinstance(native_ac, list) or len(native_ac) > 64
                or any(not isinstance(s, str) or not s
                       or len(s.encode()) > 64 for s in native_ac)):
            return
        fms = status.get("fms")
        if fms is not None and (
                not isinstance(fms, list) or len(fms) > 512
                or any(not isinstance(e, dict)
                       or type(e.get("t")) is not int
                       or not isinstance(e.get("id"), str)
                       or len(e["id"].encode()) > 64
                       or type(e.get("lat")) not in (int, float)
                       or not math.isfinite(float(e["lat"]))
                       or type(e.get("lon")) not in (int, float)
                       or not math.isfinite(float(e["lon"]))
                       or type(e.get("alt")) not in (int, float)
                       or not math.isfinite(float(e["alt"]))
                       or not -2000 <= float(e["alt"]) <= 100000
                       or ("active" in e
                           and type(e["active"]) is not bool)
                       or ("shown" in e
                           and type(e["shown"]) is not bool)
                       for e in fms)):
            return
        models = status.get("models")
        if models is not None and (
                not isinstance(models, dict) or len(models) > 512
                or any(not isinstance(k, str) or len(k.encode()) > 64
                       or not isinstance(v, dict)
                       or not isinstance(v.get("m"), str)
                       or len(v["m"].encode()) > 128
                       or type(v.get("q")) is not int
                       for k, v in models.items())):
            return
        self._status = status
        self._last_status = now
        if status.get("sysroot"):
            self.sysroot = status["sysroot"]
        if fms is not None:
            self.fms = fms
        if models is not None:
            self._models = {k: v for k, v in models.items()
                            if k in self._wanted}
        self._drawn = set(status["drawn"]) & self._wanted.keys()
        self._unmatched = set(status["unmatched"]) & self._wanted.keys()

    def on_frame(self, now=None):
        """Poll bounded, nonblocking status reads; no simulator frame hook needed."""
        with self._lock:
            if self._socket is None:
                return
            now = time.monotonic() if now is None else now
            self._receive(now)
            if now - self._last_hello >= self.HELLO_EVERY_S:
                self._send({"v": 1, "t": "hello"})
                self._last_hello = now

    def command(self):
        """The next command the plugin sent, or None when there is none."""
        with self._lock:
            self.on_frame()
            return self._commands.popleft() if self._commands else None

    # XPLM nav types that name a route waypoint -- airports, NDBs, VORs,
    # named fixes, DME points, plain lat/lons and TACANs. ILS,
    # localizers and markers are approach hardware, not waypoints.
    _ROUTE_NAV_TYPES = frozenset({1, 2, 4, 512, 1024, 2048, 4096})

    def fms_idents(self) -> tuple:
        """The loaded flight plan's waypoint identifiers, in leg order."""
        with self._lock:
            return tuple(
                e["id"].strip().upper() for e in self.fms
                if isinstance(e, dict) and e.get("t") in self._ROUTE_NAV_TYPES
                and isinstance(e.get("id"), str) and e["id"].strip())

    def nav_cycle(self) -> str:
        """The AIRAC cycle installed in the simulator, when declared."""
        with self._lock:
            root = str(self.sysroot or "")
        if not root:
            return ""
        try:
            import os
            path = os.path.join(root, "Custom Data", "cycle.json")
            with open(path, encoding="utf-8") as f:
                cycle = str(json.load(f).get("cycle", "")).strip()
            return cycle if len(cycle) == 4 and cycle.isdigit() else ""
        except (OSError, ValueError, TypeError):
            return ""

    def fms_entries(self):
        """FMS entries annotated with any exact CDU CRZ ALT probe result."""
        with self._lock:
            entries = [dict(e) for e in self.fms if isinstance(e, dict)]
            cruise = int(self.fms_cruise_ft or 0)
        if entries and cruise:
            entries[0]["cruise_ft"] = cruise
        return entries

    def request_cruise_probe(self):
        """Read the default FMS's CRZ ALT once per loaded plan, in the background.

        X-Plane exposes the value only as CDU screen text. The probe briefly
        selects the CRZ page and then FPLN; callers therefore invoke it only
        on the ground. If the web API or default CDU is absent, this silently
        leaves the per-leg altitude inference as the fallback.
        """
        with self._lock:
            key = tuple((e.get("id"), round(float(e.get("lat", 0) or 0), 4),
                         round(float(e.get("lon", 0) or 0), 4))
                        for e in self.fms[:64] if isinstance(e, dict))
            now = time.monotonic()
            if (not key or key == self._cruise_probe_key
                    or self._cruise_probe_running
                    or now < self._cruise_probe_next_at):
                return
            # The key marks a successful read, not an attempt: a probe made
            # before the avionics/CDU are powered must not lock the plan out
            # forever. Failed or unavailable probes back off instead of
            # flicking the CDU page every flight-plan poll.
            self._cruise_probe_next_at = now + 30.0
            self._cruise_probe_running = True
        threading.Thread(target=self._probe_cruise, daemon=True).start()

    def _xp_api_json(self, path, payload=None, timeout=.5):
        version = getattr(self, "_xp_api_version", "")
        if not version:
            try:
                cap_req = urllib.request.Request(
                    f"http://{self.host}:{self.web_port}/api/capabilities",
                    headers={"Accept": "application/json"},
                )
                with urllib.request.urlopen(cap_req, timeout=timeout) as reply:
                    cap = json.loads(reply.read() or b"null")
                versions = ((cap.get("api", {}) if isinstance(cap, dict) else {}) or {}).get("versions", [])
                version = next((v for v in ("v3", "v2", "v1") if isinstance(versions, list) and v in versions), "v2")
            except urllib.error.HTTPError as exc:
                version = "v1" if exc.code == 404 else "v2"
            except Exception:
                version = "v2"
            self._xp_api_version = version
        url = f"http://{self.host}:{self.web_port}/api/{version}{path}"
        data = None if payload is None else json.dumps(payload).encode()
        headers = {"Accept": "application/json"}
        if data is not None:
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers)
        with urllib.request.urlopen(req, timeout=timeout) as reply:
            return json.loads(reply.read() or b"null")

    def _xp_named_id(self, kind, name):
        # Ask for every candidate and pick the exact name: array names like
        # fms_cdu1_text_line1 are prefixes of line10..line15, and a filter
        # that is not exact would otherwise take whichever row sorted first.
        query = urllib.parse.urlencode({
            "filter[name]": name,
            "fields": "id,name",
            "limit": 100,
        })
        payload = self._xp_api_json(f"/{kind}?{query}")
        rows = payload.get("data") if isinstance(payload, dict) else None
        rows = rows if isinstance(rows, list) else []
        for row in rows:
            if (isinstance(row, dict) and row.get("name") == name
                    and row.get("id") is not None):
                return row["id"]
        return None

    def _xp_float_dataref(self, name):
        ident = self._xp_named_id("datarefs", name)
        if ident is None:
            return 0.0
        try:
            payload = self._xp_api_json(f"/datarefs/{ident}/value")
            return float((payload.get("data") if isinstance(payload, dict) else 0.0) or 0.0)
        except (TypeError, ValueError):
            return 0.0

    def _xp_cdu_lines(self, cdu):
        lines = []
        for line in range(16):
            name = f"sim/cockpit2/radios/indicators/fms_cdu{cdu}_text_line{line}"
            ident = self._xp_named_id("datarefs", name)
            if ident is None:
                return []
            payload = self._xp_api_json(f"/datarefs/{ident}/value")
            value = payload.get("data") if isinstance(payload, dict) else None
            try:
                raw = base64.b64decode(value or b"")
            except (ValueError, TypeError):
                raw = value.encode("utf-8", "replace") if isinstance(value, str) else b""
            lines.append(raw.split(b"\0", 1)[0].decode("utf-8", "replace"))
        return lines

    def _probe_cruise(self):
        """Read cruise altitude passively from CDU/VNAV datarefs without clicking CDU buttons."""
        with self._lock:
            key = tuple((e.get("id"), round(float(e.get("lat", 0) or 0), 4),
                         round(float(e.get("lon", 0) or 0), 4))
                        for e in self.fms[:64] if isinstance(e, dict))
        try:
            # First check if a CDU is already showing a cruise page passively (no button clicks!).
            for cdu in (2, 1):
                rows = self._xp_cdu_lines(cdu)
                if rows:
                    cruise = parse_cdu_cruise(rows)
                    if cruise:
                        with self._lock:
                            self.fms_cruise_ft = cruise
                            self._cruise_probe_key = key
                        return
            for name in (
                    "sim/cockpit2/radios/indicators/fms_fpta_pilot",
                    "sim/cockpit2/autopilot/altitude_vnav_ft"):
                value = self._xp_float_dataref(name)
                if 1000.0 <= value <= 59000.0:
                    with self._lock:
                        self.fms_cruise_ft = int(round(value))
                        self._cruise_probe_key = key
                    return
        except Exception:
            log.debug("X-Plane passive cruise-altitude probe failed", exc_info=True)
        finally:
            with self._lock:
                self._cruise_probe_running = False

    @property
    def available(self):
        with self._lock:
            self.on_frame()
            return (self.enabled and self._socket is not None
                    and time.monotonic() - self._last_status < self.STATUS_WITHIN_S)

    @property
    def drawing(self):
        with self._lock:
            return self.available and self._status.get("csl_models", 0) > 0

    @property
    def refused(self):
        with self._lock:
            return (self.enabled and self._attached_at is not None and not self.drawing
                    and (bool(self._status) or time.monotonic() - self._attached_at >= self.STATUS_WITHIN_S))

    @property
    def count(self):
        with self._lock:
            return len(self._drawn & self._wanted.keys()) if self.available else 0

    def has(self, callsign):
        with self._lock:
            return (self.available and callsign in self._wanted
                    and callsign in self._drawn and callsign not in self._unmatched)

    def failed(self, callsign):
        with self._lock:
            self.on_frame()
            asked = self._wanted.get(callsign)
            if asked is None:
                return False
            if self.available and callsign in self._unmatched:
                return True
            return not self.has(callsign) and time.monotonic() - asked >= self.ANSWER_WITHIN_S

    def attach(self, simconnect=None):
        with self._lock:
            if not self.enabled:
                return False
            if self._socket is not None:
                return self.drawing
            self._attached_at = time.monotonic()
            try:
                address = socket.gethostbyname(self.host)
                if address != "127.0.0.1":
                    raise ValueError("MeridianATC-XP only accepts localhost traffic")
                self._endpoint = (address, self.port)
                self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._socket.bind(("127.0.0.1", 0))
                self._socket.setblocking(False)
                self.on_frame()
                deadline = time.monotonic() + self.timeout_s
                while not self.available and time.monotonic() < deadline:
                    select.select([self._socket], [], [], max(0, deadline - time.monotonic()))
                return self.drawing
            except (OSError, ValueError, OverflowError):
                if self._socket is not None:
                    self._socket.close()
                self._socket = None
                log.debug("could not attach X-Plane traffic", exc_info=True)
                return False

    def followme(self, on, lat=0.0, lon=0.0, hdg=0.0):
        """Draw or withdraw the follow-me car the plugin renders.

        ``on`` keeps it on the taxiway at (lat, lon) facing ``hdg``; off it
        goes back to the depot. Latest wins -- a car has no sequence worth
        replaying.
        """
        with self._lock:
            if self._socket is None:
                return False
            try:
                return self._send({
                    "v": 1, "t": "followme", "on": int(bool(on)),
                    "lat": _number(lat, -90, 90),
                    "lon": _number(lon, -180, 180),
                    "hdg": _number(hdg, -1e9, 1e9) % 360})
            except (ValueError, TypeError, OverflowError):
                return False

    def route(self, points, on=True):
        """The cleared taxi route for the plugin's map layer.

        ``points`` is a list of (lat, lon) along the taxi path; an empty
        list or ``on`` False withdraws the line. Like the follow-me car,
        the latest send wins and the plugin drops a route that stops
        arriving.
        """
        with self._lock:
            if self._socket is None:
                return False
            try:
                pts = [[_number(lat, -90, 90), _number(lon, -180, 180)]
                       for lat, lon in points][:512]
                return self._send({"v": 1, "t": "route", "on": int(bool(on)),
                                   "pts": pts}, chunk_if_large=True)
            except (ValueError, TypeError, OverflowError):
                return False

    def metar(self, station, ask_older_s=300.0):
        """The METAR the sim itself downloaded for ``station``, or None.

        Asks the plugin once per ``ask_older_s`` per station; the reply
        arrives on the same channel. An empty answer -- the sim is not
        in real-weather mode -- reads as None until the clock re-asks.
        """
        station = str(station or "")[:8]
        if not station:
            return None
        with self._lock:
            self.on_frame()
            if self._socket is None:
                return None
            now = time.monotonic()
            asked, text = self._metars.get(station, (float("-inf"), None))
            if now - asked >= ask_older_s:
                with contextlib.suppress(ValueError, TypeError, OverflowError):
                    self._send({"v": 1, "t": "metar", "icao": station})
                self._metars[station] = (now, text)
            return text

    def sync(self, positions, now=None):
        with self._lock:
            self.on_frame()
            if self._socket is None:
                return
            aircraft = []
            seen = set()
            # Live aeroplanes spend their own budget (live_limit); the rest
            # spend ``limit`` -- in order, so relevance still decides.
            live_room, room = self.live_limit, self.limit
            for position in positions:
                # The budget is spent on a packet that will actually be
                # sent: validating and deduping first keeps an entry the
                # model rejects from costing a real aeroplane its place.
                try:
                    packet = aircraft_packet(position)
                except (ValueError, TypeError, KeyError, OverflowError):
                    log.debug("invalid X-Plane traffic position", exc_info=True)
                    continue
                if packet["id"] in seen:
                    continue
                if position.get("source") == "live":
                    if not live_room:
                        continue
                    live_room -= 1
                elif room:
                    room -= 1
                else:
                    continue
                aircraft.append(packet)
                seen.add(packet["id"])
            message = {"v": 1, "t": "traffic", "seq": self._sequence, "ac": aircraft}
            while (not self.supports_v2
                   and len(json.dumps(message, separators=(",", ":")).encode()) > 65507):
                aircraft.pop()
            if self._send(message, chunk_if_large=True):
                self._sequence += 1
                current = time.monotonic() if now is None else now
                wanted = {a["id"]: self._wanted.get(a["id"], current) for a in aircraft}
                self._drawn.intersection_update(wanted)
                self._unmatched.intersection_update(wanted)
                self._wanted = wanted

    def stall_ended(self, now):
        """Give aeroplanes asked for before a simulator stall a fresh window.

        Every wanted entry aged through the silence, so the first check
        after it would count the stall seconds against ANSWER_WITHIN_S
        and mark failed aeroplanes the plugin never got a chance to draw.
        """
        with self._lock:
            for callsign in list(self._wanted):
                self._wanted[callsign] = now

    def detach(self):
        with self._lock:
            if self._socket is not None:
                self._send({"v": 1, "t": "clear"})
                self._socket.close()
            self._socket = None
            self._attached_at = None
            self._last_status = self._last_hello = float("-inf")
            self._status.clear()
            self._wanted.clear()
            self._drawn.clear()
            self._unmatched.clear()
            self._metars.clear()
            self._models.clear()
            self._match.clear()
            self._match_pending.clear()
            self._match_seq = 0
            self._sequence = 0
            self._chunk_seq = 0
            self._chunks.clear()
            self._telemetry.clear()
            self._telemetry_at = 0.0
            self._tcas = []
            self._tcas_at = 0.0
            self._weather_replies.clear()
            self._fms_loaded = None
            self._ground_op_reply = None
            self._ground_op_replies.clear()
            self._ground_op_seq = 0
            self._overlay_actions.clear()
            self._nativepos.clear()
            self.sysroot = ""
            self.fms = []
            self.fms_cruise_ft = 0
            self._cruise_probe_key = None
            self._cruise_probe_next_at = 0.0
            self._xp_api_version = ""

    def send_dref(self, path: str, value, *, kind: str = "", index: int | None = None) -> bool:
        """Write an X-Plane dataref through the v0.3.0+ plugin bridge."""
        with self._lock:
            if not self.supports_v2 or not path:
                return False
            raw_path = str(path).strip()
            parsed_index = 0
            if raw_path.endswith("]") and "[" in raw_path:
                base, tail = raw_path[:-1].rsplit("[", 1)
                if base and tail.isdigit():
                    raw_path = base
                    parsed_index = int(tail)
            effective_index = parsed_index if index is None else int(index)
            msg: dict = {
                "v": 2,
                "t": "set_dref",
                "path": raw_path[:256],
                "index": max(0, effective_index),
            }
            if kind:
                msg["kind"] = str(kind)[:16]
            if kind in ("bytes", "data") or isinstance(value, (bytes, bytearray)):
                raw = value if isinstance(value, (bytes, bytearray)) else str(value).encode("utf-8")
                msg["kind"] = "bytes"
                msg["data"] = base64.b64encode(bytes(raw)).decode("ascii")
            elif isinstance(value, (list, tuple)):
                msg["values"] = [float(v) for v in value]
            else:
                msg["value"] = float(value)
            return self._send(msg, chunk_if_large=True)

    def send_command(self, path: str, action: str = "once") -> bool:
        """Trigger an X-Plane command through the v0.3.0+ plugin bridge."""
        with self._lock:
            if not self.supports_v2 or not path or action not in ("once", "begin", "end"):
                return False
            return self._send({"v": 2, "t": "cmd", "path": str(path)[:256], "action": action},
                              chunk_if_large=True)

    def send_telemetry_cfg(self, refs) -> bool:
        """Configure custom telemetry datarefs streamed by v0.3.0+."""
        with self._lock:
            if not self.supports_v2:
                return False
            return self._send({"v": 2, "t": "telemetry_cfg", "refs": list(refs)},
                              chunk_if_large=True)

    def fms_loaded(self) -> dict | None:
        """Latest fms_loaded reply from the plugin, or None."""
        with self._lock:
            self.on_frame()
            return dict(self._fms_loaded) if self._fms_loaded is not None else None

    def ground_op_reply(self) -> dict | None:
        """Latest ground_op reply from the plugin, or None."""
        with self._lock:
            self.on_frame()
            return dict(self._ground_op_reply) if self._ground_op_reply is not None else None

    def send_fms_load(self, fms_text: str, device: int = 0) -> bool:
        """Load a v1100 FMS flight plan via XPLMLoadFMSFlightPlan in v0.3.0+."""
        with self._lock:
            if not self.supports_v2 or not fms_text:
                return False
            return self._send(
                {"v": 2, "t": "fms_load", "device": int(device), "fms": str(fms_text)},
                chunk_if_large=True,
            )

    def request_weather_at(self, lat: float, lon: float, alt_m: float = 0.0) -> int | None:
        """Request XPLMGetWeatherAtLocation from v0.3.0+ and return the query id."""
        with self._lock:
            if not self.supports_v2:
                return None
            self._weather_seq += 1
            qid = self._weather_seq
            if self._send({
                "v": 2, "t": "weather_at", "id": qid,
                "lat": _number(lat, -90, 90), "lon": _number(lon, -180, 180),
                "alt_m": _number(alt_m, -500, 30000),
            }):
                return qid
            return None

    def weather_at(self, query_id: int) -> dict | None:
        """Return received weather_at payload for ``query_id``, or None."""
        with self._lock:
            self.on_frame()
            pair = self._weather_replies.get(int(query_id))
            return dict(pair[1]) if pair else None

    def send_ground_op(self, op: str, direction: str = "", heading=None,
                       confirm: bool = False, retries: int = 2) -> bool:
        """Invoke BetterPushback / openSAM / X-Plane jetway ground op in v0.3.0+.

        UDP send success is not actuation. With ``confirm`` the packet carries
        a request id and is retried until the plugin echoes that id with its
        command outcome; without the echo the caller must treat the ground op
        as not started rather than merely unconfirmed.
        """
        with self._lock:
            if not self.supports_v2 or op not in (
                    "pushback_plan", "pushback_start", "pushback_stop", "jetway_toggle"):
                return False
            self._ground_op_seq += 1
            qid = self._ground_op_seq
            msg: dict = {"v": 2, "t": "ground_op", "op": op, "id": qid}
            clean_dir = str(direction or "").strip().lower()
            if clean_dir in ("straight", "nose_left", "nose_right"):
                msg["direction"] = clean_dir
            if heading is not None:
                try:
                    hdg = float(heading) % 360.0
                except (TypeError, ValueError, OverflowError):
                    hdg = None
                if hdg is not None:
                    msg["heading"] = hdg
            if not confirm:
                return self._send(msg)
            attempts = max(1, int(retries) + 1)
            for _attempt in range(attempts):
                if not self._send(msg):
                    return False
                deadline = time.monotonic() + max(0.08, self.timeout_s)
                while time.monotonic() < deadline:
                    reply = self._ground_op_replies.get(qid)
                    if reply is not None:
                        return bool(reply.get("ok"))
                    self.on_frame()
                    time.sleep(0.005)
            return False

    def send_overlay(self, *, show: bool | None = None, title: str = "", freq: str = "",
                     station: str = "", status: str = "", lines=(), actions=()) -> bool:
        """Update the Vulkan/Metal-safe native cockpit window in X-Plane 12."""
        with self._lock:
            if not self.supports_v2:
                return False
            msg: dict = {
                "v": 2, "t": "overlay",
                "title": str(title)[:64], "freq": str(freq)[:24],
                "station": str(station)[:64], "status": str(status)[:96],
                "lines": [str(line)[:160] for line in list(lines)[:16]],
                "actions": [str(act)[:48] for act in list(actions)[:6] if act],
            }
            if show is not None:
                msg["show"] = bool(show)
            return self._send(msg, chunk_if_large=True)

    def latest_telemetry(self, max_age_s: float = 2.0) -> dict | None:
        """Latest high-rate telemetry packet from v0.3.0+, or None if stale."""
        with self._lock:
            self.on_frame()
            if not self._telemetry or time.monotonic() - self._telemetry_at > max_age_s:
                return None
            return dict(self._telemetry)

    def observed_tcas(self, max_age_s: float = 5.0) -> list:
        """Latest X-Plane TCAS targets observed by v0.3.0+."""
        with self._lock:
            self.on_frame()
            if time.monotonic() - self._tcas_at > max_age_s:
                return []
            return list(self._tcas)

    def pop_overlay_actions(self) -> list[str]:
        """Drain clicked cockpit-window action labels from X-Plane 12."""
        with self._lock:
            self.on_frame()
            items = list(self._overlay_actions)
            self._overlay_actions.clear()
            return items

    def describe(self):
        with self._lock:
            if not self.enabled:
                return "X-Plane traffic: off"
            if not self.available:
                return "X-Plane traffic: plugin not connected"
            return (f"X-Plane traffic: {self.count} drawn, {len(self._unmatched)} unmatched, "
                    f"{self._status['csl_models']} CSL models")

    def object_id(self, callsign):
        return None

    def objects_of(self, callsign):
        return []

    def read_position(self, callsign):
        """Where the sim last said it drew this flight: (lat, lon,
        altitude in feet), from the status report's read-back; None
        until the first status carrying positions lands (a plugin that
        predates them answers None forever, the same as no read)."""
        # Only a plane the plugin still draws counts: a hidden one keeps
        # reporting where it was, which is a drawing that is not there.
        with self._lock:
            if callsign not in self._drawn:
                return None
            pos = self._model(callsign).get("pos")
        if isinstance(pos, list) and len(pos) == 3 \
                and all(type(v) in (int, float) for v in pos):
            return tuple(pos)
        return None

    def height_above_ground(self, callsign):
        """How high the drawn reference stands off the terrain, metres --
        the plugin's probe of the drawn spot; None airborne or before
        the first ground probe answers. Its doors hang from it the same
        way the SimConnect read does."""
        with self._lock:
            if callsign not in self._drawn:
                return None
            model = self._model(callsign)
        agl = model.get("agl")
        if model.get("gnd") and type(agl) in (int, float) and agl >= 0:
            return agl * 0.3048
        return None

    def resting_pitch(self, callsign):
        return 0.0

    def _model(self, callsign):
        with self._lock:
            self.on_frame()
            return self._models.get(callsign) or {}

    def title_of(self, callsign):
        """The CSL model this aeroplane was drawn as, or ''."""
        return self._model(callsign).get("m", "")

    def livery_of(self, callsign):
        """The drawn model's own name -- CSL names carry their paint."""
        return self._model(callsign).get("m", "")

    # XPMP2's match quality is a bitset plus one: bit0 livery missed,
    # bit1 airline missed, bit3 the exact type, bit6 the related group,
    # bits 7+ the generic size class. -1 means no CSL models at all.
    _MATCH_AIRLINE = 1 << 1
    _MATCH_TYPE = 1 << 3
    _MATCH_RELATED = 1 << 6

    def _match_bits(self, quality):
        return quality - 1 if quality and quality > 0 else None

    def _match_quality(self, type_code, operator, callsign="", livery=""):
        """XPMP2's score for this match, or None while the plugin has
        not answered. Asking is fire-and-forget; the reply lands the
        next time the socket drains."""
        with self._lock:
            if not self.available:
                return None
            key = ((type_code or "").upper(), (operator or "").upper(),
                   (callsign or "").upper(), (livery or "").upper())
            legacy = key[:3]
            if key in self._match:
                return self._match[key]
            if not key[3] and legacy in self._match:
                return self._match[legacy]
            if not any(k == key or (not key[3] and k == legacy)
                       for k in self._match_pending.values()):
                self._match_seq = (self._match_seq + 1) & 0xFFFF
                self._match_pending[self._match_seq] = legacy if not key[3] else key
                while len(self._match_pending) > 256:
                    self._match_pending.pop(next(iter(self._match_pending)))
                payload = {"v": 1, "t": "match", "q": self._match_seq,
                           "type": key[0], "op": key[1], "cs": key[2]}
                if key[3]:
                    payload["livery"] = key[3]
                self._send(payload)
            return None

    def level_of(self, callsign):
        """What the plugin drew: "detailed" for a type or related-group
        match, "light" for a generic stand-in, '' when not drawn."""
        model = self._model(callsign)
        if not model:
            return ""
        bits = self._match_bits(model.get("q"))
        if bits is None:
            return "light"
        return ("detailed" if not (bits & self._MATCH_TYPE
                                   and bits & self._MATCH_RELATED)
                else "light")

    def target_level(self, callsign):
        # There is no model swapping: what is drawn is what it stays.
        return self.level_of(callsign)

    def swapping(self, callsign):
        return False

    def has_detailed(self, type_code, operator="", livery=""):
        """Whether CSL can draw this type closely: the exact type or its
        related group, with the operator's paint where one is asked.
        Unanswered means not yet known -- treated as available, because
        a wrong guess starves every type of its turn."""
        quality = self._match_quality(type_code, operator, livery=livery)
        if quality is None:
            return True
        bits = self._match_bits(quality)
        if bits is None:
            return False
        return not (bits & self._MATCH_TYPE and bits & self._MATCH_RELATED)

    def livery_matches(self, type_code, operator, callsign="", livery=""):
        """Whether the match wears this operator's paint. Nothing to
        match against -- a flight with no airline asked -- matches by
        definition; an unanswered question is not yet a mismatch."""
        if not operator and not callsign and not livery:
            return True
        quality = self._match_quality(type_code, operator, callsign, livery=livery)
        if quality is None:
            return True
        bits = self._match_bits(quality)
        return bits is not None and not (bits & self._MATCH_AIRLINE)
