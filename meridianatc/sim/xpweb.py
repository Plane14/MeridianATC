"""X-Plane 12.1.1+ local Web API transport.

The UDP aircraft link remains the primary transport: it is older, lighter,
and is the only built-in link that carries tactical weather radar and the
UDP FMS-plan datagram. This source is the modern fallback for installs whose
UDP input is blocked or disabled. It deliberately keeps XPlaneSource's read
model -- the rest of the application sees the same values, units and derived
state whichever wire brought them in.
"""

from __future__ import annotations

import asyncio
import base64
import contextlib
import json
import logging
import math
import queue
import re
import socket
import threading
import time

import requests

from .source import serialized_methods
from .xpcontrols import OVERRIDE_CHANNELS, OVERRIDES, OVR
from .xplane import STRINGS, XPLANE_SOURCE_IMPL

log = logging.getLogger(__name__)

_ARRAY_PATH = re.compile(r"^(?P<base>.+)\[(?P<index>\d+)\]$")
_STRING_BASES = {path for path, _size in STRINGS.values()}


def _split_index(path: str) -> tuple[str, int | None]:
    match = _ARRAY_PATH.match(path)
    if match:
        return match.group("base"), int(match.group("index"))
    return path, None


def _rows(payload):
    if isinstance(payload, dict):
        payload = payload.get("data", [])
    return payload if isinstance(payload, list) else []


def negotiate_web_api(session, base: str, timeout: float) -> str | None:
    """Return the highest Web API version ``base`` serves, or None.

    v3 is the current shape; v2 adds commands (12.1.4/12.2-era); v1 is
    12.1.1's original server, which predates the capabilities root and
    answers 404 there. A non-404 refusal (e.g. 403 when the user selected
    "Disable Incoming Traffic") makes the API unusable. Network errors
    propagate so callers can apply their own backoff.
    """
    answer = session.get(f"{base}/api/capabilities", timeout=timeout)
    if answer.status_code == 404:
        return "v1"
    if answer.status_code != 200:
        return None
    body = answer.json()
    api_obj = body.get("api", {}) if isinstance(body, dict) else {}
    versions = api_obj.get("versions", []) if isinstance(api_obj, dict) else []
    if not isinstance(versions, list) or not versions:
        return "v1"
    return next((name for name in ("v3", "v2", "v1") if name in versions), None)


@serialized_methods(
    "connect", "weather_radar_points", "read", "read_now", "dref",
    "value", "subscribe", "_dref", "_command", "set_com", "swap_com",
    "set_nav", "set_adf", "set_squawk", "pushback", "set_variable",
    "_send", "loaded_flight_plan", "request_flight_plan",
    "flight_plan_reply", "load_fms_plan", "fuel_tanks", "set_fuel",
    "close")
class XPlaneWebSource(XPLANE_SOURCE_IMPL):
    """XPlaneSource over X-Plane's REST/WebSocket API.

    Only telemetry and normal control writes move to the Web API. FMS-plan
    upload still uses X-Plane's UDP FPLN datagram because the Web API v3
    flight-initialization resource is a setup operation, not an in-flight
    FMS write. Tactical weather radar has no Web API equivalent and reports
    no points on this fallback transport.
    """

    transport = "webapi"

    def __init__(self, *args, web_port=8086, **kwargs):
        super().__init__(*args, **kwargs)
        self.web_port = int(web_port)
        self._http = requests.Session()
        self._http.headers.update({
            "Accept": "application/json",
            "Content-Type": "application/json",
        })
        self._api = ""
        self._ws_url = ""
        self._api_version = ""
        self._ws_thread = None
        self._ws_ready = threading.Event()
        self._ws_failed = threading.Event()
        self._outbox = queue.Queue()
        self._dataref_ids: dict[str, int] = {}
        self._dataref_types: dict[str, str] = {}
        self._command_ids: dict[str, int] = {}
        self._web_paths: dict[str, list[tuple[int, str, int | None]]] = {}
        self._web_active: set[str] = set()
        self._web_bases_by_id: dict[int, list[str]] = {}
        self._req_id = 0
        self._req_lock = threading.Lock()
        self._ws_writes = False
        self._ws_set_probe_req_id: int | None = None
        self._ws_probe_done = threading.Event()
        self._web_lock = threading.Lock()
        self._override_state: dict[str, bool] = {}
        # X-Plane zeroes the joystick input, the override datarefs and the
        # multiplayer control arrays every flight frame: an override or axis
        # written once is gone within a frame or two, which is exactly long
        # enough to read back as written yet never act on the controls.
        # Every write to those channels is therefore remembered here and
        # rebroadcast continuously for as long as the session lives. Keyed
        # by (dataref id, array index): the multiplayer control arrays share
        # one id across every AI slot, so the bare id cannot tell slot two
        # from slot nine.
        self._sticky: dict[tuple, dict] = {}
        self._sticky_at: dict[tuple, float] = {}
        self._sticky_lock = threading.Lock()
        self._sticky_thread = None

    @property
    def connected(self):
        return (self._ws_ready.is_set() and not self._ws_failed.is_set()
                and self._answered.is_set()
                and time.monotonic() - self._last_packet < self.disconnect_s)

    @property
    def alive(self):
        return (self._ws_ready.is_set() and self._answered.is_set()
                and time.monotonic() - self._last_packet < self.gone_s)

    def connect(self):
        if self.connected:
            return True
        self.close()
        self._values.clear()
        self._command_ids.clear()
        self._answered.clear()
        self._stop.clear()
        self._ws_ready.clear()
        self._ws_failed.clear()
        self._ws_writes = False
        self._ws_set_probe_req_id = None
        self._ws_probe_done.clear()
        self._last_packet = 0.0
        base = f"http://{self.host}:{self.web_port}"
        try:
            version = negotiate_web_api(self._http, base, self.timeout_s)
            if version is None:
                return False
            self._api_version = version
            self._api = f"{base}/api/{version}"
            self._ws_url = f"ws://{self.host}:{self.web_port}/api/{version}"
            if not self._load_datarefs():
                return False
            # A simulator process can outlive the backend that latched its
            # controls. Start clean, or a stale pitch/lever override from the
            # crashed experiment contaminates this flight before the FO ever
            # writes a control.
            self._release_overrides()
            self._prepare_web_paths()
            self._outbox = queue.Queue()
            self._ws_thread = threading.Thread(target=self._ws_run,
                                               name="XPlane-WebAPI",
                                               daemon=True)
            self._ws_thread.start()
            if not self._ws_ready.wait(self.timeout_s):
                self.close()
                return False
            for chunk_start in range(0, len(self._web_paths), self.SUBSCRIBE_CHUNK):
                self._send_subscriptions(
                    list(self._web_paths)[chunk_start:chunk_start + self.SUBSCRIBE_CHUNK])
            if self._api_version != "v1":
                with self._req_lock:
                    self._req_id += 1
                    probe_id = self._req_id
                self._ws_set_probe_req_id = probe_id
                self._outbox.put(json.dumps({
                    "req_id": probe_id,
                    "type": "dataref_set_values",
                    "params": {"datarefs": []},
                }))
                self._ws_probe_done.wait(min(0.25, self.timeout_s))
            if self._answered.wait(self.timeout_s) and self.connected:
                self._start_udp_plan_socket()
                return True
        except (OSError, ValueError, TypeError, requests.RequestException):
            log.debug("X-Plane Web API connection failed", exc_info=True)
        self.close()
        return False

    def _load_datarefs(self) -> bool:
        """Map dataref paths to the session IDs and value_types the Web API uses."""
        self._dataref_ids.clear()
        self._dataref_types.clear()
        start, limit = 0, 1000
        try:
            while start < 100000:
                answer = self._http.get(
                    f"{self._api}/datarefs",
                    params={"start": start, "limit": limit,
                            "fields": "id,name,value_type"},
                    timeout=self.timeout_s)
                if answer.status_code != 200:
                    return False
                rows = _rows(answer.json())
                if not rows:
                    break
                before = len(self._dataref_ids)
                for row in rows:
                    if not isinstance(row, dict):
                        continue
                    try:
                        ident = int(row.get("id"))
                        name = str(row.get("name", ""))
                        vtype = str(row.get("value_type") or "")
                    except (TypeError, ValueError, AttributeError):
                        continue
                    if name:
                        self._dataref_ids[name] = ident
                        if vtype:
                            self._dataref_types[name] = vtype
                if len(rows) < limit or len(self._dataref_ids) == before:
                    break
                start += len(rows)
        except (ValueError, TypeError, requests.RequestException):
            return False
        return bool(self._dataref_ids)

    def _encode_value(self, base: str, value: float):
        vtype = self._dataref_types.get(base, "")
        if vtype in ("int", "int_array"):
            return int(round(float(value)))
        return float(value)

    def _dataref_id(self, path: str) -> int | None:
        base, _index = _split_index(path)
        found = self._dataref_ids.get(base)
        if found is None:
            found = self._dataref_ids.get(path)
        return found

    def _prepare_web_paths(self) -> None:
        self._web_paths.clear()
        self._web_active.clear()
        self._web_bases_by_id.clear()
        self._unanswered.clear()
        for index, (key, path) in enumerate(self._subscriptions):
            self._web_add_path(index, key, path)
            if self._dataref_id(path) is None:
                self._unanswered.add(index)

    def _web_add_path(self, index: int, key: str, path: str) -> None:
        base, element = _split_index(path)
        with self._web_lock:
            for existing_base in list(self._web_paths):
                if existing_base == base:
                    continue
                old_rows = self._web_paths[existing_base]
                kept = [row for row in old_rows if row[0] != index]
                if not kept:
                    del self._web_paths[existing_base]
                    self._web_active.discard(existing_base)
                    for mapped_id in list(self._web_bases_by_id):
                        mapped_bases = self._web_bases_by_id[mapped_id]
                        if existing_base in mapped_bases:
                            mapped_bases.remove(existing_base)
                            if not mapped_bases:
                                del self._web_bases_by_id[mapped_id]
                elif len(kept) != len(old_rows):
                    self._web_paths[existing_base] = kept
            rows = [row for row in self._web_paths.get(base, [])
                    if row[0] != index]
            rows.append((index, key, element))
            self._web_paths[base] = rows
            ident = self._dataref_id(path)
            if ident is not None:
                bases = self._web_bases_by_id.setdefault(ident, [])
                if base not in bases:
                    bases.append(base)

    def _send_ws(self, payload_type: str, params: dict) -> None:
        with self._req_lock:
            self._req_id += 1
            req_id = self._req_id
        self._outbox.put(json.dumps({
            "req_id": req_id,
            "type": payload_type,
            "params": params,
        }))

    def _send_subscriptions(self, bases: list[str]) -> None:
        selections = []
        for base in bases:
            ident = self._dataref_ids.get(base)
            if ident is None or base in self._web_active:
                continue
            selections.append({"id": ident})
            self._web_active.add(base)
        if selections:
            self._send_ws("dataref_subscribe_values",
                          {"datarefs": selections})

    def _subscribe(self, index, path, frequency):
        # frequency is implicit in the simulator's WebSocket stream; the
        # argument is accepted so XPlaneSource's late-subscription callers do
        # not need to know which transport is underneath.
        del frequency
        key = self._subscriptions[index][0]
        self._web_add_path(index, key, path)
        base, _element = _split_index(path)
        if self._ws_ready.is_set():
            self._send_subscriptions([base])

    def _ws_run(self) -> None:
        try:
            asyncio.run(self._ws_main())
        except Exception:
            log.debug("X-Plane Web API websocket stopped", exc_info=True)
        finally:
            self._ws_ready.clear()
            if not self._stop.is_set():
                self._ws_failed.set()

    async def _ws_main(self) -> None:
        import websockets

        async with websockets.connect(self._ws_url, ping_interval=10,
                                      ping_timeout=10, max_size=4 * 1024 * 1024) as websocket:
            sender = asyncio.create_task(self._ws_sender(websocket))
            self._ws_ready.set()
            try:
                async for message in websocket:
                    self._note_ws(message)
                    if self._stop.is_set():
                        break
            finally:
                sender.cancel()
                with contextlib.suppress(asyncio.CancelledError):
                    await sender

    async def _ws_sender(self, websocket) -> None:
        while not self._stop.is_set():
            try:
                payload = await asyncio.to_thread(self._outbox.get, True, 0.5)
            except queue.Empty:
                continue
            if payload is None:
                await websocket.close()
                return
            await websocket.send(payload)

    def _note_ws(self, message) -> None:
        try:
            if isinstance(message, bytes):
                message = message.decode("utf-8", errors="replace")
            packet = json.loads(message)
        except (TypeError, ValueError, UnicodeDecodeError):
            return
        if not isinstance(packet, dict):
            return
        if packet.get("type") == "result":
            if (self._ws_set_probe_req_id is not None
                    and packet.get("req_id") == self._ws_set_probe_req_id):
                self._ws_writes = bool(packet.get("success"))
                self._ws_probe_done.set()
            elif not packet.get("success"):
                log.debug("X-Plane Web API WS error (req=%s): %s",
                          packet.get("req_id"), packet.get("error_message") or packet)
            return
        if packet.get("type") != "dataref_update_values":
            return
        data = packet.get("data")
        if not isinstance(data, dict):
            return
        valid = False
        with self._lock:
            for raw_ident, value in data.items():
                try:
                    ident = int(str(raw_ident).strip())
                except (TypeError, ValueError):
                    continue
                with self._web_lock:
                    bases = list(self._web_bases_by_id.get(ident, []))
                for base in bases:
                    valid = self._store_web_value(base, value) or valid
            if valid:
                self._last_packet = time.monotonic()
                self._answered.set()

    def _store_web_value(self, base: str, value) -> bool:
        with self._web_lock:
            rows = list(self._web_paths.get(base, []))
        if not rows:
            return False
        valid = False
        if base in _STRING_BASES:
            raw = self._bytes_value(value)
            if raw is None:
                return False
            for index, key, element in rows:
                byte_index = element
                if byte_index is None and ":" in key:
                    with contextlib.suppress(ValueError):
                        byte_index = int(key.rsplit(":", 1)[1])
                if byte_index is not None and byte_index >= 0:
                    self._values[key] = (float(raw[byte_index])
                                         if byte_index < len(raw) else 0.0)
                    self._unanswered.discard(index)
                    valid = True
            return valid
        for index, key, element in rows:
            found = None
            if isinstance(value, (list, tuple)):
                if element is not None and 0 <= element < len(value):
                    found = value[element]
            elif isinstance(value, (int, float)):
                # Some builds answer an indexed array cell as a scalar. The
                # subscription table knows which cell it asked this key to be.
                found = value
            if found is None:
                continue
            try:
                number = float(found)
            except (TypeError, ValueError):
                continue
            if math.isfinite(number):
                self._values[key] = number
                self._unanswered.discard(index)
                valid = True
        return valid

    @staticmethod
    def _bytes_value(value):
        if isinstance(value, str):
            try:
                return base64.b64decode(value, validate=True)
            except (ValueError, TypeError):
                return value.encode("utf-8", errors="replace")
        if isinstance(value, (list, tuple)):
            try:
                return bytes(max(0, min(255, int(item))) for item in value)
            except (TypeError, ValueError):
                return None
        if isinstance(value, (int, float)):
            return bytes([max(0, min(255, int(value)))])
        return None

    def _lookup_command(self, command: str) -> int | None:
        if command in self._command_ids:
            return self._command_ids[command]
        if self._api_version == "v1":
            return None
        try:
            answer = self._http.get(
                f"{self._api}/commands",
                params=[("filter[name]", command), ("limit", 1),
                        ("fields", "id,name")],
                timeout=self.timeout_s)
            rows = _rows(answer.json()) if answer.status_code == 200 else []
            for row in rows:
                if row.get("name") == command:
                    ident = int(row.get("id"))
                    self._command_ids[command] = ident
                    return ident
        except (TypeError, ValueError, requests.RequestException):
            pass
        return None

    def _command(self, command):
        if not self.connected:
            return False
        ident = self._lookup_command(command)
        if ident is None:
            return False
        try:
            answer = self._http.post(f"{self._api}/command/{ident}/activate",
                                     json={"duration": 0}, timeout=self.timeout_s)
            return 200 <= answer.status_code < 300
        except requests.RequestException:
            return False

    def _stick(self, ident: int, element, encoded, path: str) -> None:
        if not (path.startswith("sim/joystick/") or path.startswith(OVR)
                or path.startswith("sim/flightmodel2/controls/")
                or path.startswith("sim/multiplayer/controls/")):
            return
        if path.startswith(OVR) and not encoded:
            # A released flag hands its channels back: stop rebroadcasting
            # the last value the FO wrote into them.
            released = {self._dataref_id(channel) for channel in
                        OVERRIDE_CHANNELS.get(path[len(OVR):], ())}
            with self._sticky_lock:
                for key in [key for key in self._sticky if key[0] in released]:
                    del self._sticky[key]
                    self._sticky_at.pop(key, None)
                self._sticky.pop((ident, element), None)
                self._sticky_at.pop((ident, element), None)
            # The release itself is persistent simulator state, not a
            # control position. Rebroadcasting zero forever would veto an
            # override another plugin or the pilot's own setup raises after
            # the handoff.
            return
        entry = {"id": ident, "value": encoded}
        if element is not None:
            entry["index"] = element
        with self._sticky_lock:
            self._sticky[(ident, element)] = entry
            self._sticky_at[(ident, element)] = time.monotonic()
            if self._sticky_thread is None or not self._sticky_thread.is_alive():
                self._sticky_thread = threading.Thread(
                    target=self._sticky_loop, daemon=True,
                    name="xpweb-sticky")
                self._sticky_thread.start()

    def _sticky_loop(self) -> None:
        while not self._stop.is_set():
            now = time.monotonic()
            with self._sticky_lock:
                stale = [k for k, ts in self._sticky_at.items() if now - ts > 3.0]
                for k in stale:
                    self._sticky.pop(k, None)
                    self._sticky_at.pop(k, None)
                entries = list(self._sticky.values())
            if (entries and self._ws_writes and self._ws_ready.is_set()
                    and not self._ws_failed.is_set()):
                self._send_ws("dataref_set_values", {"datarefs": entries})
            time.sleep(1.0 / 30.0)

    def _dref(self, path, value):
        try:
            if not self.connected or not math.isfinite(float(value)):
                return False
            ident = self._dataref_id(path)
            if ident is None:
                return False
            base, element = _split_index(path)
            encoded = self._encode_value(base, float(value))
            if self._ws_writes and self._ws_ready.is_set() and not self._ws_failed.is_set():
                entry: dict = {"id": ident, "value": encoded}
                if element is not None:
                    entry["index"] = element
                self._send_ws("dataref_set_values", {"datarefs": [entry]})
                if path.startswith(OVR):
                    self._override_state[path] = bool(float(value))
                self._stick(ident, element, encoded, path)
                return True
            params = {"index": element} if element is not None else None
            answer = self._http.patch(f"{self._api}/datarefs/{ident}/value",
                                      params=params, json={"data": encoded},
                                      timeout=self.timeout_s)
            written = 200 <= answer.status_code < 300
            if written and path.startswith(OVR):
                self._override_state[path] = bool(float(value))
            if written:
                self._stick(ident, element, encoded, path)
            return written
        except (OSError, ValueError, TypeError, OverflowError,
                requests.RequestException):
            return False

    def _start_udp_plan_socket(self) -> None:
        """Open the fire-and-forget UDP socket used only for FPLN upload."""
        if self._socket is not None:
            return
        try:
            self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._peer = (socket.gethostbyname(self.host), self.port)
        except OSError:
            self._socket = None
            self._peer = None

    def weather_radar_points(self):
        # RADR is a UDP-link datagram, not part of the Web API. Returning an
        # empty scan is honest; synthesizing weather would not be.
        return []

    def _release_overrides(self) -> None:
        """Best-effort release of latched control overrides.

        Closing the websocket ends the subscriptions, but X-Plane's override
        datarefs are persistent simulator state. UDP close releases them on
        the primary transport; the Web API fallback must not strand the
        pilot's stick, pedals, brakes or levers either.
        """
        if not self._api:
            return
        # Handing the stick back ends the pilot-in-the-loop rewrite duty as
        # well: the sim owns the channels again, and a stale rebroadcast
        # would fight the hardware it was just returned to.
        with self._sticky_lock:
            self._sticky.clear()
            self._sticky_at.clear()
        # Unconditional on purpose: a restarted backend inherits latches its
        # fresh cache never saw, and releasing only cached flags strands a
        # stale stick or lever into the next flight.
        for flag in OVERRIDES:
            path = OVR + flag
            ident = self._verified_dataref_id(path)
            if ident is None:
                self._override_state[path] = False
                continue
            encoded_zero = self._encode_value(path, 0.0)
            with contextlib.suppress(requests.RequestException):
                self._http.patch(
                    f"{self._api}/datarefs/{ident}/value",
                    json={"data": encoded_zero}, timeout=.25)
            self._override_state[path] = False

    def _verified_dataref_id(self, path: str) -> int | None:
        """The current session's ID for a path, verified before a close-time write.

        Web API dataref IDs are session-local. Reusing a cached ID after an
        X-Plane restart could write zero to an unrelated dataref, the exact
        opposite of a safety release; ask the current server which ID the
        override path has now.
        """
        if not self._api:
            return None
        try:
            answer = self._http.get(
                f"{self._api}/datarefs",
                params=[("filter[name]", path), ("limit", 1),
                        ("fields", "id,name")],
                timeout=.25)
            rows = _rows(answer.json()) if answer.status_code == 200 else []
            for row in rows:
                if row.get("name") == path:
                    return int(row.get("id"))
        except (TypeError, ValueError, requests.RequestException):
            pass
        return None

    def close(self):
        self._stop.set()
        self._outbox.put(None)
        if (self._ws_thread is not None
                and self._ws_thread is not threading.current_thread()):
            self._ws_thread.join(timeout=1.0)
        self._ws_thread = None
        if (self._sticky_thread is not None
                and self._sticky_thread is not threading.current_thread()):
            self._sticky_thread.join(timeout=0.5)
        self._sticky_thread = None
        self._release_overrides()
        self._ws_ready.clear()
        self._answered.clear()
        if self._socket is not None:
            with contextlib.suppress(OSError):
                self._socket.close()
        self._socket = None
        self._peer = None
        self._sender = None
        self._controls.clear()
        self._api = ""
        http = getattr(self, "_http", None)
        if http is not None:
            with contextlib.suppress(Exception):
                http.close()
