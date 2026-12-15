"""BeyondATC as the air traffic service: the protocol bridge.

BeyondATC (MSFS) exposes a text WebSocket on port 41716 -- the one its
own in-sim toolbar speaks -- with no authentication and no sub-protocol.
This module is MeridianATC's client of it: the first officer picks the
requests it offers (``Actions:``) and reads its clearances
(``InfoBoxes:``), so the chain flies the aeroplane while BeyondATC works
the traffic. The protocol is unofficial, reverse-engineered by the
BATC-Remote project from toolbar v3.1; every parse here is defensive --
a frame that does not fit becomes noise in the log, never an exception.

Frames are ``Prefix: payload`` server-to-client (the space optional) and
``command: argument`` client-to-server (the space required, except for
``prompt_reply``). One frame, one message.
"""

from __future__ import annotations

import json
import logging
import re
import threading
import time

log = logging.getLogger(__name__)

BATC_PORT = 41716
PING_EVERY_S = 20.0
RECONNECT_AFTER_S = 5.0

# The modes CommsState reports in which the actions are not ours to use:
# a transmission or a request is already in flight.
BUSY_MODES = frozenset({"queued", "awaiting", "speaking", "request", "processing"})


class BatcMessage:
    """One frame from BeyondATC, parsed. ``kind`` is the lowercased
    prefix (``atc``, ``actions`` ...); ``payload`` the raw text after the
    colon; ``json`` the decoded object where the payload was JSON."""

    def __init__(self, kind: str, payload: str, decoded=None):
        self.kind = kind
        self.payload = payload
        self.json = decoded

    def __repr__(self):
        return f"BatcMessage({self.kind!r}, {self.payload[:40]!r})"


def parse_frame(frame: str) -> BatcMessage | None:
    """One text frame onto its message, never throwing. Anything that is
    not ``Word: rest`` is noise -- the protocol version may drift under
    us, and a bad frame must not cost the connection."""
    if not isinstance(frame, str):
        return None
    match = re.match(r"^([A-Za-z0-9_]+):\s?(.*)$", frame, re.DOTALL)
    if not match:
        return None
    kind, payload = match.group(1).lower(), match.group(2)
    decoded = None
    text = payload.strip()
    if text[:1] in ("{", "["):
        try:
            decoded = json.loads(text)
        except (ValueError, TypeError):
            # A trailing comma before the bracket is a known BeyondATC
            # serialization quirk in the Frequencies array.
            try:
                decoded = json.loads(re.sub(r",\s*([}\]])", r"\1", text))
            except (ValueError, TypeError):
                decoded = None
    return BatcMessage(kind, payload, decoded)


def parse_actions(payload: str) -> list[str]:
    """The ``Actions:`` frame onto the pilot's currently valid requests.
    The separator is U+00AC with a comma as fallback, and the list ends
    with a separator, which would otherwise read as a phantom empty
    action."""
    sep = "¬" if "¬" in payload else ","
    return [item.strip() for item in payload.split(sep) if item.strip()]


def command_for(action_label: str) -> str:
    """The frame that speaks one of the offered actions. The label must
    be exactly as received: BeyondATC matches it verbatim."""
    return f"set_action: {action_label}"


class BeyondATCClient:
    """A reconnecting WebSocket client of the BeyondATC server.

    The listener thread owns the socket; consumers read the latest state
    through the thread-safe attributes or register ``on(kind, fn)``. The
    client never writes application logic: it is the wire, plus just
    enough state to know what the wire currently says.
    """

    def __init__(self, host: str = "127.0.0.1", port: int = BATC_PORT,
                 clock=time.monotonic):
        self.host = host
        self.port = port
        self.clock = clock
        self._lock = threading.Lock()
        self._handlers: dict[str, list] = {}
        self._socket = None
        self._thread = None
        self._stop = threading.Event()
        self.connected = False
        # The latest of each stateful frame, as the toolbar would keep
        # them: who we talk to, what we may say, what we were cleared for.
        self.facility = ""
        self.actions: list[str] = []
        self.comms_mode = "ready"
        self.info_boxes: list[dict] = []
        self.load_stage = ""
        self.toolbar_version = ""

    # -- wiring ----------------------------------------------------------

    def on(self, kind: str, fn) -> None:
        """Register fn(message) for a frame kind, e.g. ``on("atc", ...)``."""
        with self._lock:
            self._handlers.setdefault(kind, []).append(fn)

    def _dispatch(self, message: BatcMessage) -> None:
        with self._lock:
            handlers = list(self._handlers.get(message.kind, ()))
        for fn in handlers:
            try:
                fn(message)
            except Exception:
                log.exception("beyondatc handler failed for %s", message.kind)

    # -- state -----------------------------------------------------------

    @property
    def radio_free(self) -> bool:
        """Whether the frequency is ours to speak on: nothing in flight
        in either direction. ``traffic`` means others are talking but the
        actions remain valid, per the toolbar's own rule."""
        return self.comms_mode in ("ready", "traffic")

    def action_available(self, fragment: str) -> str | None:
        """The exact action label containing the fragment, or None. The
        exact label matters -- ``Ready for departure`` is spoken as the
        verbatim string, not a paraphrase."""
        fragment = fragment.lower()
        for label in self.actions:
            if fragment in label.lower():
                return label
        return None

    def info(self, title_fragment: str) -> str | None:
        """The clearance box whose title matches, its ``<br>``s flattened
        to spaces -- ``Taxi to Runway`` and friends."""
        title_fragment = title_fragment.lower()
        for box in self.info_boxes:
            if title_fragment in str(box.get("title", "")).lower():
                return re.sub(r"<br\s*/?>", " ", str(box.get("info", ""))).strip()
        return None

    # -- lifecycle -------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run, name="beyondatc-ws", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        sock = self._socket
        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass
        thread = self._thread
        if thread is not None:
            thread.join(timeout=5.0)
        self._thread = None

    def send(self, frame: str) -> bool:
        """One command frame onto the wire. False when the connection is
        down -- the caller decides whether the loss matters; the wire
        itself retries silently."""
        sock = self._socket
        if sock is None or not self.connected:
            return False
        try:
            sock.send(frame)
            return True
        except Exception:
            return False

    def say_action(self, label: str) -> bool:
        return self.send(command_for(label))

    # -- the socket loop ---------------------------------------------------

    def _run(self) -> None:
        import asyncio
        asyncio.run(self._run_async())

    async def _run_async(self) -> None:
        import websockets
        url = f"ws://{self.host}:{self.port}"
        while not self._stop.is_set():
            try:
                async with websockets.connect(
                        url, ping_interval=None, close_timeout=2.0) as ws:
                    self._socket = _AsyncSendAdapter(
                        ws, asyncio.get_running_loop())
                    self.connected = True
                    log.info("beyondatc: connected to %s", url)
                    last_ping = self.clock()
                    while not self._stop.is_set():
                        try:
                            frame = await asyncio.wait_for(
                                ws.recv(), timeout=1.0)
                        except asyncio.TimeoutError:
                            frame = None
                        if isinstance(frame, str):
                            self._receive(frame)
                        now = self.clock()
                        if now - last_ping >= PING_EVERY_S:
                            last_ping = now
                            try:
                                await ws.send("ping")
                            except Exception:
                                break
            except Exception as exc:
                log.info("beyondatc: connection to %s failed: %s", url, exc)
            finally:
                self.connected = False
                self._socket = None
            if not self._stop.wait(RECONNECT_AFTER_S):
                continue
        self.connected = False

    def _receive(self, frame: str) -> None:
        message = parse_frame(frame)
        if message is None:
            return
        kind = message.kind
        if kind == "facility":
            self.facility = message.payload
        elif kind == "actions":
            self.actions = parse_actions(message.payload)
        elif kind == "commsstate" and isinstance(message.json, dict):
            self.comms_mode = str(message.json.get("mode", self.comms_mode))
        elif kind == "infoboxes" and isinstance(message.json, list):
            self.info_boxes = [box for box in message.json
                               if isinstance(box, dict)]
        elif kind == "loadstate" and isinstance(message.json, dict):
            self.load_stage = str(message.json.get("stage", ""))
        elif kind == "toolbarversion":
            self.toolbar_version = message.payload.strip()
        elif kind == "wipe":
            self.actions = []
            self.info_boxes = []
            self.facility = ""
        self._dispatch(message)


class _AsyncSendAdapter:
    """The synchronous ``send`` the client exposes, over the websocket
    the async loop owns. Frames are scheduled onto the loop the socket
    lives on; a loop already closed loses the frame, which the caller
    sees as a returned False only when the socket itself is gone."""

    def __init__(self, ws, loop):
        self._ws = ws
        self._loop = loop

    def send(self, frame: str) -> None:
        import asyncio
        if self._loop.is_running():
            asyncio.run_coroutine_threadsafe(self._ws.send(frame), self._loop)

    def close(self) -> None:
        pass
