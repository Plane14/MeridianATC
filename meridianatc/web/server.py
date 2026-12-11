"""FastAPI web server and localhost origin guard for MeridianATC."""

from __future__ import annotations

import asyncio
import contextlib
import ipaddress
import logging
import socket
import threading
from collections import deque
from contextlib import asynccontextmanager
from urllib.parse import urlsplit

from fastapi import FastAPI, WebSocket
from fastapi.middleware.cors import CORSMiddleware

from ..engine import Engine
from ..install import Installer
from .routes import register_routes, register_setup_routes
from .routes._shared import (
    _MAP_DETAIL,
    ORDER_LABELS,
    PHASE_LABELS,
    RUNWAY_DETAIL_FIELDS,
    RUNWAY_DETAIL_NM,
    STATIC,
    STATION_REACH_NM,
    PanelFiles,
    _ConfigOnly,
    _order_view,
)
from .routes.flight import (
    _areas_view,
    _detail_for,
    _final_view,
    _inside,
    _live_view,
    _ownship,
    _profile_view,
    _route_view,
    _runway_lines,
    _runway_shapes,
    _taxi_route,
    _thin,
    _traffic_strips,
    _traffic_view,
    _within_reach,
)
from .routes.phrases import (
    CANONICAL_PHRASES,
    VFR_CIRCUIT_PHRASES,
    VFR_PHRASES,
    phrases_for,
)
from .routes.settings import (
    SECRETS,
    SettingsRefused,
    _announcements,
    _apply_settings,
    _check_all,
    _controller_routes,
    _controllers,
    _device_value,
    _devices,
    _first_officer_preview,
    _gsx_installed,
    _plan_view,
    _settings_view,
    _switch_clone_model,
)
from .routes.state import _landing_view, _progress, _standby_station, snapshot
from .routes.ws import _state_pump, event_sink

log = logging.getLogger(__name__)
_LOCAL_HOSTS = {"127.0.0.1", "localhost", "::1"}


def _host_name(host: str) -> str:
    raw = (host or "").strip()
    if raw.startswith("[") and "]" in raw:
        return raw[1:raw.index("]")].lower()
    return raw.split(":", 1)[0].strip("[]").lower()


def _host_ok(host: str) -> bool:
    """Whether the addressed Host is one a DNS answer cannot fake.

    An IP literal cannot be re-bound, and neither can this machine's own
    name; a stranger's domain pointed at loopback is what DNS rebinding
    is, so any other name is refused.
    """
    name = _host_name(host)
    if not name:
        return True                        # HTTP/1.0 carries no Host
    try:
        ipaddress.ip_address(name)
        return True
    except ValueError:
        pass
    return name in _LOCAL_HOSTS or name == socket.gethostname().lower()


def _origin_ok(origin: str, host: str = "") -> bool:
    """Whether the page a request came from is one that may call the API."""
    if origin == "null":
        # Opaque origins: a file:// page, the simulator's own panel frames.
        # Any website can produce one too, through a sandboxed iframe or a
        # data: URL, so it is only trusted pointed at this machine itself.
        name = _host_name(host)
        if not name:
            return True
        try:
            return ipaddress.ip_address(name).is_loopback
        except ValueError:
            return name in _LOCAL_HOSTS
    parts = urlsplit(origin)
    if parts.scheme == "coui":
        return True                # the simulator's panel
    if parts.scheme not in ("http", "https"):
        return False
    name = (parts.hostname or "").lower()
    if name in _LOCAL_HOSTS:
        return True
    # A page this server itself served comes back with the request's own
    # host -- that is how the panel works over the LAN (--host 0.0.0.0).
    return bool(host) and name == _host_name(host)


def _same_machine(scope) -> bool:
    """Whether an ASGI request may reach the API under the origin rules."""
    headers = {key.lower(): value
               for key, value in scope.get("headers") or ()}
    host = headers.get(b"host", b"").decode("latin-1")
    if not _host_ok(host):
        return False
    if headers.get(b"sec-fetch-site") == b"cross-site":
        return False
    origin = headers.get(b"origin")
    return origin is None or _origin_ok(origin.decode("latin-1"), host)


class _OwnMachineOnly:
    """ASGI middleware refusing what a stranger's page can send.

    The API carries no login: every endpoint answers whoever can reach the
    port. On loopback that is only this machine's programs -- plus any web
    page the pilot happens to open, because a browser will gladly POST or
    open a websocket at 127.0.0.1 from a page served anywhere on the
    internet. Browsers stamp those calls with the page's Origin and a
    Sec-Fetch-Site, and a script can remove neither, so a request carrying
    either that says another site sent it is refused. Everything without
    them -- the simulator's panel, the console, a script of the pilot's own
    -- is let through exactly as before.
    """

    def __init__(self, app):
        self.app = app

    async def __call__(self, scope, receive, send):
        if scope["type"] in ("http", "websocket") and not _same_machine(scope):
            if scope["type"] == "websocket":
                await send({"type": "websocket.close", "code": 1008})
            else:
                await send({
                    "type": "http.response.start", "status": 403,
                    "headers": [(b"content-type", b"text/plain")],
                })
                await send({
                    "type": "http.response.body",
                    "body": b"the MeridianATC panel only answers its own pages",
                })
            return
        await self.app(scope, receive, send)


class Broadcaster:
    """Fans engine events out to every connected browser.

    The engine runs on its own threads and knows nothing about asyncio, so
    events are handed across with ``call_soon_threadsafe`` and buffered. A page
    that connects late is sent the backlog, so opening the interface
    mid-flight shows the conversation so far rather than an empty screen.
    """

    def __init__(self, history: int = 300):
        self.clients: set[WebSocket] = set()
        self.history: deque[dict] = deque(maxlen=history)
        self.loop: asyncio.AbstractEventLoop | None = None
        self._lock = threading.Lock()

    def bind(self, loop: asyncio.AbstractEventLoop) -> None:
        self.loop = loop

    def publish(self, payload: dict) -> None:
        """Called from any thread."""
        with self._lock:
            self.history.append(payload)
        loop = self.loop
        if loop is None or loop.is_closed():
            return
        # The coroutine is made inside the loop's own callback: creating it
        # here and then finding the loop closed in call_soon_threadsafe would
        # leave a coroutine nothing ever awaits.
        with contextlib.suppress(RuntimeError):
            loop.call_soon_threadsafe(
                lambda: asyncio.create_task(self._send(payload)))

    async def _send(self, payload: dict) -> None:
        dead = []
        for client in list(self.clients):
            try:
                await client.send_json(payload)
            except Exception:
                dead.append(client)
        for client in dead:
            self.clients.discard(client)

    def backlog(self) -> list[dict]:
        with self._lock:
            return list(self.history)




def create_app(engine: Engine, broadcaster: Broadcaster) -> FastAPI:
    @asynccontextmanager
    async def lifespan(app: FastAPI):
        broadcaster.bind(asyncio.get_running_loop())
        pump = asyncio.create_task(_state_pump(engine, broadcaster))
        try:
            yield
        finally:
            pump.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await pump

    app = FastAPI(title="meridianatc", docs_url=None, redoc_url=None,
                  lifespan=lifespan)
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=False,
        allow_methods=["*"],
        allow_headers=["*"],
    )
    app.add_middleware(_OwnMachineOnly)
    register_routes(app, engine, broadcaster)
    return app


def create_setup_app(config, broadcaster: Broadcaster) -> FastAPI:
    """The panel on a machine where nothing has been downloaded yet."""
    @asynccontextmanager
    async def lifespan(app: FastAPI):
        broadcaster.bind(asyncio.get_running_loop())
        yield

    app = FastAPI(title="meridianatc setup", docs_url=None, redoc_url=None,
                  lifespan=lifespan)
    app.add_middleware(
        CORSMiddleware, allow_origins=["*"], allow_credentials=False,
        allow_methods=["*"], allow_headers=["*"],
    )
    app.add_middleware(_OwnMachineOnly)

    installer = Installer(
        config,
        on_change=lambda state: broadcaster.publish(
            {"kind": "setup", "setup": state}),
    )
    register_setup_routes(app, config, broadcaster, installer)
    return app


def serve_setup(config, broadcaster: Broadcaster, host: str, port: int) -> None:
    """Run the setup-only panel. Blocks until interrupted."""
    import uvicorn

    app = create_setup_app(config, broadcaster)
    uvicorn.Server(uvicorn.Config(app, host=host, port=port,
                                  log_level="warning", access_log=False)).run()


def serve(engine: Engine, broadcaster: Broadcaster, host: str, port: int) -> None:
    """Run the server. Blocks until interrupted."""
    import uvicorn

    app = create_app(engine, broadcaster)
    config = uvicorn.Config(app, host=host, port=port, log_level="warning",
                            access_log=False)
    uvicorn.Server(config).run()


__all__ = [
    "Broadcaster", "CANONICAL_PHRASES", "ORDER_LABELS", "PHASE_LABELS",
    "PanelFiles", "RUNWAY_DETAIL_FIELDS", "RUNWAY_DETAIL_NM", "SECRETS",
    "STATIC", "STATION_REACH_NM", "SettingsRefused", "VFR_CIRCUIT_PHRASES",
    "VFR_PHRASES", "_ConfigOnly", "_MAP_DETAIL", "_OwnMachineOnly",
    "_announcements", "_apply_settings", "_areas_view", "_check_all",
    "_controller_routes", "_controllers", "_detail_for", "_device_value",
    "_devices", "_final_view", "_first_officer_preview", "_gsx_installed",
    "_host_name", "_host_ok", "_inside", "_landing_view", "_live_view",
    "_order_view", "_origin_ok", "_ownship", "_plan_view", "_profile_view",
    "_progress", "_route_view", "_runway_lines", "_runway_shapes",
    "_same_machine", "_settings_view", "_standby_station", "_state_pump",
    "_switch_clone_model", "_taxi_route", "_thin", "_traffic_strips",
    "_traffic_view", "_within_reach", "create_app", "create_setup_app",
    "event_sink", "phrases_for", "serve", "serve_setup", "snapshot",
]
