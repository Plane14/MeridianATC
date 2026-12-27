"""FastAPI web server and localhost origin guard for MeridianATC."""

from __future__ import annotations

import asyncio
import contextlib
import logging
import threading
from collections import deque
from contextlib import asynccontextmanager

from fastapi import FastAPI, WebSocket
from fastapi.middleware.cors import CORSMiddleware

from ..engine import Engine
from ..install import Installer
from .guard import _host_name, _host_ok, _origin_ok, _OwnMachineOnly, _same_machine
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
        self._tasks: set[asyncio.Task] = set()
        # One send lock per client, so the greeting (snapshot + backlog) and
        # live broadcasts never write to the same socket at once.
        self._send_locks: dict[WebSocket, asyncio.Lock] = {}

    def bind(self, loop: asyncio.AbstractEventLoop) -> None:
        self.loop = loop

    def _schedule(self, payload: dict) -> None:
        task = asyncio.create_task(self._send(payload))
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)

    def publish(self, payload: dict) -> None:
        """Called from any thread."""
        with self._lock:
            # Periodic state snapshots must not evict transcript/event history;
            # reconnecting clients receive the latest state via initial().
            if payload.get("kind") != "state":
                self.history.append(payload)
            loop = self.loop
            if loop is None or loop.is_closed():
                return
            # The coroutine is made inside the loop's own callback: creating it
            # here and then finding the loop closed in call_soon_threadsafe would
            # leave a coroutine nothing ever awaits.
            with contextlib.suppress(RuntimeError):
                loop.call_soon_threadsafe(self._schedule, payload)

    async def greet(self, socket: WebSocket, initial,
                    *, replay: bool = True) -> None:
        """Send a new client its first frame and backlog, then subscribe it.

        The client's send lock is held for the whole greeting, so a broadcast
        published while the snapshot and backlog are going out waits its turn
        and is never interleaved with them or lost in the gap before the
        socket was added to the fan-out.
        """
        lock = asyncio.Lock()
        async with lock:
            with self._lock:
                backlog = list(self.history) if replay else []
                self._send_locks[socket] = lock
                self.clients.add(socket)
            try:
                await socket.send_json(
                    initial() if callable(initial) else initial)
                for payload in backlog:
                    # Marked, not mutated: the same dict is still live history
                    # for the clients already connected. The flag tells the
                    # page this is a replay -- rebuild the transcript, but do
                    # not run the side effects (dialogs, cleared boxes) a
                    # live event earns.
                    await socket.send_json({**payload, "replay": True})
            except Exception:
                self.forget(socket)
                raise

    def forget(self, socket: WebSocket) -> None:
        self.clients.discard(socket)
        self._send_locks.pop(socket, None)

    async def _send(self, payload: dict) -> None:
        dead = []
        for client in list(self.clients):
            lock = self._send_locks.get(client)
            if lock is None:
                continue
            try:
                async with lock:
                    if client in self.clients:
                        await client.send_json(payload)
            except Exception:
                dead.append(client)
        for client in dead:
            self.forget(client)

    def backlog(self) -> list[dict]:
        with self._lock:
            return list(self.history)




_ALLOWED_ORIGIN_REGEX = (
    r"^(?:coui://[A-Za-z0-9._-]+(?:/[^\s]*)?"
    r"|https?://(?:127\.0\.0\.1|localhost|\[::1\])(?::\d{1,5})?)$"
)


def _add_cors(app: FastAPI) -> None:
    """Let loopback panel pages and the simulator's coui panel reach the API."""
    app.add_middleware(
        CORSMiddleware,
        allow_origins=[],
        allow_origin_regex=_ALLOWED_ORIGIN_REGEX,
        allow_credentials=False,
        allow_methods=["GET", "POST", "PUT", "PATCH", "DELETE", "OPTIONS"],
        allow_headers=["Content-Type", "Accept"],
    )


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
    _add_cors(app)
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
    _add_cors(app)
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
