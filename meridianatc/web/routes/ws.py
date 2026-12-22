"""WebSocket stream and static SPA mount routes."""

from __future__ import annotations

from ._shared import (
    STATIC,
    Engine,
    Event,
    FastAPI,
    FileResponse,
    PanelFiles,
    WebSocket,
    WebSocketDisconnect,
    asyncio,
    log,
)
from .state import snapshot


async def _state_pump(engine: Engine, broadcaster) -> None:
    """Push the aircraft state to the page a few times a second."""
    last: dict | None = None
    while True:
        await asyncio.sleep(0.4)
        try:
            current = snapshot(engine)
        except Exception:
            log.debug("state snapshot failed", exc_info=True)
            continue
        if current != last:
            last = current
            broadcaster.publish({"kind": "state", "state": current})


def event_sink(broadcaster):
    """Adapt engine events onto the broadcaster."""

    def sink(event: Event) -> None:
        broadcaster.publish({
            "kind": "event",
            # The key and its parameters, so the panel can say this in the
            # language it is being read in; the text is the English fallback.
            "key": event.key,
            "params": event.params,
            "type": event.kind,
            "text": event.text,
            "speaker": event.speaker,
            "at": event.at,
            # What the panel can do about it, when there is something to do.
            "action": event.action,
        })

    return sink




def register(app: FastAPI, engine: Engine, broadcaster) -> None:
    """Register WebSocket live stream and static SPA root."""
    @app.websocket("/ws")
    async def websocket(socket: WebSocket) -> None:
        await socket.accept()
        try:
            await socket.send_json({"kind": "snapshot", "state": snapshot(engine)})
            for payload in broadcaster.backlog():
                await socket.send_json(payload)
            broadcaster.clients.add(socket)
            while True:
                await socket.receive_text()   # the page only listens
        except WebSocketDisconnect:
            pass
        except Exception:
            log.debug("websocket closed", exc_info=True)
        finally:
            broadcaster.clients.discard(socket)

    app.mount("/", PanelFiles(directory=str(STATIC), html=True), name="static")

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(STATIC / "index.html",
                            headers={"cache-control": "no-cache"})

    return app





def register_setup(app: FastAPI, config, broadcaster, installer) -> None:
    """Register setup WebSocket and static SPA root."""
    @app.websocket("/ws")
    async def websocket(socket: WebSocket) -> None:
        """No snapshot and no transcript: there is no flight. Only the
        installer's progress, which is the whole reason the socket is open."""
        await socket.accept()
        broadcaster.clients.add(socket)
        try:
            await socket.send_json({"kind": "setup", "setup": installer.state()})
            while True:
                await socket.receive_text()
        except WebSocketDisconnect:
            pass
        except Exception:
            log.debug("websocket closed", exc_info=True)
        finally:
            broadcaster.clients.discard(socket)

    app.mount("/", PanelFiles(directory=str(STATIC), html=True), name="static")

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(STATIC / "index.html",
                            headers={"cache-control": "no-cache"})

    return app
