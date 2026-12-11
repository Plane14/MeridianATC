"""Logging, doctor checks, and runtime diagnostics routes."""

from __future__ import annotations

from ._shared import (
    METRICS,
    RING,
    SESSION_ID,
    Engine,
    FastAPI,
    asyncio,
    diagnostics,
    health_report,
)


def register(app: FastAPI, engine: Engine) -> None:
    """Register /api/logs, /api/doctor, /api/diagnostics, /api/metrics/reset."""
    @app.get("/api/logs")
    async def logs(limit: int = 200, level: str = "") -> dict:
        """The most recent log records, newest last.

        Read from the ring in memory rather than from the file. The browser
        cannot reach the disk, and giving it a path to read would be a worse
        answer than serving what is already in this process.
        """
        return {
            "session": SESSION_ID,
            "records": RING.tail(min(max(1, limit), 1000), level),
        }


    @app.get("/api/doctor")
    async def doctor_view() -> dict:
        """The same report ``meridianatc doctor`` prints, for the panel.

        Every check touches something slow -- a database, a sound card, the
        simulator, the weather service -- so it runs on a worker thread rather
        than blocking the event loop and every other request with it.
        """
        return await asyncio.to_thread(health_report, engine.config)

    @app.get("/api/diagnostics")
    async def diagnostics_view() -> dict:
        """What to paste into a bug report.

        Deliberately not the configuration: that holds the API key, and a
        pilot reporting a fault should not be reporting their credentials.
        """
        return diagnostics()

    @app.post("/api/metrics/reset")
    async def reset_metrics() -> dict:
        METRICS.reset()
        return {"ok": True}

