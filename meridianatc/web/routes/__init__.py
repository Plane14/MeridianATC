"""Modular FastAPI route registrations for MeridianATC."""

from __future__ import annotations

from . import comms, diagnostics, flight, phrases, settings, state, ws


def register_routes(app, engine, broadcaster) -> None:
    """Register all API routes, WebSocket stream, and static mount."""
    state.register(app, engine)
    phrases.register(app, engine)
    flight.register(app, engine)
    comms.register(app, engine)
    diagnostics.register(app, engine)
    settings.register(app, engine, broadcaster)
    ws.register(app, engine, broadcaster)


def register_setup_routes(app, config, broadcaster, installer) -> None:
    """Register first-run setup API routes, WebSocket stream, and static mount."""
    phrases.register(app, None)
    settings.register_setup(app, config, broadcaster, installer)
    ws.register_setup(app, config, broadcaster, installer)


__all__ = [
    "comms", "diagnostics", "flight", "phrases", "settings", "state", "ws",
    "register_routes", "register_setup_routes",
]
