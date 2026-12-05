"""Shared imports, static handler, and map/label constants for web routes."""

from __future__ import annotations

import asyncio
import contextlib
import ipaddress
import logging
import socket
import threading
import time
from collections import deque
from contextlib import asynccontextmanager
from dataclasses import asdict
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from ... import __version__
from ... import config as cfg
from ...atc.enroute import is_invented
from ...atc.language import LANGUAGE_NAMES, languages_for
from ...atc.written import as_written
from ...audio.announcements import EVENTS as ANNOUNCEMENT_EVENTS
from ...audio.io import InputMeter
from ...engine import Engine, Event, announcement_roots
from ...health import report as health_report
from ...install import SIZES_MB as SETUP_STEPS
from ...install import Installer
from ...logs import METRICS, RING, SESSION_ID, diagnostics
from ...navdata.channels import carrier_khz, same_channel, shown
from ...navdata.db import STATION_RANGE_NM
from ...sim.capabilities import capabilities
from ...update import Updater, quit_process
from ...update import cleanup as update_cleanup

log = logging.getLogger("meridianatc.web.server")
STATIC = Path(__file__).resolve().parents[1] / "static"
STATION_REACH_NM = max(STATION_RANGE_NM.values()) if STATION_RANGE_NM else 200.0


class PanelFiles(StaticFiles):
    """Our own HTML, CSS and JS, served from STATIC without persistent caching."""

    async def get_response(self, path: str, scope):
        response = await super().get_response(path, scope)
        if response.status_code == 200:
            response.headers["cache-control"] = "no-cache"
        return response


class _ConfigOnly:
    """Enough of an engine for :func:`_settings_view` while setup has none."""

    def __init__(self, config):
        self.config = config


PHASE_LABELS = {
    "clearance": "clearance", "taxi": "taxiing", "holding": "holding short",
    "ready": "ready for departure", "waiting": "holding short",
    "lineup": "lining up", "takeoff": "departing", "departed": "climbing out",
    "inbound": "inbound", "joining": "joining", "final": "on final",
    "landed": "landing roll", "taxi_in": "taxiing in", "parked": "parked",
    # The circuit, and the aeroplane that has just been sent round it again.
    "upwind": "upwind", "crosswind": "crosswind", "downwind": "downwind",
    "base": "base leg", "go_around": "going around",
}


# The English for each kind of instruction. The window overrides it from its
# own table when it is being read in something else; this is what it falls
# back to, and it is the same arrangement PHASE_LABELS has.
ORDER_LABELS = {
    "clearance": "cleared", "taxi": "taxi", "hold_short": "hold short",
    "line_up": "line up and wait", "takeoff": "cleared takeoff",
    "land": "cleared to land", "touch_and_go": "cleared for the option",
    "go_around": "go around", "extend": "extend downwind",
    "continue": "continue approach", "pattern": "join circuit",
    "handoff": "contact next", "taxi_in": "taxi to stand",
    "turn_out": "on course", "heading": "heading", "altitude": "climb to",
    "speed": "speed", "resume": "resume own navigation",
}


def _order_view(order: dict | None) -> dict[str, Any]:
    """What an aeroplane was last told, for the window.

    The kind travels as a token so the window can say it in the language it is
    being read in, and the English travels with it as the fallback for the
    window that is being read in English.
    """
    kind = (order or {}).get("kind", "")
    return {
        "kind": kind,
        "detail": (order or {}).get("detail", ""),
        "label": ORDER_LABELS.get(kind, kind.replace("_", " ")),
    }


# How close a field has to be for its runways to be drawn to scale, and how
# many fields get that treatment. Beyond a few miles a runway is shorter than
# the symbol for the aerodrome and drawing it adds nothing.
RUNWAY_DETAIL_NM = 18.0
RUNWAY_DETAIL_FIELDS = 4


# What the geographic map is given at each scale.
#
# Every row is one honest answer to "what can a person actually see here".
# The temptation at the wide end is to send everything and let the browser
# sort it out; forty thousand aerodromes is four megabytes of JSON and a grey
# smear, so the wide end sends the fields somebody would be looking for at
# that scale and the airspace they sit in.
#
#   up_to_nm      how wide the view is, in nautical miles across
#   min_rank      the smallest airport worth drawing (3 large, 2 medium,
#                 1 small, 0 heliports and strips)
#   airports      how many come back at most
#   boundaries    how many airspace regions, 0 for none
#   thin          keep one point in N of a region outline
#   runways       whether runway geometry is drawn at all
_MAP_DETAIL: tuple[dict[str, Any], ...] = (
    {"name": "aerodrome", "up_to_nm": 25, "min_rank": 0, "airports": 60,
     "boundaries": 0, "thin": 1, "runways": True, "runway_fields": 8,
     "stations": True, "station_fields": 12},
    {"name": "local", "up_to_nm": 80, "min_rank": 1, "airports": 200,
     "boundaries": 0, "thin": 1, "runways": True, "runway_fields": 4,
     "stations": True, "station_fields": 25},
    {"name": "area", "up_to_nm": 250, "min_rank": 1, "airports": 300,
     "boundaries": 12, "thin": 2, "runways": False, "runway_fields": 0,
     "stations": True, "station_fields": 40},
    {"name": "regional", "up_to_nm": 700, "min_rank": 2, "airports": 320,
     "boundaries": 30, "thin": 3, "runways": False, "runway_fields": 0,
     "stations": False, "station_fields": 0},
    {"name": "continental", "up_to_nm": 2500, "min_rank": 3, "airports": 300,
     "boundaries": 60, "thin": 5, "runways": False, "runway_fields": 0,
     "stations": False, "station_fields": 0},
    {"name": "world", "up_to_nm": 1e9, "min_rank": 3, "airports": 220,
     "boundaries": 90, "thin": 9, "runways": False, "runway_fields": 0,
     "stations": False, "station_fields": 0},
)


