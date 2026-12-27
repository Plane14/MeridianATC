"""Flight state snapshot, frequencies, surface, guidance, and controller routes."""

from __future__ import annotations

from ._shared import (
    LANGUAGE_NAMES,
    STATION_REACH_NM,
    Any,
    Engine,
    FastAPI,
    as_written,
    asyncio,
    capabilities,
    carrier_khz,
    is_invented,
    languages_for,
    log,
    same_channel,
    shown,
    time,
)
from .flight import (
    _autonomous_view,
    _live_view,
    _profile_view,
    _traffic_strips,
    _within_reach,
)

_STANDBY_CACHE: dict[str, Any] = {"key": None, "name": ""}
_STATIONS_CACHE: dict[str, Any] = {"key": None, "count": 0}


def _checklist_names(engine: Engine) -> list[str]:
    """The checklist names the loaded book holds, without letting a broken
    checklist book take the whole state snapshot down with it."""
    crew = getattr(engine, "crew", None)
    if crew is None:
        return []
    try:
        titles = crew.checklist_titles()
    except Exception:
        log.debug("checklist titles unavailable", exc_info=True)
        return []
    if not isinstance(titles, dict):
        return []
    return sorted(str(name) for name in titles)


def _standby_station(engine: Engine) -> str:
    """Who answers on COM1 standby, for "Next" on the toolbar panel."""
    state = engine.state
    mhz = state.com1_standby
    if not mhz or not state.has_position:
        return ""
    key = (carrier_khz(mhz), round(state.latitude, 1), round(state.longitude, 1))
    if _STANDBY_CACHE["key"] == key:
        return _STANDBY_CACHE["name"]
    name = ""
    try:
        near = engine.navdb.all_stations_near(state.latitude, state.longitude,
                                              max_nm=STATION_REACH_NM)
        matching = [s for s in near if same_channel(s.mhz, mhz)]
        if matching:
            name = min(matching, key=lambda s: s.distance_nm).callsign
    except Exception:
        log.debug("standby station not found", exc_info=True)
    _STANDBY_CACHE.update(key=key, name=name)
    return name


def _stations_in_range(engine: Engine) -> int:
    """How many published frequencies reach the aeroplane, for the Comms
    tile. Cached on the same coarse position key as the standby lookup: the
    count changes when the aeroplane moves somewhere new, not every frame."""
    state = engine.state
    if not state.has_position:
        return 0
    key = (round(state.latitude, 1), round(state.longitude, 1))
    if _STATIONS_CACHE["key"] == key:
        return _STATIONS_CACHE["count"]
    try:
        count = len(_within_reach(engine))
    except Exception:
        log.debug("station count unavailable for the panel", exc_info=True)
        return _STATIONS_CACHE["count"]
    _STATIONS_CACHE.update(key=key, count=count)
    return count


def _progress(engine: Engine, session) -> float | None:
    """How far along the flight is, 0 to 1, by distance left to fly.

    Great circle from the departure to the destination against what is left
    from here: a straight-line answer, which is what a progress bar on a
    route strip needs and not a flight plan's distance.
    """
    from ...navdata.build import haversine_nm

    state = engine.state
    if (not session or not session.departure or not session.destination
            or not state.has_position):
        return None
    dep, dest = session.departure, session.destination
    total = haversine_nm(dep.lat, dep.lon, dest.lat, dest.lon)
    if total < 1:
        return None
    left = haversine_nm(state.latitude, state.longitude, dest.lat, dest.lon)
    return round(max(0.0, min(1.0, 1 - left / total)), 3)


def snapshot(engine: Engine) -> dict[str, Any]:
    """Everything the panel shows, in one object."""
    state = engine.state
    session = engine.session
    station = engine.station

    # Weather and the ATIS belong to a field, not to a frequency. With nothing
    # tuned the panel still has somewhere to report from: the field you are
    # standing on, or the nearest one.
    ident = station.ident if station is not None else ""
    if not ident and state.has_position:
        home = engine.navdb.home_airport(state.latitude, state.longitude)
        if home is None:
            home = engine.navdb.nearest_airport(state.latitude, state.longitude,
                                                max_nm=40.0, min_rank=1)
        ident = home.ident if home else ""

    weather = None
    atis_letter = ""
    airport = engine.navdb.airport(ident) if ident else None
    if ident:
        try:
            wx = engine.weather_for(ident)
            weather = {
                "wind_dir": round(wx.wind_dir),
                "wind_kt": round(wx.wind_kt),
                "gust_kt": round(wx.gust_kt),
                "qnh_hpa": round(wx.qnh_hpa),
                "altimeter_inhg": round(wx.altimeter_inhg, 2),
                "temperature_c": round(wx.temperature_c),
                "visibility_sm": round(wx.visibility_sm, 1),
            }
            report = engine.atis_for(ident)
            atis_letter = report.letter if report else ""
        except Exception:
            log.debug("weather unavailable for the panel", exc_info=True)

    return {
        "connected": state.connected,
        "source": state.source,
        "simulator": capabilities(state.source).name,
        "aircraft": {
            "callsign": session.aircraft.callsign.written if session else "",
            "spoken": session.aircraft.callsign.spoken_full if session else "",
            # The simulator names the type; without one, what the pilot filed.
            "type": state.type_code or engine.config.flight.aircraft_type,
            "wake": session.aircraft.wake if session else "",
        },
        "position": {
            "latitude": round(state.latitude, 4),
            "longitude": round(state.longitude, 4),
            "altitude_ft": round(state.altitude_ft),
            "heading": round(state.heading_true),
            "ground_speed_kt": round(state.ground_speed_kt),
            "on_ground": state.on_ground,
            "squawk": state.transponder_code,
        },
        "radio": {
            "com1": round(state.com1_active, 3),
            "com1_standby": round(state.com1_standby, 3),
            "com2": round(getattr(state, "com2_active", 0.0), 3),
            "com2_standby": round(getattr(state, "com2_standby", 0.0), 3),
            "talk": getattr(engine, "_radio_talk", 1),
            "com2_station": (engine.station2.callsign
                             if getattr(engine, "station2", None) else ""),
            # False in a cold and dark aeroplane: nothing heard, nothing sent.
            "powered": engine.radio_powered,
            "standby_station": _standby_station(engine),
            "station": station.callsign if station else "",
            "station_ident": station.ident if station else "",
            "station_short": station.callsign_short if station else "",
            # A sector's frequency made up for want of a published one
            # (atc/enroute.py), marked so the pilot can report the real one.
            "invented": is_invented(station),
            "airport": airport.spoken if airport else "",
            "airport_name": airport.name if airport else "",
            "here": ident,
            "position": station.position if station else "",
            # Live, like the bearing beside it: the station's own number is
            # from the moment it was tuned, and an aeroplane that crashed
            # and respawned, or flew a hundred miles without retuning, would
            # still show it.
            "distance_nm": (
                round(state.distance_to(airport.lat, airport.lon), 1)
                if station and airport and state.has_position
                else round(station.distance_nm, 1) if station else 0),
            # Which way the field is, for the panel in the simulator: its one
            # circular face is a bearing ring and a needle resting at north
            # would say the airport was straight ahead.
            "bearing": (round(state.bearing_to(airport.lat, airport.lon))
                        if station and airport and state.has_position else None),
        },
        "flight": {
            "departure": session.departure.ident if session and session.departure else "",
            "destination": (
                session.destination.ident if session and session.destination else ""
            ),
            "departure_name": (session.departure.name
                               if session and session.departure else ""),
            "destination_name": (session.destination.name
                                 if session and session.destination else ""),
            "sid": getattr(session, "sid", "") if session else "",
            "progress": _progress(engine, session),
            "phase": session.phase.value if session else "",
            "cruise_altitude_ft": engine.config.flight.cruise_altitude_ft,
            "assigned_altitude_ft": (
                round(session.assigned_altitude_ft)
                if session and session.assigned_altitude_ft is not None else 0),
            "runway": (
                session.departure_runway or session.arrival_runway if session else ""
            ),
            "pending": session.pending.kind if session and session.pending else "",
            "cleared_takeoff": bool(session and session.cleared_takeoff),
            "cleared_landing": bool(session and session.cleared_landing),
            "cleared_runway": session.cleared_runway if session else "",
            "squawk": session.squawk if session else "",
            # So the quick replies can be a circuit's, not an airway's.
            # Before there is a session they are the setting's, not "VFR".
            "rules": ("IFR" if (session.ifr if session
                                else engine.config.flight.ifr) else "VFR"),
            **_profile_view(engine, session),
            "pattern_work": bool(session and session.pattern_work),
        },
        "languages": [
            {"code": code, "name": LANGUAGE_NAMES.get(code, code)}
            for code in engine.languages
        ],
        "language": engine.last_language,
        # The checklist names this aeroplane's book holds, for the desktop
        # shell's Checklists screen.
        "checklists": _checklist_names(engine),
        "worked_here": (
            languages_for(station.ident) if station else engine.languages
        ),
        "weather": weather,
        "atis_letter": atis_letter,
        "transmitting": engine.microphone.recording,
        "playing": engine.player.busy,
        "autonomous": _autonomous_view(engine),
        "ground": (engine.gsx.state.describe()
                   if getattr(engine, "gsx", None) is not None
                   and engine.gsx.state.available else ""),
        "understanding": engine.understanding.describe(),
        # The bare model name, so the panel can put its own sentence around it
        # in whatever language it is being read in. Empty means rules only.
        "understanding_model": (
            f"{engine.understanding.provider.name} "
            f"({getattr(engine.understanding.provider, 'model', '?')})"
            if engine.understanding.model_available else ""
        ),
        # The other aeroplanes the controller is working, in the order a
        # controller would care about them: the arrivals by how close they
        # are, then everybody on the ground.
        "traffic": _traffic_strips(engine),
        # Every aeroplane out of the window, not only the dozen the strips
        # show: the worked ones, the parked ones, and everybody else's.
        "traffic_count": len(engine.traffic.positions(parked=True)),
        # The Comms tile's count, live off every snapshot rather than only
        # when the Airspace screen happens to load.
        "stations_in_range": _stations_in_range(engine),
        "live": _live_view(engine),
        # The data link: the open uplink and the exchange so far, while the
        # flight is logged on with a data authority; {} means none.
        "cpdlc": engine.cpdlc_view() if hasattr(engine, "cpdlc_view") else {},
        "stats": engine.understanding.stats.summary(),
        "ptt_key": engine.config.ptt.key,
        "ptt_mode": engine.config.ptt.mode,
        "radio_effects": engine.config.audio.radio_effects,
        "session_s": round(time.monotonic() - engine.started_at),
        # The last landing, measured, for the card that comes up after the
        # touchdown. The panel shows each one once, by its id, and only while
        # it is fresh -- a window opened an hour after the flight is not the
        # moment to announce how it landed.
        "landing": _landing_view(engine),
    }


def _landing_view(engine: Engine) -> dict[str, Any] | None:
    monitor = getattr(engine, "landing", None)
    report = getattr(monitor, "report", None)
    if report is None or not engine.config.ui.landing_report:
        return None
    return report.view()




def register(app: FastAPI, engine: Engine) -> None:
    """Register live state, frequency, surface, guidance, and ATIS GET endpoints."""
    @app.get("/api/state")
    def state() -> dict:
        return snapshot(engine)

    @app.get("/api/frequencies")
    def frequencies(ident: str = "") -> dict:
        """Stations at an airport, or everything within range of the aircraft."""
        db = engine.navdb
        if ident:
            airport = db.airport(ident)
            if airport is None:
                return {"airport": ident, "stations": []}
            stations = db.stations(airport.ident)
            name = airport.name
        else:
            position = engine.state
            if not position.has_position:
                return {"airport": "", "stations": []}
            stations = db.all_stations_near(
                position.latitude, position.longitude, max_nm=40
            )
            nearest = db.home_airport(position.latitude, position.longitude)
            if nearest is None:
                nearest = db.nearest_airport(position.latitude, position.longitude,
                                             max_nm=40)
            name = nearest.spoken if nearest else ""

        order = ["ATIS", "AWOS", "DEL", "GND", "TWR", "DEP", "APP", "CTR",
                 "CTAF", "INFO"]
        rows = []
        seen: set[tuple[str, int]] = set()
        # Nearest field first: the airport you are standing on matters more
        # than one nine miles away that happens to publish a tower frequency
        # alphabetically earlier.
        for station in sorted(
                stations,
                key=lambda s: (round(s.distance_nm),
                               order.index(s.position) if s.position in order else 99,
                               s.priority, s.mhz)):
            # One row a channel at a field: 126.625 from one source and
            # 126.630 from another are one transmitter, and listing both
            # read as two frequencies.
            channel = (station.ident, carrier_khz(station.mhz))
            if channel in seen:
                continue
            seen.add(channel)
            rows.append({
                # The number a controller there says (channels.shown): the
                # channel name in 8.33 airspace, the carrier elsewhere.
                # Tuning either works: the match is made on the carrier.
                "mhz": shown(station.mhz, station.ident),
                "carrier": round(station.mhz, 3),
                "position": station.position,
                "callsign": station.callsign,
                "ident": station.ident,
                "distance_nm": round(station.distance_nm, 1),
            })
        return {"airport": name, "stations": rows[:60]}


    @app.get("/api/atis")
    async def atis_text(ident: str = "", language: str = "") -> dict:
        """The current ATIS as text, without transmitting it.

        The panel shows the wording on the Frequencies screen; playing it is a
        separate action, because reading it and hearing it are different
        things to want.
        """
        target = (ident or "").upper() or None
        if target is None:
            station = engine.station
            target = station.ident if station else ""
        if not target:
            return {"ok": False}
        report = await asyncio.to_thread(engine.atis_for, target, language or None)
        if report is None:
            return {"ok": False, "ident": target}
        return {
            "ok": True,
            "ident": target,
            "letter": report.letter,
            # Read on the screen, so written the way a pilot writes.
            "text": as_written(report.text),
            "runways": list(getattr(report, "landing_runways", []) or []),
        }


    @app.get("/api/surface")
    def surface() -> dict:
        """Where the aeroplane is on the airport's taxi graph.

        The simulator's own layout data, interpreted -- never simulated: the
        stand, the taxiway edge, and along it how far, plus the remaining
        metres to the issued route's clearance limit when one was given.
        """
        from ...atc.surface import locate, progress

        state = engine.state
        session = getattr(engine, "session", None)
        airport = getattr(session, "departure", None) \
            if getattr(session, "phase", None) is not None \
            and getattr(session.phase, "value", "") in (
                "preflight", "cleared", "pushback", "taxi_out",
                "holding_short") else getattr(session, "destination", None)
        layout = engine.ground_layout(
            getattr(airport, "ident", "") or "") if airport else None
        pos = locate(layout, state.latitude, state.longitude)
        route = progress(layout, state.latitude, state.longitude,
                         getattr(session, "taxi_route", []) or []) \
            if layout else {}
        return {"found": pos.found, "stand": pos.stand,
                "taxiway": pos.taxiway, "along": pos.along,
                "offset_m": pos.offset_m, **route}

    @app.get("/api/guidance")
    def guidance() -> dict:
        """The non-authoritative next-call hint (StormATC's advisor, ported).

        It only ever describes what the session already knows; it cannot
        grant, extend, or withhold a clearance.
        """
        from ...atc.guidance import for_session

        session = getattr(engine, "session", None)
        plan_known = bool(getattr(session, "flight_plan_open", False)
                          or getattr(session, "destination", None))
        aircraft = getattr(session, "aircraft", None)
        callsign = getattr(getattr(aircraft, "callsign", None),
                           "spoken_full", "") or ""
        hint = for_session(session, plan_known=plan_known,
                           spoken_callsign=callsign)
        return {"title": hint.title, "detail": hint.detail,
                "example": hint.example}

