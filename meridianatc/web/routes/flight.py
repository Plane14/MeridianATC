"""Airspace, map, live traffic, scene, mission, trainer, flight plan, and FO routes."""

from __future__ import annotations

import math
import threading

from ._shared import (
    _MAP_DETAIL,
    PHASE_LABELS,
    RUNWAY_DETAIL_FIELDS,
    RUNWAY_DETAIL_NM,
    STATION_RANGE_NM,
    STATION_REACH_NM,
    Any,
    Engine,
    FastAPI,
    _order_view,
    asyncio,
    carrier_khz,
    log,
    same_channel,
    shown,
)
from .settings import _plan_view, _settings_view


def _detail_for(span_nm: float) -> dict[str, Any]:
    """Which row of the detail table a view of this width gets."""
    for level in _MAP_DETAIL:
        if span_nm <= level["up_to_nm"]:
            return level
    return _MAP_DETAIL[-1]


def _inside(lat: float, lon: float, south: float, north: float,
            west: float, east: float) -> bool:
    """Whether a point is in a rectangle, the date line included.

    A window that spans 180 degrees has a west edge numerically east of its
    east edge. Everything that tests a longitude has to know that, and the
    ones that do not are the ones that go blank halfway across the Pacific.
    """
    if not (south <= lat <= north):
        return False
    west = ((west + 180.0) % 360.0) - 180.0
    east = ((east + 180.0) % 360.0) - 180.0
    lon = ((lon + 180.0) % 360.0) - 180.0
    if west > east:
        return lon >= west or lon <= east
    return west <= lon <= east


def _thin(ring: list, step: int) -> list:
    """Every ``step``-th point of an outline, with the ends kept.

    Crude next to a real simplification, and right here for the same reason
    the real one is right in the build script: this runs while a flight is in
    progress, several times a second, and the cheapest correct answer wins.
    An airspace boundary is a legal fiction with no fine detail to lose.
    """
    if step <= 1 or len(ring) <= 8:
        return [[round(float(x), 3), round(float(y), 3)] for x, y in ring]
    kept = ring[::step]
    if kept[-1] is not ring[-1]:
        kept = kept + [ring[-1]]
    return [[round(float(x), 3), round(float(y), 3)] for x, y in kept]


def _traffic_view(engine: Engine) -> list[dict[str, Any]]:
    """Every aeroplane on the frequency, as the maps draw it.

    With the rest of its route (``path``) and the facts the card beside it
    shows, which the engine knows and the panel only puts into words.
    """
    traffic = []
    # The parked ones too: the map is about the window, and an FSLTL apron
    # with forty aeroplanes on it is most of what is out of it.
    for flight in engine.traffic.positions(parked=True):
        traffic.append({
            **flight,
            "lat": round(flight["lat"], 6),
            "lon": round(flight["lon"], 6),
            "label": PHASE_LABELS.get(flight["phase"], flight["phase"]),
            "order": _order_view(flight.get("order")),
            "in_simulator": bool(
                flight.get("observed")
                or engine.simtraffic.has(flight["callsign"])),
        })
    return traffic


def _open_runways(db, ident: str):
    """Runways at a field with both surveyed ends, in one place."""
    for runway in db.runways(ident):
        if runway.closed:
            continue
        if (runway.le_lat is None or runway.le_lon is None
                or runway.he_lat is None or runway.he_lon is None):
            continue
        yield runway


def _runway_lines(db, ident: str) -> list[dict[str, Any]]:
    """Runways at a field, in real coordinates, for the geographic map."""
    lines = []
    for runway in _open_runways(db, ident):
        lines.append({
            "le_ident": runway.le_ident,
            "he_ident": runway.he_ident,
            "length_ft": round(runway.length_ft or 0.0),
            "hard": runway.is_hard,
            "le_lat": round(runway.le_lat, 6), "le_lon": round(runway.le_lon, 6),
            "he_lat": round(runway.he_lat, 6), "he_lon": round(runway.he_lon, 6),
        })
    return lines


def _within_reach(engine: Engine) -> list[dict[str, Any]]:
    """Every station whose coverage actually reaches the aircraft.

    Centred on the aeroplane rather than on the map, and computed here rather
    than filtered in the page, because the page only has what is inside the
    window -- and the window is exactly what this must not depend on.
    """
    state = engine.state
    if not state.has_position:
        return []
    db = engine.navdb
    tuned = engine.station
    out: list[dict[str, Any]] = []
    seen: set[tuple[str, int]] = set()
    for station in db.all_stations_near(state.latitude, state.longitude,
                                        max_nm=STATION_REACH_NM):
        reach = STATION_RANGE_NM.get(station.position, 40.0)
        if station.distance_nm > reach:
            continue
        # One a channel, as in the frequency list.
        key = (station.ident, carrier_khz(station.mhz))
        if key in seen:
            continue
        seen.add(key)
        out.append({
            "ident": station.ident,
            "position": station.position,
            "mhz": shown(station.mhz, station.ident),
            "carrier": round(station.mhz, 3),
            "callsign": station.callsign,
            "distance_nm": round(station.distance_nm, 1),
            "range_nm": reach,
            "tuned": bool(tuned and same_channel(tuned.mhz, station.mhz)
                          and tuned.ident == station.ident),
        })
    out.sort(key=lambda s: s["distance_nm"])
    return out[:60]


# The widest coverage any position has, so the search for who can hear you
# starts from a box big enough to contain all of them.

def _route_view(engine) -> dict | None:
    """The filed route for the chart: its fixes and the leg being flown.

    Drawn as a line under everything else, the active leg brighter, so a
    controller who says "direct XIBIL" can be read against where XIBIL is.
    """
    route = getattr(engine, "route", None)
    if not route:
        return None
    progress = getattr(engine, "route_progress", None)
    return {
        "fixes": [{"ident": f.ident, "lat": round(f.lat, 5),
                   "lon": round(f.lon, 5), "marker": f.is_marker}
                  for f in route.fixes],
        "leg": progress.leg if progress is not None else None,
        "source": route.source,
    }


def _areas_view(engine) -> list[dict]:
    """The approach areas of the flight's two fields, for the chart, the one
    the flight will be handed to next marked.

    Labelled with this program's own approach station for the field, never
    the area's name in the source file, so what the chart says is what the
    controller will be called.
    """
    session = getattr(engine, "session", None)
    if session is None:
        return []
    leaving = "handoff:centre" not in session.advisories \
        and session.phase.outbound
    out = []
    for field, role in ((session.departure, "departure"),
                        (session.destination, "arrival")):
        area = engine._terminal_area(field) if field is not None else None
        if area is None:
            continue
        station = (engine.brain.controller_at(field.ident, "APP")
                   or engine.brain.controller_at(field.ident, "DEP"))
        out.append({
            "field": field.ident,
            "label": station.callsign if station is not None else field.ident,
            "role": role,
            "next": (role == "departure") == leaving,
            "rings": [[[round(lat, 4), round(lon, 4)] for lon, lat in ring]
                      for ring in area.rings],
        })
    return out


# The chart draws the arrival's final from this far out; further, the
# pattern is a few pixels on a view that is showing the cruise.
FINAL_VIEW_NM = 80.0
# How far out the final cone is drawn: the furthest any clearance measures
# an aeroplane in it (the STAR join's 30 miles).
CONE_VIEW_NM = 30.0


def _live_view(engine) -> dict[str, Any]:
    """The live traffic, for the settings card and the chart: whose traffic
    flies, the feed's state and source, how old its last answer is, and how
    many aeroplanes are real and how many invented."""
    from ...integrations.fsltl import traffic_source

    sim = getattr(getattr(engine, "state", None), "source", "") or engine.config.sim.simulator
    source = traffic_source(engine.config.traffic, simulator=sim)
    feed = getattr(engine, "live_feed", None)
    if source != "meridianatc":
        return {"status": "fsltl", "flies": source}
    if feed is None:
        return {"status": "off", "flies": source}
    state = feed.state
    traffic = engine.traffic
    live = sum(1 for f in traffic.flights
               if f.observed and f.source == "live" and not f.done)
    live += sum(1 for one in traffic.parked_observed if one.live)
    invented = sum(1 for f in traffic.flights if not f.observed and not f.done)
    invented += len(traffic.statics)
    return {"status": state.status, "flies": source, "source": state.source,
            "age_s": state.age_s, "live": live, "invented": invented,
            "resting": [list(r) for r in state.resting],
            "dropped": list(state.dropped)}


def _final_view(engine) -> dict[str, Any] | None:
    """The final the arrival is being worked onto, for the chart: the
    extended centreline, the cone every arrival clearance is measured in, and
    the vector pattern's downwind, base and gate on the side in use.

    The same geometry :mod:`atc.vectors` vectors with, at the speed the
    aeroplane is doing, so the pattern on the chart is the one the next
    heading comes from. The side is the one the controller chose, else the
    side the aeroplane is on.
    """
    from ...atc import vectors as vec
    from ...atc.final import CONE_DEG, final_for
    from ...atc.procedures import frame
    from ...navdata.build import haversine_nm, project

    session = getattr(engine, "session", None)
    state = engine.state
    if session is None or session.phase.outbound \
            or session.destination is None:
        return None
    field = session.destination
    if state.has_position and haversine_nm(
            state.latitude, state.longitude, field.lat, field.lon) \
            > FINAL_VIEW_NM:
        return None
    choice = getattr(session, "approach_choice", None)
    runway = (getattr(getattr(choice, "approach", None), "runway", "")
              or session.arrival_runway)
    final = final_for(engine.navdb, field.ident, runway)
    if final is None:
        return None

    outbound = (final.course + 180.0) % 360.0
    right = (final.course + 90.0) % 360.0

    def at(out: float, side: float) -> list[float]:
        lat, lon = project(final.lat, final.lon, outbound, out)
        if side:
            lat, lon = project(lat, lon, right, side)
        return [round(lat, 5), round(lon, 5)]

    side = session.vector_side or 0.0
    if not side and state.has_position:
        side = 1.0 if frame(final, state.latitude, state.longitude)[1] >= 0 \
            else -1.0
    side = side or 1.0
    p = vec.pattern_for(float(getattr(state, "ground_speed_kt", 0.0) or 0.0))
    abeam = p.offset_nm * side
    cone = [[round(final.lat, 5), round(final.lon, 5)]]
    for k in range(-6, 7):
        lat, lon = project(final.lat, final.lon,
                           outbound + CONE_DEG * k / 6.0, CONE_VIEW_NM)
        cone.append([round(lat, 5), round(lon, 5)])
    return {
        "runway": final.runway,
        "centreline": [at(0.0, 0.0), at(p.base_nm + 3.0, 0.0)],
        "cone": cone,
        "downwind": [at(0.0, abeam), at(p.base_nm, abeam)],
        "base": [at(p.base_nm, abeam), at(p.base_nm, 0.0)],
        "gate": at(p.gate_nm, 0.0),
        "side": "right" if side > 0 else "left",
        "leg": session.vector_leg or None,
    }


def _ownship(engine: Engine) -> dict[str, Any] | None:
    """Where you are, for a map that is not necessarily centred on you."""
    state = engine.state
    if not state.has_position:
        return None
    session = engine.session
    return {
        "lat": round(state.latitude, 5),
        "lon": round(state.longitude, 5),
        "heading": round(state.heading_true),
        "track": round(state.track_true if state.track_true is not None
                        else state.heading_true),
        "altitude_ft": round(state.altitude_ft),
        "ground_speed_kt": round(state.ground_speed_kt),
        "vertical_rate_fpm": round(state.vertical_speed_fpm),
        "on_ground": state.on_ground,
        "callsign": (session.aircraft.callsign.written if session else ""),
        "type": state.type_code or engine.config.flight.aircraft_type,
        "squawk": state.transponder_code,
        "com1": round(state.com1_active, 3),
        "com2": round(getattr(state, "com2_active", 0.0), 3),
        "com2_station": (engine.station2.callsign
                         if getattr(engine, "station2", None) else ""),
        "talk_radio": f"com{getattr(engine, '_radio_talk', 1)}",
        # Where you are going, as a straight line: the map draws it the way
        # it draws everybody else's, and a flight plan's airways are not
        # something this knows.
        "destination": (session.destination.ident
                        if session and session.destination else ""),
        "destination_lat": (session.destination.lat
                            if session and session.destination else None),
        "destination_lon": (session.destination.lon
                            if session and session.destination else None),
        "origin": (session.departure.ident
                   if session and session.departure else ""),
        # The taxi the controller gave, along the simulator's taxiways, while
        # it is being taxied. An invented route has no line to draw.
        "taxi_route": _taxi_route(session, state),
    }


def _taxi_route(session, state) -> list[list[float]]:
    from ...atc.session import Phase

    if session is None or not state.on_ground or session.phase not in (
            Phase.TAXI_OUT, Phase.HOLDING_SHORT, Phase.TAXI_IN):
        return []
    return [[round(lat, 6), round(lon, 6)] for lat, lon in session.taxi_path]


def _runway_shapes(db, ident: str, offsets) -> list[dict[str, Any]]:
    """Every runway at a field, as the two ends the map draws between.

    Only the ones with both ends surveyed. A runway with one published
    coordinate would have to be drawn from a guess about where the other end
    is, and a guessed runway on a map that is otherwise all fact is worse than
    no runway at all.
    """
    shapes = []
    for runway in _open_runways(db, ident):
        low = offsets(runway.le_lat, runway.le_lon)
        high = offsets(runway.he_lat, runway.he_lon)
        shapes.append({
            "le_ident": runway.le_ident,
            "he_ident": runway.he_ident,
            "length_ft": round(runway.length_ft or 0.0),
            "hard": runway.is_hard,
            "le_east_nm": low["east_nm"], "le_north_nm": low["north_nm"],
            "he_east_nm": high["east_nm"], "he_north_nm": high["north_nm"],
        })
    return shapes


def _traffic_strips(engine: Engine) -> list[dict[str, Any]]:
    """The other aeroplanes, as the panel shows them."""
    station = engine.station
    here = station.position if station is not None else ""
    strips = []
    for flight in engine.traffic.positions():
        strips.append({
            "callsign": flight["callsign"],
            "type": flight["type"],
            "operator": flight["operator"],
            "language": flight["language"],
            "phase": flight["phase"],
            "label": PHASE_LABELS.get(flight["phase"], flight["phase"]),
            "arriving": flight["arriving"],
            "runway": flight["runway"],
            "distance_nm": flight["distance_nm"],
            "altitude_ft": flight["altitude_ft"],
            "on_ground": flight["on_ground"],
            # Whether this one is on the frequency the pilot is listening to,
            # so the panel can show who can actually be heard.
            "on_frequency": bool(here) and flight["position"] == here,
            "ifr": flight.get("ifr", True),
            "in_simulator": bool(flight.get("observed")
                                 or engine.simtraffic.has(flight["callsign"])),
            # What the tower last told it, and what it is doing about it.
            "order": _order_view(flight.get("order")),
            "heading": flight.get("heading", 0),
            "vertical_rate_fpm": flight.get("vertical_rate_fpm", 0),
        })
    strips.sort(key=lambda f: (not f["on_frequency"], not f["arriving"],
                               f["distance_nm"]))
    return strips[:12]


def _profile_view(engine: Engine, session) -> dict[str, Any]:
    """The profile and the region, and where an automatic region came from:
    the field of the controller being worked, else the departure."""
    from ...atc.profile import FlightProfile

    profile = (session.profile if session is not None
               else FlightProfile.of(engine.config.flight))
    station = getattr(engine, "station", None)
    departure = getattr(session, "departure", None)
    ident = (getattr(station, "ident", "")
             or getattr(departure, "ident", "")
             or engine.config.flight.departure or "")
    return {"profile": profile.kind,
            "region": profile.region_for(ident),
            "region_pinned": profile.pinned,
            "region_from": "" if profile.pinned else ident}


# The standby station, by position and frequency: asked twice a second by
# the panel in the simulator, and the answer only changes when the standby
# frequency does or the aeroplane has gone a few miles.


def _state_simulator(engine, state) -> str:
    """The simulator an aircraft state came from, falling back to config."""
    sim = getattr(state, "source", "") if state is not None else ""
    if sim in ("", "none", "manual", "replay"):
        sim = getattr(
            getattr(getattr(engine, "config", None), "sim", None),
            "simulator", "") or ""
    return sim


def _finite_float(value, default: float = -1.0) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


_CHECKLIST_API_LOCK = threading.Lock()


def _autonomous_view(engine: Engine) -> dict[str, Any]:
    """One stable shape for the First Officer status, whatever engine answers.

    Older/limited status branches omit keys; the UI and callers still get
    every field with a typed default. Push-back planning fields are only
    meaningful while the pushback phase is active, so stale ones left over
    from an earlier phase are cleared here instead of being reported as the
    current push during climb or descent.
    """
    try:
        raw = engine.autonomous_status()
    except Exception:
        log.debug("autonomous status unavailable", exc_info=True)
        raw = {}
    if not isinstance(raw, dict):
        raw = {}
    helicopter = bool(raw.get("helicopter", False))
    phase = str(raw.get("phase") or "")
    status = {
        "available": bool(raw.get("available", False)),
        "enabled": bool(raw.get("enabled", False)),
        "disabled_reason": str(raw.get("disabled_reason") or ""),
        "helicopter": helicopter,
        "flight_mode": str(
            raw.get("flight_mode")
            or ("rotorcraft" if helicopter else "fixed_wing")),
        "phase": phase,
        "sub": str(raw.get("sub") or ""),
        "pushback_direction": str(raw.get("pushback_direction") or "straight"),
        "pushback_target_heading": _finite_float(
            raw.get("pushback_target_heading"), -1.0),
        "error": str(raw.get("error") or ""),
    }
    if phase != "pushback":
        status["pushback_direction"] = "straight"
        status["pushback_target_heading"] = -1.0
    return status


def _empty_map(engine: Engine, span_nm: float) -> dict[str, Any]:
    """The map answer when the requested window is malformed or empty."""
    return {"span_nm": span_nm, "airports": [], "boundaries": [],
            "traffic": [], "stations": [], "ownship": _ownship(engine),
            "route": _route_view(engine),
            "areas": _areas_view(engine),
            "final": _final_view(engine),
            "live": _live_view(engine)}


def register(app: FastAPI, engine: Engine) -> None:
    """Register flight, map, airspace, mission, trainer, and FO control endpoints."""
    @app.get("/api/airspace")
    def airspace(range_nm: float = 40.0) -> dict:
        """What is around the aircraft, for the map.

        The fields within range, who is on frequency at each, how far their
        coverage reaches -- and the other aeroplanes, which are the same ones
        that are talking on the radio and, when the simulator will have them,
        the same ones that are out of the window. Nothing here is invented for
        the map alone.

        Positions come back as offsets in nautical miles east and north of the
        aircraft, so the page can plot them without doing spherical geometry.
        """
        state = engine.state
        if not state.has_position:
            return {"range_nm": range_nm, "centre": None,
                    "airports": [], "stations": [], "traffic": []}

        db = engine.navdb
        reach = max(5.0, min(float(range_nm), 400.0))
        lat, lon = state.latitude, state.longitude

        def offsets(to_lat: float, to_lon: float) -> dict:
            import math

            from ...navdata.db import bearing_deg, haversine_nm

            distance = haversine_nm(lat, lon, to_lat, to_lon)
            bearing = bearing_deg(lat, lon, to_lat, to_lon)
            return {
                "distance_nm": round(distance, 1),
                "bearing": round(bearing),
                "east_nm": round(distance * math.sin(math.radians(bearing)), 2),
                "north_nm": round(distance * math.cos(math.radians(bearing)), 2),
            }

        home = db.home_airport(lat, lon)
        airports = []
        stations = []
        drawn_runways = 0
        for airport, _distance in db.nearest_airports(lat, lon, limit=40, max_nm=reach):
            where = offsets(airport.lat, airport.lon)
            # Close enough that the runways are worth drawing to scale. The
            # map used to draw the same schematic cross at every field, which
            # said an aerodrome was there and nothing else. Real geometry says
            # which way the traffic is pointing, which is most of what a
            # pilot is looking at the map for.
            runways = []
            if (where["distance_nm"] <= RUNWAY_DETAIL_NM
                    and drawn_runways < RUNWAY_DETAIL_FIELDS):
                runways = _runway_shapes(db, airport.ident, offsets)
                if runways:
                    drawn_runways += 1
            airports.append({
                "ident": airport.ident,
                "name": airport.name,
                "spoken": airport.spoken,
                "towered": airport.is_towered,
                "home": bool(home and home.ident == airport.ident),
                "runways": runways,
                **where,
            })
            channels: set[int] = set()
            for station in db.stations(airport.ident):
                if carrier_khz(station.mhz) in channels:
                    continue                # one mark a channel
                channels.add(carrier_khz(station.mhz))
                span = STATION_RANGE_NM.get(station.position, 40.0)
                stations.append({
                    "ident": station.ident,
                    "position": station.position,
                    "mhz": shown(station.mhz, station.ident),
                    "carrier": round(station.mhz, 3),
                    "callsign": station.callsign,
                    "range_nm": span,
                    "in_range": where["distance_nm"] <= span,
                    # Compared as channels rather than as numbers, or the two
                    # names for one carrier would look like two stations.
                    "tuned": bool(engine.station
                                  and same_channel(engine.station.mhz,
                                                   station.mhz)
                                  and engine.station.ident == station.ident),
                    **where,
                })

        stations.sort(key=lambda s: (s["distance_nm"], s["position"]))

        # The other aeroplanes, in the same offsets as everything else. Only
        # what is within the drawn range, nearest first, so a busy field does
        # not push the map past what it can show.
        traffic = []
        for flight in engine.traffic.positions(parked=True):
            where = offsets(flight["lat"], flight["lon"])
            if where["distance_nm"] > reach:
                continue
            traffic.append({**flight, **where,
                            "label": PHASE_LABELS.get(flight["phase"],
                                                      flight["phase"]),
                            "order": _order_view(flight.get("order")),
                            # An observed aeroplane is in the simulator by
                            # definition: it was read out of it.
                            "in_simulator": bool(
                                flight.get("observed")
                                or engine.simtraffic.has(flight["callsign"]))})
        traffic.sort(key=lambda f: f["distance_nm"])

        return {
            "range_nm": reach,
            "centre": {
                "latitude": round(lat, 4),
                "longitude": round(lon, 4),
                "heading": round(state.heading_true),
                "altitude_ft": round(state.altitude_ft),
                # So the map can draw the same trend vector on you that it
                # draws on everybody else.
                "ground_speed_kt": round(state.ground_speed_kt),
                "vertical_rate_fpm": round(state.vertical_speed_fpm),
                "on_ground": state.on_ground,
                "callsign": (engine.session.aircraft.callsign.written
                             if engine.session else ""),
            },
            "airports": airports,
            "stations": stations[:80],
            "traffic": traffic[:40],
        }

    @app.post("/api/sim_airspace")
    def sim_airspace(payload: dict) -> dict:
        """The boundaries the in-sim panel found, from the simulator itself.

        MSFS keeps its airspace inside the sim, where SimConnect cannot see
        it; the toolbar panel runs the facility boundary search the stock
        avionics use and posts what the sim answers with. ``boundaries``
        are added by facility id, ``remove`` drops ids, ``reset`` clears
        first -- the diffs the search returns, forwarded verbatim.
        """
        from ...navdata import simspace

        body = payload if isinstance(payload, dict) else {}
        if "boundaries" in body and not isinstance(body["boundaries"], list):
            return {"ok": False, "error": "boundaries must be a list"}
        if "remove" in body and not isinstance(body["remove"], list):
            return {"ok": False, "error": "remove must be a list"}
        try:
            return {"ok": True, **simspace.feed_msfs(body)}
        except (TypeError, ValueError, KeyError):
            return {"ok": False, "error": "malformed airspace payload"}

    @app.get("/api/map")
    def geographic_map(
        north: float = 0.0, south: float = 0.0,
        west: float = 0.0, east: float = 0.0,
        span_nm: float = 0.0,
    ) -> dict:
        """What is inside a rectangle of the world, for the geographic map.

        The other map endpoint answers "what is around me", in miles east and
        north of the aeroplane. This one answers "what is inside this
        window", in latitude and longitude -- which is the question a map you
        can pan away from your own aircraft has to be able to ask.

        What comes back depends on how much of the world the window covers,
        and that is the whole design. A view three hundred miles across can
        draw every aerodrome in it; a view three thousand miles across cannot,
        and filling it with forty thousand grey dots would be worse than
        drawing none. So each scale gets what is legible at that scale:
        airspace regions and the major fields when wide, everything down to
        the grass strips and the runway geometry when close.
        """
        import math
        if not (math.isfinite(south) and math.isfinite(north)
                and math.isfinite(west) and math.isfinite(east)
                and math.isfinite(span_nm)) or span_nm < 0:
            return _empty_map(engine, 0.0)
        db = engine.navdb
        south, north = min(south, north), max(south, north)
        if north == south:
            return _empty_map(engine, span_nm)

        # How much of the world is on screen, which is what everything below
        # is decided by.
        span = span_nm or max(1.0, (north - south) * 60.0)
        detail = _detail_for(span)

        airports = []
        for airport in db.airports_in_box(south, north, west, east,
                                          min_rank=detail["min_rank"],
                                          limit=detail["airports"]):
            entry = {
                "ident": airport.ident,
                "name": airport.name,
                "spoken": airport.spoken,
                "iata": airport.iata,
                "municipality": airport.municipality,
                "lat": round(airport.lat, 5),
                "lon": round(airport.lon, 5),
                "rank": airport.size_rank,
                "scheduled": bool(airport.scheduled),
                "towered": airport.is_towered,
                "runways": [],
            }
            airports.append(entry)

        # Runway geometry, for the few fields close enough that it would be
        # visible. Drawn in real coordinates, so an aeroplane on final is
        # lined up with the strip rather than merely near the airport.
        if detail["runways"]:
            for entry in airports[:detail["runway_fields"]]:
                entry["runways"] = _runway_lines(db, entry["ident"])

        boundaries = []
        if detail["boundaries"]:
            for found in db.boundaries_in_box(south, north, west, east,
                                              limit=detail["boundaries"]):
                boundaries.append({
                    "id": found["id"],
                    "name": found["name"],
                    "oceanic": found["oceanic"],
                    "lat": round(found["lat"], 3),
                    "lon": round(found["lon"], 3),
                    # Thinned to what is drawable at this scale. A region
                    # outline surveyed to a tenth of a mile is the same three
                    # pixels on a map of a continent.
                    "rings": [_thin(ring, detail["thin"])
                              for ring in found["rings"]],
                })

        # Every aeroplane, not only the ones inside the window.
        #
        # These are the aircraft on your frequency: the injector only ever
        # creates them around you, so the whole set is small and it is the
        # answer to "who am I sharing this airspace with". Filtering them by
        # the map window would empty the traffic list the moment you panned
        # away to look at where you were going, which is exactly when you
        # would want to keep an eye on it. The map does its own filtering
        # when it draws.
        traffic = [
            {**flight, "in_view": _inside(flight["lat"], flight["lon"], south,
                                          north, west, east)}
            for flight in _traffic_view(engine)]

        # Who is on frequency at the fields in view, but only where the fields
        # themselves are drawn individually. At a continental scale a station
        # mark is a dot on a dot.
        stations = []
        if detail["stations"]:
            tuned = engine.station
            for entry in airports[:detail["station_fields"]]:
                channels: set[int] = set()
                for station in db.stations(entry["ident"]):
                    if carrier_khz(station.mhz) in channels:
                        continue            # one mark a channel
                    channels.add(carrier_khz(station.mhz))
                    stations.append({
                        "ident": station.ident,
                        "position": station.position,
                        "mhz": shown(station.mhz, station.ident),
                        "carrier": round(station.mhz, 3),
                        "callsign": station.callsign,
                        "range_nm": STATION_RANGE_NM.get(station.position, 40.0),
                        "lat": entry["lat"], "lon": entry["lon"],
                        "tuned": bool(tuned
                                      and same_channel(tuned.mhz, station.mhz)
                                      and tuned.ident == station.ident),
                    })

        return {
            "span_nm": round(span, 1),
            "detail": detail["name"],
            "airports": airports,
            "boundaries": boundaries,
            "stations": stations[:200],
            "traffic": traffic[:200],
            "ownship": _ownship(engine),
            # Who can hear you, which is a question about the aeroplane and
            # not about the window. It has to come back whatever the map is
            # looking at: panning away to see where you are going must not
            # empty the list of the people you are talking to.
            "nearby": _within_reach(engine),
            "route": _route_view(engine),
            "areas": _areas_view(engine),
            "final": _final_view(engine),
            "live": _live_view(engine),
        }

    @app.get("/api/live")
    def live() -> dict:
        """The aeroplanes and you, and nothing else, for the 3D map.

        Asked for every second while the 3D view is open, so it carries only
        what moves. The airport under them is ``/api/scene``, asked once.
        """
        return {"traffic": _traffic_view(engine)[:200],
                "ownship": _ownship(engine)}

    @app.get("/api/scene")
    def scene(lat: float = 0.0, lon: float = 0.0) -> dict:
        """The airport nearest a point, in three dimensions' worth of detail.

        Its runways, at their surveyed ends and published width; and, where
        the simulator has said, every stand and every taxiway segment -- the
        same network the traffic is driven along. The buildings are not in
        any of it: the panel raises them behind the stands, where terminals
        are, and says nothing about them it does not know.
        """
        db = engine.navdb
        airport = db.home_airport(lat, lon) or db.nearest_airport(
            lat, lon, max_nm=15.0, min_rank=2)
        if airport is None:
            return {"ident": ""}
        runways = []
        for runway in _open_runways(db, airport.ident):
            runways.append({
                "le_ident": runway.le_ident, "he_ident": runway.he_ident,
                "le_lat": runway.le_lat, "le_lon": runway.le_lon,
                "he_lat": runway.he_lat, "he_lon": runway.he_lon,
                "width_m": round(max(float(runway.width_ft or 0.0), 75.0)
                                 * 0.3048, 1),
                "hard": runway.is_hard,
            })
        layout = engine.ground_layout(airport.ident)
        ground = None
        if layout is not None:
            ground = {"taxiways": [], "stands": []}
            seen = set()
            for a, edges in layout.edges.items():
                for b, _length, is_runway, name in edges:
                    if (b, a) in seen or is_runway:
                        continue
                    seen.add((a, b))
                    la = layout.to_latlon(*layout.xy[a])
                    lb = layout.to_latlon(*layout.xy[b])
                    ground["taxiways"].append([
                        round(la[0], 7), round(la[1], 7),
                        round(lb[0], 7), round(lb[1], 7),
                        1 if (a[0] == "k" or b[0] == "k") else 0, name])
            from ...atc.ground import _RAMPS

            for stand in layout.stands:
                # Aeroplane stands only. Vehicle parking and fuel pads are in
                # the same list, and a terminal raised behind a fuel pad was
                # a building standing on a taxiway.
                if not stand.gate and stand.kind not in _RAMPS:
                    continue
                slat, slon = layout.to_latlon(stand.x, stand.z)
                ground["stands"].append({
                    "lat": round(slat, 7), "lon": round(slon, 7),
                    "heading": round(stand.heading, 1),
                    "radius": stand.radius, "gate": stand.gate,
                    "number": stand.number})
        return {
            "ident": airport.ident, "name": airport.name,
            "lat": airport.lat, "lon": airport.lon,
            "elevation_ft": airport.elev_ft or 0.0,
            "runways": runways, "ground": ground,
        }


    def _ensure_checklists_loaded() -> None:
        state = getattr(engine, "state", None)
        session = getattr(engine, "session", None)
        crew = getattr(engine, "crew", None)
        if crew is None:
            return
        runner = getattr(crew, "checklists", None)
        if session is not None and hasattr(crew, "ensure_book"):
            crew.ensure_book(state, session)
            return
        if runner is None or state is None:
            return
        from ...atc import aircraft_class as ac_mod
        from ...atc import checklist_files
        raw_code = getattr(state, "type_code", "") or ""
        title = getattr(state, "title", "") or ""
        code = ac_mod.canonical_type(raw_code or (
            getattr(getattr(getattr(engine, "config", None), "flight", None),
                    "aircraft_type", "") or ""
        ))
        simulator = _state_simulator(engine, state)
        cls = (ac_mod.of_state(state) if raw_code or title
               else ac_mod.classify(code, title=title))
        if not cls.checklists:
            return
        book = getattr(runner, "book", None)
        last_key = getattr(runner, "_api_book_key", None)
        want_key = (cls.name, code, title, simulator)
        stale = (book is None
                 or getattr(book, "type_code", "") != code
                 or getattr(book, "aircraft_class", "") != cls.name
                 or last_key != want_key)
        if stale:
            book = checklist_files.load(
                cls.name, code, title=title, simulator=simulator)
            runner.use(book, rules="vfr")
            runner._api_book_key = want_key

    def _checklist_view() -> dict:
        state = getattr(engine, "state", None)
        crew = getattr(engine, "crew", None)
        runner = getattr(crew, "checklists", None)
        if crew is None or runner is None:
            return {"checklists": [], "active": None, "done": []}
        snap = runner.snapshot(state)
        if not isinstance(snap, dict):
            snap = {"checklists": [], "active": None, "done": []}
        sim = _state_simulator(engine, state)
        book = getattr(runner, "book", None)
        snap.setdefault(
            "problems", list(getattr(book, "problems", ()) or ()))
        snap.update({
            "aircraft_class": snap.get("book_class") or (
                getattr(crew._class, "name", "") if getattr(crew, "_class", None) else ""
            ),
            "type_code": getattr(state, "type_code", "") if state is not None else "",
            "title": getattr(state, "title", "") if state is not None else "",
            "simulator": sim,
            "autonomous_flight": bool(getattr(getattr(getattr(engine, "config", None), "immersion", None), "autonomous_flight", False)),
        })
        return snap

    def _checklist_read() -> dict:
        """Refresh the aircraft's book and serialize it on one worker thread."""
        try:
            with _CHECKLIST_API_LOCK:
                _ensure_checklists_loaded()
                return _checklist_view()
        except Exception:
            log.warning("checklist state unavailable", exc_info=True)
            return {"checklists": [], "active": None, "done": [],
                    "error": "checklist state unavailable"}

    @app.get("/api/checklists")
    async def get_checklists() -> dict:
        """Return loaded checklist book, active checklist run, and live check verification."""
        return await asyncio.to_thread(_checklist_read)

    @app.post("/api/checklist")
    async def checklist(payload: dict) -> dict:
        """Start a named checklist with the first officer."""
        raw_name = (payload or {}).get("name")
        if raw_name is None:
            return {"ok": False, "error": "name is required"}
        if not isinstance(raw_name, str):
            return {"ok": False, "error": "name must be a string"}
        name = raw_name.strip()
        if not name:
            return {"ok": False, "error": "name is required"}

        def _start_and_tick() -> dict:
            with _CHECKLIST_API_LOCK:
                _ensure_checklists_loaded()
                crew = getattr(engine, "crew", None)
                runner = getattr(crew, "checklists", None)
                if crew is None or runner is None:
                    return {"ok": False, "error": "checklists unavailable"}
                titles = crew.checklist_titles()
                if not isinstance(titles, dict):
                    titles = {}
                if name not in titles:
                    return {"ok": False,
                            "error": f"no checklist called {name!r}"}
                runner.start(name, manual=True)
                runner.tick(engine.state, session=getattr(engine, "session", None))
                return {"ok": True, "checklist": name, "state": _checklist_view()}

        try:
            return await asyncio.to_thread(_start_and_tick)
        except Exception as exc:
            from ...security.redact import redact
            safe = redact(str(exc))
            log.warning("checklist start failed: %s", safe, exc_info=True)
            return {"ok": False, "error": safe}

    @app.post("/api/checklist/action")
    async def checklist_action(payload: dict) -> dict:
        """Control an active checklist run (confirm, skip, stop, reset)."""
        raw_action = (payload or {}).get("action")
        if raw_action is not None and not isinstance(raw_action, str):
            return {"ok": False, "error": "action must be a string"}
        action = (raw_action or "").strip().lower()
        runner = getattr(getattr(engine, "crew", None), "checklists", None)
        if runner is None:
            return {"ok": False, "error": "checklists unavailable"}
        if action not in ("confirm", "skip", "stop", "reset"):
            return {"ok": False, "error": f"unknown action {action!r}"}

        def _do() -> tuple[bool, dict]:
            with _CHECKLIST_API_LOCK:
                ok = False
                if action == "confirm":
                    ok = runner.confirm()
                elif action == "skip":
                    ok = runner.skip()
                elif action == "stop":
                    ok = runner.cancel()
                elif action == "reset":
                    runner.reset()
                    ok = True
                runner.tick(engine.state, session=getattr(engine, "session", None))
                return ok, _checklist_view()

        try:
            ok, snap = await asyncio.to_thread(_do)
        except Exception as exc:
            from ...security.redact import redact
            safe = redact(str(exc))
            log.warning("checklist action failed: %s", safe, exc_info=True)
            return {"ok": False, "action": action, "error": safe,
                    "state": await asyncio.to_thread(_checklist_read)}
        return {"ok": ok, "action": action, "state": snap}


    @app.post("/api/mission")
    def mission(payload: dict) -> dict:
        """Start, stop, or plan the next leg of a continuous mission."""
        from ...atc.continuous import MissionRequest

        body = payload or {}
        action = str(body.get("action") or "start").lower()
        if action == "stop":
            engine.continuous.stop()
            return {"ok": True, "running": False}
        if action == "start":
            try:
                # Zero in both bounds is the automatic aircraft-performance
                # band. A custom maximum without a custom minimum keeps the
                # mission builder's ordinary 30 NM floor.
                min_missing = body.get("min_nm") is None
                max_missing = body.get("max_nm") is None
                min_nm = float(0 if min_missing else body["min_nm"])
                max_nm = float(0 if max_missing else body["max_nm"])
                if min_missing and not max_missing:
                    min_nm = 30.0
                service_minutes = int(
                    30 if body.get("service_minutes") is None
                    else body["service_minutes"])
                reserve_factor = float(
                    1.2 if body.get("reserve_factor") is None
                    else body["reserve_factor"])
            except (TypeError, ValueError):
                return {"ok": False, "error": "invalid mission parameter"}
            import math
            if not (math.isfinite(min_nm) and math.isfinite(max_nm)
                    and math.isfinite(reserve_factor)):
                return {"ok": False, "error": "invalid mission parameter"}
            request = MissionRequest(
                min_nm=min_nm,
                max_nm=max_nm,
                service_minutes=service_minutes,
                reserve_factor=reserve_factor,
                flight_rules=str(body.get("flight_rules") or "ifr"))
            errors = engine.continuous.start(request)
            if errors:
                return {"ok": False, "errors": errors}
            return {"ok": True, "running": True}
        if action == "next":
            state = engine.state
            session = getattr(engine, "session", None)
            airport = getattr(session, "destination", None) or \
                getattr(session, "departure", None)
            callsign = ""
            type_code = ""
            aircraft = getattr(session, "aircraft", None) if session else None
            if aircraft is not None:
                cs = getattr(aircraft, "callsign", None)
                callsign = getattr(cs, "written", "") or str(cs or "")
                type_code = getattr(aircraft, "type_code", "") or ""
            leg = engine.continuous.plan_next_leg(
                state.latitude, state.longitude,
                getattr(airport, "ident", "") or "", callsign,
                aircraft_type=getattr(state, "type_code", "") or type_code,
                floats=bool(getattr(state, "on_floats", False)))
            if leg is None:
                return {"ok": False}
            return {"ok": True, "leg": {
                "number": leg.number, "departure": leg.departure,
                "destination": leg.destination, "distance_nm": leg.distance_nm,
                "callsign": leg.callsign}}
        return {"ok": False, "error": f"unknown action {action!r}"}

    @app.get("/api/mission")
    def mission_state() -> dict:
        return {"running": engine.continuous.running,
                "last_route": engine.continuous.last_route,
                "legs": [{"number": l.number, "departure": l.departure,
                          "destination": l.destination,
                          "distance_nm": l.distance_nm}
                         for l in engine.continuous.legs]}

    @app.get("/api/trainer")
    def trainer() -> dict:
        t = getattr(engine, "trainer", None)
        return {"keyterms": t.keyterms if t else [],
                "corrections": t.corrections if t else {}}

    @app.post("/api/trainer")
    def trainer_update(payload: dict) -> dict:
        t = getattr(engine, "trainer", None)
        if t is None:
            return {"ok": False}
        body = payload or {}
        for term in body.get("add_keyterms") or []:
            t.add_keyterm(term)
        for term in body.get("remove_keyterms") or []:
            t.remove_keyterm(term)
        for heard, meant in (body.get("corrections") or {}).items():
            t.correct(heard, meant)
        return {"ok": True, "keyterms": t.keyterms,
                "corrections": t.corrections}


    @app.post("/api/traffic/spawn")
    def spawn_traffic() -> dict:
        """Line an AI departure up on the runway in use."""
        ok, callsign, why = engine.spawn_on_runway()
        return {"ok": ok, "callsign": callsign, "error": why}

    @app.post("/api/debug/board_nearest")
    def debug_board_nearest() -> dict:
        """Testing (traffic.debug.triggers): board the nearest parked one."""
        ok, callsign, why = engine.debug_board_nearest()
        return {"ok": ok, "callsign": callsign, "error": why}

    @app.post("/api/debug/arrival_nearest")
    def debug_arrival_nearest() -> dict:
        """Testing (traffic.debug.triggers): an arrival to the nearest stand."""
        ok, callsign, why = engine.debug_arrival_nearest()
        return {"ok": ok, "callsign": callsign, "error": why}

    @app.post("/api/simbrief")
    async def simbrief(payload: dict) -> dict:
        """Fill the flight in from the latest SimBrief plan."""
        from ...integrations.simbrief import SimBriefError

        raw_user = payload.get("username")
        if raw_user is not None and not isinstance(raw_user, str):
            return {"ok": False, "error": "invalid username"}
        user = (raw_user or "").strip()
        try:
            described = await asyncio.to_thread(engine.load_flight_plan, user)
        except SimBriefError as why:
            return {"ok": False, "error": str(why)}
        except Exception as exc:                    # pragma: no cover
            return {"ok": False, "error": str(exc)}
        if user:
            engine.config.simbrief.username = user
        return {"ok": True, "plan": described,
                "flight": _plan_view(engine.plan),
                "settings": _settings_view(engine)}

    @app.post("/api/route_file")
    async def route_file(payload: dict) -> dict:
        """A simulator flight plan, its text sent by the panel's button: the
        window has no path to give, only what the pilot picked."""
        from ...engine import NotAFlightPlan

        raw_text = payload.get("text")
        if raw_text is not None and not isinstance(raw_text, str):
            return {"ok": False, "error": "invalid route text"}
        text = raw_text or ""
        try:
            described = await asyncio.to_thread(engine.load_route_text, text)
        except NotAFlightPlan:
            return {"ok": False, "not_a_plan": True}
        except Exception as exc:                    # pragma: no cover
            return {"ok": False, "error": str(exc)}
        return {"ok": True, "plan": described,
                "settings": _settings_view(engine)}


    @app.get("/api/flightplan")
    def flightplan() -> dict:
        """The filed route as editable text for the flight dialog."""
        from ...atc.route import editable_string

        route = engine.route
        return {"ok": True,
                "route": editable_string(route),
                "described": route.described() if route else "",
                "notes": list(route.notes) if route else []}

    @app.post("/api/autonomous")
    def autonomous(payload: dict) -> dict:
        """Engage or stop the First Officer, live.

        The button's on/off is not the settings screen's ``autonomous
        flight`` default: that one says what happens at startup, this one
        says what happens now. They do stay in step, so what the button
        did last is what the switch shows.
        """
        body = payload or {}
        raw_enabled = body.get("enabled", False)
        if isinstance(raw_enabled, bool):
            enabled = raw_enabled
        elif isinstance(raw_enabled, int) and raw_enabled in (0, 1):
            enabled = bool(raw_enabled)
        else:
            return {"ok": False, "error": "enabled must be true or false",
                    "autonomous": _autonomous_view(engine)}
        try:
            if enabled:
                ok, why = engine.engage_autonomous()
            else:
                ok, why = engine.disengage_autonomous()
        except Exception as exc:
            log.warning("autonomous toggle failed: %s", exc, exc_info=True)
            ok, why = False, str(exc)
        return {"ok": ok, "error": "" if ok else why,
                "autonomous": _autonomous_view(engine)}

    @app.post("/api/flight")
    async def flight(payload: dict) -> dict:
        """Set the details the simulator cannot supply.

        ``route`` is optional so older panel and harness callers keep their
        endpoint-only behaviour. When it is present -- even blank -- it is
        the flight plan between the two airports; blank files the direct
        route rather than leaving an older plan in place.
        """
        pending_flight: dict[str, Any] = {}
        for key in ("callsign", "aircraft_type", "departure", "destination"):
            if key in payload and payload[key] is not None:
                pending_flight[key] = str(payload[key]).strip()
        if "cruise_altitude_ft" in payload:
            raw_alt = payload["cruise_altitude_ft"]
            try:
                if raw_alt is None or raw_alt == "":
                    alt_val = 0
                elif isinstance(raw_alt, bool):
                    raise ValueError
                elif isinstance(raw_alt, float):
                    if not raw_alt.is_integer():
                        raise ValueError
                    alt_val = int(raw_alt)
                elif isinstance(raw_alt, int):
                    alt_val = raw_alt
                else:
                    alt_val = int(str(raw_alt).strip())
            except (TypeError, ValueError):
                return {"ok": False,
                        "error": "cruise altitude must be a whole number of feet"}
            if not 0 <= alt_val <= 60000:
                return {"ok": False,
                        "error": "cruise altitude must be between 0 and 60000 feet"}
            pending_flight["cruise_altitude_ft"] = alt_val
        if "ifr" in payload:
            pending_flight["ifr"] = bool(payload["ifr"])
        def _commit_flight() -> tuple[bool, str, list[str], str]:
            with _CHECKLIST_API_LOCK:
                plan = ""
                notes: list[str] = []
                route_loaded = False
                if "route" in payload:
                    dep = pending_flight.get("departure", engine.config.flight.departure)
                    dest = pending_flight.get("destination", engine.config.flight.destination)
                    cruise = pending_flight.get(
                        "cruise_altitude_ft", engine.config.flight.cruise_altitude_ft)
                    prev_flight = {
                        k: getattr(engine.config.flight, k)
                        for k in ("callsign", "aircraft_type", "ifr")
                        if k in pending_flight
                    }
                    for k in prev_flight:
                        setattr(engine.config.flight, k, pending_flight[k])
                    try:
                        plan = engine.load_route_string(
                            str(payload.get("route") or ""),
                            dep, dest, cruise,
                        )
                        notes = list(getattr(engine.route, "notes", ()) or ())
                        route_loaded = True
                    except Exception as exc:
                        for k, v in prev_flight.items():
                            setattr(engine.config.flight, k, v)
                        from ...security.redact import redact
                        return False, plan, notes, redact(str(exc))
                if not route_loaded or getattr(engine, "session", None) is None:
                    for key, value in pending_flight.items():
                        setattr(engine.config.flight, key, value)
                    engine.begin_session()
                return True, plan, notes, ""

        ok, plan, notes, error = await asyncio.to_thread(_commit_flight)
        if not ok:
            return {"ok": False, "error": error}
        from .state import snapshot
        return {"ok": True, "state": await asyncio.to_thread(snapshot, engine),
                "plan": plan, "notes": notes}

