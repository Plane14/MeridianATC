"""Chained First Officer flights, driven end-to-end with no simulator.

TEST-ONLY driver derived from tools/drive_full_fo.py: same real Engine
+ scripted Plant, but with chained flights enabled and one planned
second leg EBBR -> EBCI. Leg one flies ELLX -> EBBR; on the stand the
FO turns the aeroplane around and flies the chained leg itself, then
runs out of plans and shuts down.

The descent lines print dist / 3-degree path / vs so the continuous
descent is visible in the transcript.
"""
import argparse
import logging
import math
import sys
import tempfile
import time
from pathlib import Path

logging.basicConfig(level=logging.INFO,
                    format="LOG %(name)s: %(message)s")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from flight_plant import Plant  # noqa: E402

from meridianatc.atc import adaptation as _adaptation  # noqa: E402
from meridianatc.atc import approach_flight, auto_nav  # noqa: E402
from meridianatc.atc.autonomous._shared import AutonomousPhase  # noqa: E402
from meridianatc.config import Config  # noqa: E402
from meridianatc.engine import Engine  # noqa: E402
from meridianatc.navdata.build import haversine_nm  # noqa: E402
from meridianatc.navdata.db import NavDB  # noqa: E402

_ADAPTATION_TMP = tempfile.TemporaryDirectory(prefix="meridianatc-chain-")
_adaptation._store_path = lambda: (
    Path(_ADAPTATION_TMP.name) / "control_adaptations.json")

LOG = []


def note(*a):
    line = " ".join(str(x) for x in a)
    LOG.append(line)
    print(line, flush=True)


def sink(event):
    if event.kind in ("atc", "pilot", "info", "callout", "cue", "line",
                      "checklist", "notice", "error"):
        note(f"  [{event.kind}] {event.text}")


class SimAdapter:
    """The transport boundary: answers _send/_send-like calls by moving
    the plant, and passes radio calls to the ManualSource so the tuned
    frequency and squawk read true on the next state refresh."""

    connected = True

    def __init__(self, plant, source):
        self.p = plant
        self._source = source
        self.writes = []

    def _send(self, name, value):
        p = self.p
        n = name.decode() if isinstance(name, bytes) else str(name)
        self.writes.append((n, value))
        v = float(value)
        if n in ("AP_MASTER_ON", "AUTOPILOT_ON"):
            p.ap = True
        elif n in ("AP_MASTER_OFF", "AUTOPILOT_OFF"):
            p.ap = False
        elif n == "AP_HDG_VAR_SET":
            p.hdg_bug = v
        elif n == "AP_HEADING_BUG_SET_EX1":
            p.hdg_bug = v * 360.0 / 16384.0
        elif n == "HEADING_BUG_SET":
            p.hdg_bug = v
        elif n == "AP_ALT_VAR_SET_ENGLISH":
            p.alt_bug = v
        elif n == "AP_VS_VAR_SET_ENGLISH":
            p.vs_bug = v
        elif n == "AP_VS_ON":
            p.vs_mode = True
        elif n == "AP_VS_OFF":
            p.vs_mode = False
        elif n == "AP_SPD_VAR_SET":
            p.spd_bug = v
        elif n == "AP_SPD_VAR_SET_EX1":
            p.spd_bug = v / 100.0
        elif n == "ELEVATOR_SET":
            p.elev_cmd = v / 16384.0
        elif n == "AILERON_SET":
            p.aileron_cmd = v / 16384.0
        elif n == "AXIS_RUDDER_SET":
            p.rudder_cmd = v / 16384.0
        elif n in ("STEERING_SET", "AXIS_STEERING_SET"):
            p.steer_cmd = v / 16384.0
        elif n == "THROTTLE_SET":
            p.lever = max(0.0, v / 16383.0)
        elif n.startswith("AXIS_THROTTLE"):
            p.lever = max(0.0, (v + 16383.0) / 32766.0)
        elif n == "THROTTLE_FULL":
            p.lever = 1.0
        elif n in ("AXIS_LEFT_BRAKE_SET", "AXIS_RIGHT_BRAKE_SET"):
            p.brake = max(p.brake, (v + 16383.0) / 32766.0)
        elif n == "BRAKES":
            p.brake = 1.0
        elif n == "PARKING_BRAKE_SET":
            p.parking = v >= 0.5
        elif n == "FLAPS_SET":
            p.flaps = int(round(v / 16383.0 * 3.0))
            note(f"  [ctrl] flaps {v / 16383.0:.2f} -> detent {p.flaps}")
        elif n == "AXIS_FLAPS_SET":
            p.flaps = int(round((v + 16383.0) / 32766.0 * 3.0))
            note(f"  [ctrl] flaps {(v + 16383.0) / 32766.0:.2f} -> detent {p.flaps}")
        elif n in ("GEAR_DOWN",):
            p.gear = True
        elif n in ("GEAR_UP",):
            p.gear = False
        elif n == "GEAR_SET":
            p.gear = v >= 0.5
        elif n == "TOGGLE_PUSHBACK":
            p.pushing = True
        elif n == "THROTTLE_REVERSE_THRUST_TOGGLE":
            p.reverse = not getattr(p, "reverse", False)
        elif n == "ENGINE_AUTO_SHUTDOWN":
            p.engines_running = False
        elif n == "ENGINE_AUTO_START":
            p.engines_running = True
        return True

    def set_variable(self, name, value, *a, **k):
        self.writes.append(("var:" + str(name), value))
        try:
            v = float(value)
            if "THROTTLE LEVER" in str(name):
                self.p.lever = max(0.0, min(1.0, v))
            elif str(name) == "FLAPS HANDLE INDEX":
                self.p.flaps = int(round(v))
                note(f"  [ctrl] flap handle index {self.p.flaps}")
        except (TypeError, ValueError):
            pass
        return True

    def set_com(self, mhz, radio=1, standby=False):
        return self._source.set_com(mhz, radio=radio, standby=standby)

    def swap_com(self, radio=1):
        return self._source.swap_com(radio)

    def set_squawk(self, code):
        return self._source.set_squawk(code)

    def set_nav(self, mhz, radio=1):
        return self._source.set_nav(mhz, radio=radio)

    def set_fuel(self, gallons):
        return True

    def pushback(self):
        self.p.pushing = True
        return True

    def load_fms_plan(self, plan):
        self.writes.append(("fms", str(plan)[:60]))
        return True

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        def _log(*a, **k):
            self.writes.append(("call:" + name, (a, k)))
            return True
        return _log


def sync_state(source, p, engines: int = 2):
    st = p.state()
    source.update(
        latitude=st.latitude, longitude=st.longitude,
        altitude_ft=st.altitude_ft, indicated_altitude_ft=st.altitude_ft,
        altitude_agl_ft=st.altitude_agl_ft,
        heading_true=st.heading_true, heading_magnetic=st.heading_magnetic,
        track_true=st.track_true, ground_speed_kt=st.ground_speed_kt,
        indicated_airspeed_kt=st.indicated_airspeed_kt,
        true_airspeed_kt=st.true_airspeed_kt,
        vertical_speed_fpm=st.vertical_speed_fpm,
        on_ground=st.on_ground, gear_down=st.gear_down,
        flaps_index=st.flaps_index, autopilot=st.autopilot,
        parking_brake=p.parking,
        engines_running=p.engines_running, engine_count=engines,
        # Tanks read full so the turnaround's fuel check covers the leg.
        fuel_total_gal=6400.0, fuel_capacity_gal=6400.0,
    )


def dt_for(phase):
    if phase in (AutonomousPhase.APPROACH, AutonomousPhase.LANDING,
                 AutonomousPhase.LINE_UP, AutonomousPhase.TAKEOFF):
        return 0.35
    if phase in (AutonomousPhase.TAXI_OUT, AutonomousPhase.TAXI_IN,
                 AutonomousPhase.HOLDING_SHORT, AutonomousPhase.PUSHBACK):
        return 0.6
    return 1.5


def parse_legs(text: str) -> list[dict]:
    """origin:destination:cruise-ft[:ifr|vfr], comma-separated."""
    legs = []
    for raw in (text or "").split(","):
        parts = [piece.strip() for piece in raw.split(":") if piece.strip()]
        if len(parts) < 2:
            raise ValueError(f"bad leg {raw!r}; want ORIGIN:DEST[:CRUISE][:ifr|vfr]")
        rules = parts[3].lower() if len(parts) > 3 else "ifr"
        legs.append({
            "origin": parts[0].upper(), "destination": parts[1].upper(),
            "cruise_altitude_ft": float(parts[2]) if len(parts) > 2 else 6000.0,
            "ifr": rules not in ("vfr", "0", "false"),
        })
    if not legs:
        raise ValueError("at least one leg is required")
    return legs


TYPE_POWER_SCALE = {
    # The point-mass plant's unity thrust is a light transport's. A
    # four-engine SST rotates at jet speed and still has the energy to
    # climb away; without the scale it ballooned off the runway and
    # settled back onto it at full power.
    "B2707": 1.8,
}


# Stall/rotation and approach figures good enough for the scripted plant;
# the ATC code still uses its own type table. Fuel is only a fixture so the
# turnaround check has enough for the leg.
TYPE_FIXTURES = {
    "C152": (42.0, 60.0, 300.0), "C172": (48.0, 65.0, 400.0),
    "PA28": (50.0, 66.0, 400.0), "SR22": (60.0, 80.0, 700.0),
    "TBM9": (75.0, 85.0, 1200.0), "PC12": (75.0, 90.0, 1500.0),
    "C25C": (90.0, 110.0, 2500.0), "C700": (100.0, 125.0, 3500.0),
    "A320": (115.0, 145.0, 6400.0), "B738": (115.0, 145.0, 6400.0),
    "B2707": (150.0, 165.0, 30000.0),
    "V22": (50.0, 70.0, 2000.0), "HAR": (90.0, 135.0, 2500.0),
}


def fixture_for(type_code: str) -> tuple[float, float, float]:
    return TYPE_FIXTURES.get((type_code or "").upper(),
                             TYPE_FIXTURES["A320"])


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--legs", default="ELLX:EBBR:9000:ifr,EBBR:EBCI:6000:vfr",
        help="comma-separated ORIGIN:DEST[:CRUISE_FT][:ifr|vfr] legs")
    parser.add_argument("--callsign", default="BEL8KA")
    parser.add_argument("--aircraft-type", default="A320")
    parser.add_argument("--timeout", type=float, default=3600.0)
    parser.add_argument("--label", default="")
    parser.add_argument("--start-offset-nm", type=float, default=0.5,
                        help="place the no-sim stand this far northeast of the airport reference")
    parser.add_argument("--live-traffic", action="store_true",
                        help="keep online/simulator-observed traffic enabled")
    parser.add_argument("--speed-restriction", type=float, default=0.0,
                        help="assign this speed (kt) when each approach phase "
                             "begins, reproducing an ATC speed restriction")
    return parser.parse_args()


def main():
    args = arguments()
    legs = parse_legs(args.legs)
    first = legs[0]
    type_code = args.aircraft_type.upper()
    stall_kt, vref_kt, fuel_gal = fixture_for(type_code)

    config = Config.load(str(ROOT / "config.test.yaml"))
    # the scripted plant answers explicit bug writes (hdg/vs/alt/spd),
    # not managed AP modes like NAV/FLCH it cannot emulate.
    config.immersion.autonomous_ap_mode = "direct"
    config.immersion.autonomous_chained_flights = True
    config.immersion.autonomous_chain_delay_s = 30.0
    if not args.live_traffic:
        # A no-sim run has no simulator objects, and online ADS-B weather/
        # traffic makes a deterministic audit depend on whoever happens to
        # be overhead. The radio path under test is MeridianATC's own.
        config.traffic.from_simulator = False
        config.traffic.in_simulator = False
        config.traffic.live.enabled = False
    config.flight.callsign = args.callsign
    config.flight.aircraft_type = type_code
    config.flight.departure = first["origin"]
    config.flight.destination = first["destination"]
    config.flight.cruise_altitude_ft = first["cruise_altitude_ft"]
    config.flight.ifr = first["ifr"]
    config.flight.profile = ("airliner" if type_code in ("A320", "B738", "B2707")
                             else "general_aviation")
    navdb = NavDB()
    engine = Engine(config, navdb, sink)
    engine.warm()
    engine.start(connect_sim=False)
    time.sleep(1.5)

    # No-sim has no simulator ground service, but the validation install's
    # apt.dat is on disk. Preload the fields in the scenario so complex
    # airports exercise the same taxi routing the live X-Plane path uses
    # instead of the runway-centroid fallback.
    ground_layouts = {}
    try:
        from meridianatc.integrations.xpground import XPlaneGround
        ground = XPlaneGround()
        for leg in legs:
            for ident in (leg["origin"], leg["destination"]):
                if ident in engine._ground_ready:
                    continue
                layout = ground.layout(ident)
                if layout is not None:
                    engine._ground_ready[ident] = layout
                    ground_layouts[ident] = layout
                    note(f"ground layout {ident}: {len(layout.stands)} stands, "
                         f"{len(layout.xy)} taxi nodes")
    except Exception as exc:
        note(f"ground layouts unavailable: {exc}")

    airport = navdb.airport(first["origin"])
    if airport is None:
        note(f"unknown departure {first['origin']}")
        return 2
    start_lat = float(getattr(airport, "lat", 0.0) or 0.0)
    start_lon = float(getattr(airport, "lon", 0.0) or 0.0)
    start_elev = float(getattr(airport, "elev_ft", 0.0) or 0.0)
    start_heading = 0.0
    start_layout = ground_layouts.get(first["origin"])
    if start_layout is not None and start_layout.stands:
        # The airport reference point is often grass or a runway at a large
        # field. A validation departure starts where the live simulator
        # would put it: on a stand connected to the taxi graph.
        stand = start_layout.stands[0]
        start_lat, start_lon = start_layout.to_latlon(stand.x, stand.z)
        start_heading = stand.heading
        note(f"start stand {stand.number or stand.index}: "
             f"{start_lat:.5f},{start_lon:.5f} heading {start_heading:.0f}")
    elif args.start_offset_nm:
        from meridianatc.navdata.build import project
        start_lat, start_lon = project(start_lat, start_lon, 45.0,
                                       args.start_offset_nm)
    p = Plant(start_lat, start_lon, start_elev, start_heading, 0.0,
              field_elev_ft=start_elev, stall_kt=stall_kt, autothrottle=True)
    p.vref = vref_kt
    p.power_scale = TYPE_POWER_SCALE.get(type_code, 1.0)
    p.on_ground = True
    p.type_code = type_code
    p.pushing = False
    p.parking = True
    p.aileron_cmd = 0.0
    p.engines_running = True

    engine_count = 1 if type_code in ("C152", "C172", "PA28", "SR22",
                                      "TBM9", "PC12", "HAR") else 2
    engine.source.update(source="simconnect", engines_running=True,
                         engine_count=engine_count, type_code=type_code)
    sync_state(engine.source, p, engines=engine_count)
    engine.refresh_state()
    engine.begin_session()

    fo = engine.autonomous_flight
    # the live ADS-B feed put a real aircraft on the departure runway,
    # and the FO correctly held for it. for the scripted arc emulate a
    # quiet airport: nobody in the surface picture to yield to.
    fo._surface_contacts = lambda: []
    # the tower keeps its own picture: live ADS-B arrivals at ELLX hold
    # our departure for the gaps between them, and a quiet circuit is
    # what the scripted arc wants to fly.
    engine.brain.contacts = lambda: []
    adapter = SimAdapter(p, engine.source)
    fo.sim = adapter

    ok, msg = engine.engage_autonomous()
    note("engage:", ok, msg or "(ok)")
    if not ok:
        return 2

    # Later legs are planned, not picked. After the supplied list the chain
    # runs out -- the picker is stubbed so "no destination" ends the day
    # rather than launching a random extra leg.
    chain = []
    for leg in legs[1:]:
        origin = navdb.airport(leg["origin"])
        destination = navdb.airport(leg["destination"])
        chain.append({
            "origin": leg["origin"], "destination": leg["destination"],
            "origin_name": getattr(origin, "name", leg["origin"]),
            "destination_name": getattr(destination, "name", leg["destination"]),
            "cruise_altitude_ft": leg["cruise_altitude_ft"],
            "ifr": leg["ifr"], "aircraft_type": type_code,
        })
    fo.set_chain_flights(chain)
    fo._select_next_destination = lambda: None
    note(f"scenario={args.label or 'manual'} aircraft={type_code} "
         f"legs={args.legs}")

    last_phase = None
    last_leg = 0
    t0 = time.monotonic()
    timeout = args.timeout
    try:
        while time.monotonic() - t0 < timeout:
            phase = fo.state.phase
            leg = fo.state.chain_flight_index
            if args.speed_restriction > 0.0 \
                    and phase == AutonomousPhase.APPROACH \
                    and getattr(fo.session, "_nosim_speed_leg", None) != leg:
                # The restriction arrives with the approach clearance the
                # way the live controller's does: latched on the session,
                # flown by the same schedule the real one uses.
                fo.session.assigned_speed_kt = args.speed_restriction
                fo.session._nosim_speed_leg = leg
                note(f"=== speed restriction {args.speed_restriction:.0f} kt "
                     f"assigned on leg {leg}")
            if leg != last_leg:
                note(f"=== CHAIN leg index {leg} "
                     f"t={time.monotonic()-t0:.0f}s")
                last_leg = leg
                # Per-leg plant fixtures: the tug walk and the field
                # elevation the AGL is measured against belong to the
                # aerodrome the leg is at.
                p.pushing = False
                p.push_delay = 0
                p.push_count = 0
                p.pushed_done = False
            if phase != last_phase:
                note(f"=== phase {phase} sub={fo.state.sub} "
                     f"t={time.monotonic()-t0:.0f}s pos={p.lat:.4f},{p.lon:.4f} "
                     f"alt={p.alt:.0f} ias={p.ias:.0f} hdg={p.hdg:.0f}")
                last_phase = phase
            if int(time.monotonic() - t0) % 15 == 0:
                s = fo.state
                try:
                    blk = fo._runway_blocked()
                    inb = fo._runway_inbound()
                    ncon = len(fo._surface_contacts())
                    ses = fo.session
                    extra = (f"cto={ses.cleared_takeoff} rej={fo.state.rejected} "
                             f"sph={ses.phase} aligned={fo.state.aligned} "
                             f"eng={p.engines_running} "
                             f"pend={getattr(getattr(ses,'pending',None),'readback_required',None)}/"
                             f"{getattr(getattr(ses,'pending',None),'read_back',None)}")
                    if phase in (AutonomousPhase.DESCENT,):
                        dist = fo._distance_to_destination_nm(p.state())
                        elev = fo._field_elevation(s)
                        path = (elev + approach_flight.TCH_FT
                                + (dist or 0.0) * approach_flight.FT_PER_NM)
                        extra += (f" CDA dist={dist and f'{dist:.1f}'}"
                                  f" path={path:.0f}")
                    if phase in (AutonomousPhase.APPROACH,
                                 AutonomousPhase.LANDING):
                        aircraft_state = p.state()
                        fostate = fo.state
                        try:
                            off = fo._centreline_offset_m(aircraft_state)
                        except Exception:
                            off = "?"
                        try:
                            vapp = f"{fo._vapp(aircraft_state):.0f}"
                        except Exception:
                            vapp = "?"
                        try:
                            to_go = math.hypot(
                                (fostate.runway_lat - p.lat) * 111320.0,
                                (fostate.runway_lon - p.lon) * 111320.0
                                * math.cos(math.radians(p.lat)))
                        except Exception:
                            to_go = -1.0
                        print(
                            f"    STAB ias={p.ias:.0f} "
                            f"vapp={vapp} vs={p.vs:.0f} "
                            f"agl={(p.alt - p.elev):.0f} off={off} "
                            f"to_go={to_go:.0f} stab={fostate.stabilized} "
                            f"hdg={p.hdg % 360.0:.0f} "
                            f"rhdg={fostate.runway_heading:.0f} "
                            f"dest={getattr(getattr(ses, 'destination', None), 'ident', ses.destination)} "
                            f"arr={getattr(ses, 'arrival_runway', '?')}", flush=True)
                except Exception as e:
                    blk = inb = ncon = extra = f"?{e}"
                if phase == AutonomousPhase.LANDING and s.sub == "rollout":
                    try:
                        roll = auto_nav.align(
                            p.lat, p.lon, fo.state.runway_lat,
                            fo.state.runway_lon, fo.state.runway_heading)
                        extra = (f"{extra} roll_off={roll['offset_m']:.0f}"
                                 f" roll_along={roll['along_m']:.0f}"
                                 f" rud={getattr(p, 'rudder_cmd', 0.0):+.2f}"
                                 f" nws={getattr(p, 'steer_cmd', 0.0):+.2f}"
                                 f" flip={getattr(fo, '_pedal_flip', False)}"
                                 f" auth={getattr(fo, '_yaw_authority', 0.0):.1f}")
                    except Exception:
                        pass
                note(f"  .. {phase}/{s.sub} pos={p.lat:.4f},{p.lon:.4f} "
                     f"ias={p.ias:.0f} alt={p.alt:.0f} vs={p.vs:.0f} "
                     f"hdg={p.hdg:.0f} "
                     f"lever={p.lever:.2f} brake={p.brake:.2f} park={p.parking} "
                     f"blk={blk} inb={inb} contacts={ncon} {extra} "
                     f"writes={len(adapter.writes)}")
            if phase in (AutonomousPhase.COMPLETE, AutonomousPhase.ERROR):
                break
            # The plant has one flat ground plane, so it cannot follow the
            # destination's elevation for the whole descent: a short hop is
            # still climbing away when the expect-approach radius arrives,
            # and switching then lands it in mid-air thirty miles out.
            # Switch only where the destination's ground is the ground the
            # aeroplane can actually reach.
            if phase in (AutonomousPhase.DESCENT, AutonomousPhase.APPROACH,
                         AutonomousPhase.LANDING):
                dest = getattr(fo.session, "destination", None)
                ident = getattr(dest, "ident", None) or first["destination"]
                airport = engine.navdb.airport(ident)
                dist = haversine_nm(p.lat, p.lon,
                                    float(getattr(airport, "lat", 0.0) or 0.0),
                                    float(getattr(airport, "lon", 0.0) or 0.0))
                close = (phase in (AutonomousPhase.APPROACH,
                                   AutonomousPhase.LANDING)
                         or dist <= 10.0)
                if close and getattr(p, "elev_dest", None) != ident:
                    p.elev = float(getattr(airport, "elev_ft", 175.0)
                                   or 175.0)
                    p.elev_dest = ident
            if getattr(fo.session, "held_for_landing", ""):
                fo.session.held_for_landing = ""
            # the ramp approved the push but in no-sim nothing moves us:
            # emulate the tug ourselves a beat after the request lands
            if fo.state.push_requested and not p.pushing \
                    and not getattr(p, "pushed_done", False):
                p.push_delay = getattr(p, "push_delay", 0) + 1
                if p.push_delay > 20:          # ~2.4 s for the tug to attach
                    p.pushing = True
            was_airborne = not p.on_ground
            if p.pushing:
                # a tug's 2 kt backward walk, ~10 s of it. the plant's
                # ground speed is ias on wheels -- the FO reads >0.8 kt
                # as "the tug is walking us".
                p.ias = 2.0
                from meridianatc.navdata.build import project
                p.lat, p.lon = project(p.lat, p.lon,
                                       (p.hdg + 180.0) % 360.0,
                                       2.0 * 0.12 / 3600.0)
                p.push_count = getattr(p, "push_count", 0) + 1
                if p.push_count > 60:
                    p.pushing = False
                    p.pushed_done = True
                    p.ias = 0.0
            elif p.on_ground:
                if phase == AutonomousPhase.TAKEOFF:
                    # The one-landing latch is for the landing rollout
                    # only. A chained departure must rotate again.
                    p.landed_once = False
                # the plant's ground model is a bare integrator (no
                # drag): the FO's speed loop surges then stomps the
                # brakes and creeps. give it car-like dynamics instead:
                # lever pulls, drag bites, brakes bite harder.
                dt = dt_for(phase)
                thrust = -p.lever if getattr(p, "reverse", False) else p.lever
                accel = 0.0 if p.parking else (
                    thrust * 10.0 - 0.05 * p.ias - p.brake * 8.0)
                p.ias = max(0.0, p.ias + accel * dt)
                # track the heading the FO's steering law is asking
                # for -- a synthetic nosewheel servo kept hunting into
                # limit cycles; the FO still picks the target. On the
                # takeoff and landing rolls the FO steers with the pedal
                # -- _steer_want holds its last taxi value there -- so
                # past taxi speed the rudder command is what moves the
                # nose, at an authority that decays with groundspeed
                # like a real nosewheel's.
                want_hdg = getattr(fo, "_steer_want", None)
                rolling = phase in (AutonomousPhase.TAKEOFF,
                                    AutonomousPhase.LANDING)
                if want_hdg is not None and p.ias > 0.5 and not rolling:
                    herr = (want_hdg - p.hdg + 540.0) % 360.0 - 180.0
                    rate = min(12.0, abs(herr) * 0.5)
                    p.hdg += max(-rate, min(rate, herr)) * dt
                else:
                    # Nosewheel steering dominant at taxi speed, rudder
                    # authority fading in with airflow the way the FO's
                    # split writes mean it.
                    nws = getattr(p, "steer_cmd", 0.0) * 18.0 \
                        * min(1.0, p.ias / 10.0)
                    rud = p.rudder_cmd * 4.0 \
                        * min(1.0, p.ias / 60.0)
                    p.hdg += (nws + rud) * dt
                p.vs = 0.0
                import math as _m
                trk = _m.degrees(_m.atan2(p.ias * _m.sin(_m.radians(p.hdg)),
                                        p.ias * _m.cos(_m.radians(p.hdg)))) % 360.0
                if p.ias > 0.01:
                    from meridianatc.navdata.build import project
                    p.lat, p.lon = project(p.lat, p.lon, trk,
                                           p.ias * dt / 3600.0)
                # the wheels come unstuck the way they do: back pressure
                # at flying speed. the FO's rotate writes the elevator;
                # past Vr it answers.
                vr = getattr(fo.state, "rotate_speed_kt", None) \
                    or getattr(fo.state, "vr_kt", None) or 135.0
                if p.ias >= vr * 0.95 and p.elev_cmd > 0.02 \
                        and not getattr(p, "landed_once", False):
                    p.on_ground = False
                    p.landed_once = False
                    p.vs = 500.0
            else:
                p.step(dt_for(phase))
            if was_airborne and p.on_ground:
                # The scripted plant has no weight-on-wheels, lift or
                # bounce model. Once the landing is first made, keep it
                # made: otherwise one wall-clock control tick of stale
                # flare elevator is stretched into seconds of accelerated
                # sim time and the aeroplane porpoises across the runway
                # without ever letting the rollout logic engage. That is
                # a harness time-scale artifact, not directional-control
                # evidence.
                p.landed_once = True
                try:
                    touch = auto_nav.align(
                        p.lat, p.lon, fo.state.runway_lat,
                        fo.state.runway_lon, fo.state.runway_heading)
                    note(f"  [info] touchdown off={touch['offset_m']:.0f} m "
                         f"along={touch['along_m']:.0f} m "
                         f"hdg={p.hdg % 360.0:.0f} "
                         f"rhdg={fo.state.runway_heading:.0f} "
                         f"ias={p.ias:.0f} vs={p.touchdown_fpm:.0f}")
                except Exception:
                    pass
            p.brake = max(0.0, p.brake - 0.5)   # brakes bleed off
            if not p.pushing and p.parking:
                p.ias = 0.0
            sync_state(engine.source, p, engines=engine_count)
            time.sleep(0.12)
    finally:
        engine.disengage_autonomous()
        engine.stop()

    note(f"\nDONE t={time.monotonic()-t0:.0f}s phase={fo.state.phase} "
         f"leg={fo.state.chain_flight_index} "
         f"pos={p.lat:.4f},{p.lon:.4f} alt={p.alt:.0f} "
         f"td_fpm={p.touchdown_fpm} writes={len(adapter.writes)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
