"""The First Officer flown closed-loop against a small aeroplane.

These assert on where the aeroplane ends up -- on the runway, on the
centreline, at a survivable sink -- rather than on which events left.
"""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from flight_plant import Plant, PlantDirector

from meridianatc.atc import auto_nav
from meridianatc.atc import flying as fly
from meridianatc.navdata.build import project

RWY_LAT, RWY_LON, RWY_HDG, RWY_LEN_FT = 45.0, 5.0, 90.0, 8000.0


class _NavDB:
    """One airport, one runway: all the final needs to know."""

    def __init__(self, airport):
        self.airport = airport
        far_lat, far_lon = project(RWY_LAT, RWY_LON, RWY_HDG,
                                   RWY_LEN_FT / 6076.12)
        self.runway = SimpleNamespace(
            le_ident="09", he_ident="27", le_lat=RWY_LAT, le_lon=RWY_LON,
            he_lat=far_lat, he_lon=far_lon, length_ft=RWY_LEN_FT,
            width_ft=150.0, le_elevation_ft=0.0, he_elevation_ft=0.0,
            le_heading=RWY_HDG, he_heading=(RWY_HDG + 180.0) % 360.0,
            surface="ASP", closed=False, lighted=True,
            le_ils=None, he_ils=None)

    def runways(self, ident):
        return [self.runway]

    def nearest_airports(self, *a, **k):
        return []

    def home_airport(self, lat, lon):
        return self.airport

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return lambda *a, **k: None


def _fo(plant, type_code="C172", light=True):
    pytest.importorskip("scipy")
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousPhase
    from meridianatc.atc.session import FlightSession
    from meridianatc.config import Config
    from meridianatc.navdata.db import Airport

    airport = Airport(
        ident="LFXX", icao="LFXX", iata="", name="Test", spoken="Test",
        type="medium_airport", lat=RWY_LAT, lon=RWY_LON, elev_ft=0.0,
        country="FR", region="", municipality="", scheduled=0, size_rank=1)
    session = FlightSession(aircraft=SimpleNamespace(
        type_code=type_code, title="", is_heavy=False, spoken="",
        language="en", callsign=SimpleNamespace(spoken="", written="")))
    session.destination = airport
    session.arrival_runway = "09"
    session.cleared_landing = True
    session.ifr = False
    fo = AutonomousFlight(Config(), _NavDB(airport), None, session, Mock(),
                          Mock(), plant.state, Mock())
    fo._weather_reactions = False
    fo._manage_radio = False
    fo._dir = PlantDirector(plant)
    fo._perf = fly.performance_for(type_code, light=light)
    plant.type_code = type_code
    fo.state.phase = AutonomousPhase.APPROACH
    fo.state.sub = "final"
    fo._last_lever = plant.lever
    fo.state.phase_entered_at = 1000.0
    fo._runway_blocked = lambda *a, **k: False
    return fo


def _fly_final(fo, plant, monkeypatch, seconds=900.0, dt=0.25, trace=None):
    """Run the approach and landing phases against the plant until the
    aeroplane is down and slow, the FO gives up, or the clock runs out.
    The FO's own clock is the plant's: its slew limiters and PIDs read
    ``time.monotonic``."""
    import time

    from meridianatc.atc.autonomous import AutonomousPhase
    clock = [1000.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    # A Pid binds its clock when the class is defined, so one made after
    # another test imported the module would still read the wall clock.
    made = fo._pid

    def on_the_plants_clock(channel):
        pid = made(channel)
        pid._clock = lambda: clock[0]
        return pid
    fo._pid = on_the_plants_clock
    end = clock[0] + seconds
    while clock[0] < end:
        state = plant.state()
        if fo.state.phase == AutonomousPhase.APPROACH:
            fo._phase_approach(state, clock[0])
        elif fo.state.phase == AutonomousPhase.LANDING:
            fo._phase_landing(state, clock[0])
        else:
            break
        was_airborne = not plant.on_ground
        plant.step(dt)
        clock[0] += dt
        if was_airborne and plant.on_ground:
            plant.touchdown = auto_nav.align(
                plant.lat, plant.lon, RWY_LAT, RWY_LON, RWY_HDG)
        if trace is not None:
            where = auto_nav.align(plant.lat, plant.lon, RWY_LAT, RWY_LON,
                                   RWY_HDG)
            trace.append((clock[0], where["along_m"], where["offset_m"],
                          plant.alt, plant.vs, plant.ias, plant.hdg,
                          plant.lever, str(fo.state.phase), fo.state.sub))
    return plant


def _start(distance_nm, alt_ft, offset_nm=0.0, heading=RWY_HDG, ias=75.0,
           **kw):
    lat, lon = project(RWY_LAT, RWY_LON, (RWY_HDG + 180.0) % 360.0,
                       distance_nm)
    if offset_nm:
        lat, lon = project(lat, lon, (RWY_HDG + 90.0) % 360.0, offset_nm)
    plant = Plant(lat, lon, alt_ft, heading, ias, **kw)
    # An airborne final is a running aeroplane: the plant only makes
    # thrust from combustion now, so the fixture lights its engine.
    for eng in plant.engines:
        eng["combustion"] = True
        eng["rpm"] = 2000.0
        # The powerplant model re-checks its own continuity every step:
        # a lit piston with no fuel or ignition in the fixture is an
        # engine that quits on the first tick.
        eng["mixture"] = 100.0
        eng["magneto_pos"] = 4
        eng["ignition"] = True
        eng["fuel_valve"] = True
        eng["fuel_selector"] = 1
        eng["condition"] = 100.0
    plant.engines_running = True
    return plant


def _assert_landed_on_the_runway(plant, max_sink_fpm=600.0):
    assert plant.on_ground, "never touched down"
    td = plant.touchdown
    # Past the threshold, inside the first half, within the pavement.
    assert 0.0 < td["along_m"] < RWY_LEN_FT * 0.3048 * 0.5, td
    assert abs(td["offset_m"]) < 20.0, td
    assert abs(plant.touchdown_fpm) < max_sink_fpm, plant.touchdown_fpm
    assert plant.min_ias_airborne > plant.stall_kt * 1.05
    # And the rollout stayed on it.
    end = auto_nav.align(plant.lat, plant.lon, RWY_LAT, RWY_LON, RWY_HDG)
    assert abs(end["offset_m"]) < 20.0, end
    assert end["along_m"] < RWY_LEN_FT * 0.3048, end


def test_a_visual_final_on_the_path_lands_on_the_runway(monkeypatch):
    plant = _start(5.0, 1640.0)
    _fly_final(_fo(plant), plant, monkeypatch)
    _assert_landed_on_the_runway(plant)


def test_a_visual_final_begun_low_does_not_land_short(monkeypatch):
    # Five miles out at six hundred feet: a thousand feet under the path.
    # Descending at the path's rate from here meets the ground two miles
    # short of the runway.
    plant = _start(5.0, 600.0)
    _fly_final(_fo(plant), plant, monkeypatch)
    _assert_landed_on_the_runway(plant)


def test_a_visual_final_begun_off_the_centreline_closes_on_it(monkeypatch):
    plant = _start(6.0, 1900.0, offset_nm=0.5)
    _fly_final(_fo(plant), plant, monkeypatch)
    _assert_landed_on_the_runway(plant)


def test_a_crosswind_final_is_held_to_the_centreline(monkeypatch):
    plant = _start(5.0, 1640.0, wind_from=0.0, wind_kt=12.0)
    _fly_final(_fo(plant), plant, monkeypatch)
    _assert_landed_on_the_runway(plant)


def test_a_final_begun_far_too_high_goes_around_and_flies_a_circuit(
        monkeypatch):
    # Two miles out at eighteen hundred feet: no three-degree path
    # reaches the touchdown zone from here. The approach is thrown away,
    # the aeroplane positions downwind and base by itself, and the
    # second final is the one that lands.
    plant = _start(2.0, 1800.0)
    fo = _fo(plant)
    _fly_final(fo, plant, monkeypatch, seconds=1500.0)
    assert fo.state.go_arounds == 1
    assert plant.min_agl_airborne > 0.0
    _assert_landed_on_the_runway(plant)


def test_a_vector_is_flown_level_until_the_final_is_there(monkeypatch):
    # Abeam the field heading the wrong way with a controller's heading
    # assigned: the vector is flown, level, not a dive at the runway.
    plant = _start(-1.0, 1500.0, offset_nm=2.0, heading=270.0)
    fo = _fo(plant)
    fo.session.assigned_heading = 270.0
    fo.session.assigned_altitude_ft = 1500.0
    _fly_final(fo, plant, monkeypatch, seconds=60.0)
    assert plant.alt == pytest.approx(1500.0, abs=60.0)
    assert abs((plant.hdg - 270.0 + 540.0) % 360.0 - 180.0) < 10.0


def test_a_climb_gives_its_rate_away_before_the_airspeed():
    # A vertical-speed climb the engine cannot pay for bleeds airspeed
    # into the stall; the FO asks for less rate, then for the nose down.
    plant = _start(5.0, 3000.0)
    fo = _fo(plant)
    lim = {"stall_kt": 50.0}
    state = plant.state()
    fo._flaps_asked = 0.5
    state.indicated_airspeed_kt = 90.0
    assert fo._climb_within_speed(state, 700.0, lim) == 700.0
    state.indicated_airspeed_kt = 61.5
    assert 100.0 <= fo._climb_within_speed(state, 700.0, lim) < 700.0
    state.indicated_airspeed_kt = 55.0
    assert fo._climb_within_speed(state, 700.0, lim) < 0.0
    # A descent is never touched.
    assert fo._climb_within_speed(state, -500.0, lim) == -500.0


def test_the_descent_flies_its_path_down_without_a_level_leg(
        monkeypatch):
    """Fourteen miles out on the three-degree line and nothing assigned:
    the descent is continuous -- a dive and a drive would park on a
    level for the minutes it takes the field to come to it -- and the
    approach it hands over to still lands on the runway."""
    import time

    from meridianatc.atc.autonomous import AutonomousPhase
    plant = _start(14.0, 4500.0)
    fo = _fo(plant)
    fo.state.phase = AutonomousPhase.DESCENT
    fo.state.sub = ""
    fo.state.phase_entered_at = 1000.0
    fo.brain = SimpleNamespace(
        route=None, terminal_procedures={}, route_progress=None,
        fms_idents=())
    fo._run_checklist_for_phase = lambda *a, **k: None

    clock = [1000.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    made = fo._pid

    def on_the_plants_clock(channel):
        pid = made(channel)
        pid._clock = lambda: clock[0]
        return pid
    fo._pid = on_the_plants_clock

    dt = 0.25
    longest_level = level_run = 0
    for _ in range(int(900.0 / dt)):
        state = plant.state()
        if fo.state.phase != AutonomousPhase.DESCENT:
            break
        fo._phase_descent(state, clock[0])
        plant.step(dt)
        clock[0] += dt
        level_run = level_run + 1 if abs(plant.vs) < 30.0 else 0
        longest_level = max(longest_level, level_run)
    # The approach is taken over on the path's way down, not after a
    # wait at a floor.
    assert fo.state.phase == AutonomousPhase.APPROACH
    # A level segment would sit inside thirty fpm for tens of seconds;
    # twenty steps is five seconds of grace for the capture bands.
    assert longest_level < 20, longest_level * dt
    _fly_final(fo, plant, monkeypatch)
    _assert_landed_on_the_runway(plant)


def test_a_climb_under_the_transport_gate_still_comes_clean():
    """A C172's book climb is 74 kt -- under the Vr+20 retract gate the
    transport schedule asks (75): unreachable, and the takeoff flap
    rode climb, cruise and descent for the whole leg (the live-flight
    regression this covers). The light aeroplane's figure is its climb
    speed less the dirty-wing slack, and the later phases run the same
    test so a leftover cannot stay out for the flight.
    """
    from dataclasses import replace

    from meridianatc.atc.autonomous import AutonomousPhase
    plant = _start(5.0, 3000.0)
    fo = _fo(plant)
    fo.state.vr_kt, fo.state.v2_kt = 55.0, 0.0
    fo._perf = replace(fo._perf, climb_kt=74.0)
    fo.brain = SimpleNamespace(route=None, terminal_procedures={},
                               route_progress=None, fms_idents=())
    fo._run_checklist_for_phase = lambda *a, **k: None
    fo.state.phase = AutonomousPhase.CLIMB
    plant.flaps, plant.ias = 1, 61.0
    fo._phase_climb(plant.state(), 1000.0)
    assert plant.flaps == 0
    # A jet's gate is untouched: the transport schedule still wants
    # V2+20 before the flap moves.
    fo._perf = replace(fo._perf, climb_kt=165.0, cruise_kt=430.0)
    fo.state.vr_kt, fo.state.v2_kt = 132.0, 141.0
    assert fo._flap_up_kt() == 161.0
    # A slow ultralight whose inherited class climb figure is faster than
    # its real cruise still gets a reachable retract speed.
    fo._perf = replace(fo._perf, climb_kt=80.0, cruise_kt=75.0)
    fo.state.vr_kt, fo.state.v2_kt = 55.0, 0.0
    assert fo._flap_up_kt() == 60.0
    # The same leftover in cruise is a leftover, not a configuration.
    fo.state.vr_kt, fo.state.v2_kt = 55.0, 0.0
    fo._perf = replace(fo._perf, climb_kt=74.0)
    fo.state.phase = AutonomousPhase.CRUISE
    plant.flaps = 1
    fo._phase_cruise(plant.state(), 1000.0)
    assert plant.flaps == 0


def test_no_sim_autopilot_engagement_captures_speed_and_climb():
    """A premature or early AP click must not mean zero speed/zero VS."""
    from flight_plant import Plant, PlantDirector

    plant = Plant(50.0, 6.0, 1000.0, 90.0, 0.0, stall_kt=115.0,
                  autothrottle=True)
    plant.on_ground = False
    plant.ias = 250.0
    plant.vs = 800.0
    director = PlantDirector(plant)
    assert plant.spd_bug == 0.0
    director.autopilot(True)
    assert plant.spd_bug == 250.0
    assert plant.vs_bug == 800.0
    assert plant.vs_mode


def test_a_climb_retracts_a_stale_flap_ask_even_when_telemetry_says_clean():
    """The live Baron climb logged ``flaps 1.00/0`` all the way to 10,000
    ft: the takeoff ask was still recorded while the telemetry read the
    handle at zero, so the climb's retract condition never fired. The
    FO's own bookkeeping is enough to send the retract once, safely above
    four hundred feet and the flap-up speed.
    """
    from dataclasses import replace

    from meridianatc.atc.autonomous import AutonomousPhase
    plant = _start(5.0, 3000.0)
    fo = _fo(plant)
    fo.state.vr_kt, fo.state.v2_kt = 55.0, 0.0
    fo._perf = replace(fo._perf, climb_kt=74.0)
    fo.brain = SimpleNamespace(route=None, terminal_procedures={},
                               route_progress=None, fms_idents=())
    fo._run_checklist_for_phase = lambda *a, **k: None
    fo.state.phase = AutonomousPhase.CLIMB
    plant.flaps, plant.ias = 0, 90.0
    fo._flaps_asked = 1.0
    fo._phase_climb(plant.state(), 1000.0)
    assert plant.flaps == 0
    assert fo._flaps_asked == 0.0


def test_climb_trades_rate_for_target_speed_when_power_is_at_the_stop():
    # The live Baron held 97% lever at 107 kt against a 133 kt bug: the
    # rate bug ignored the speed target whenever full power still could
    # not pay for the book climb rate.
    plant = _start(5.0, 3000.0)
    fo = _fo(plant)
    lim = {"stall_kt": 50.0}
    state = plant.state()
    fo._flaps_asked = 0.0
    fo._speed_bug_kt = 133.0
    fo._throttle_at_stop = True
    state.indicated_airspeed_kt = 107.0
    reduced = fo._climb_within_speed(state, 1700.0, lim)
    assert 100.0 <= reduced < 1700.0
    state.indicated_airspeed_kt = 131.5
    assert fo._climb_within_speed(state, 1700.0, lim) == 1700.0
    # While the throttle still has authority the throttle owns speed.
    state.indicated_airspeed_kt = 107.0
    fo._throttle_at_stop = False
    assert fo._climb_within_speed(state, 1700.0, lim) == 1700.0


def test_a_flap_stage_refused_for_speed_is_selected_once_slow_enough():
    from meridianatc.atc.autonomous import AutonomousPhase
    plant = _start(5.0, 3000.0)
    fo = _fo(plant)
    fo.state.phase = AutonomousPhase.DESCENT
    fo._flaps_asked = 0.0
    state = plant.state()
    fast = fo._limits(state)["flap_max_kt"] + 20.0
    state.indicated_airspeed_kt = fast
    fo._set_flaps(state, 0.5)
    # Four detents snap 0.5 up to the third notch (2/3), and that is the
    # stage the speed gate owes until the aeroplane is slow enough.
    assert plant.flaps == 0.0 and fo._flaps_owed == pytest.approx(2.0 / 3.0)
    fo._configure_owed(state)
    assert plant.flaps == 0.0
    state.indicated_airspeed_kt = fast - 40.0
    fo._configure_owed(state)
    assert plant.flaps > 0.0 and fo._flaps_owed is None


def test_below_the_glidepath_is_intercepted_level_not_climbed_back_to():
    """A low final holds what height it has until the descending path is
    met. Climbing back up to the glideslope close to the runway is the
    unstable manoeuvre this regression removes."""
    plant = _start(5.0, 600.0)
    fo = _fo(plant)
    state = plant.state()
    vs = fo._three_degree_vs(state, RWY_LAT, RWY_LON, 0.0, RWY_HDG)
    assert vs == 0.0


def test_the_final_configuration_is_measured_from_the_threshold():
    """The airport reference point can sit miles from the active runway.
    A short final measured from it used to remain outside the three-mile
    full-flap gate and reach the runway clean."""
    plant = _start(2.5, 850.0)
    fo = _fo(plant)
    # Same runway, airport reference six miles north of it.
    import dataclasses
    fo.session.destination = dataclasses.replace(
        fo.session.destination, lat=fo.session.destination.lat + 0.1)
    assert fo._distance_to_destination_nm(plant.state()) > 3.0
    fo._configure_final(plant.state())
    assert plant.flaps == 3
    assert fo.state.configured == "flaps_full"


def test_nav1_frequency_gates_ils_needle_guidance():
    """A live ILS needle on the wrong frequency is not this approach.

    The tuner may still be catching up, or the last field's localizer may
    be the one in the radio. Either way the FO must fly the computed final
    until NAV1 reads the approach station back.
    """
    plant = _start(5.0, 1640.0)
    fo = _fo(plant)
    fo.session.ifr = True
    fo._fly_computed = Mock()
    fo._approach_speed = Mock(return_value=65.0)
    fo._manage_throttle = Mock()
    director = Mock()
    director.approach.return_value = True
    director.speed.return_value = True
    director.airspeed_hold.return_value = True
    director.vs_hold.return_value = True
    fo._dir = director
    # ``director`` is remade when its sim is not the current one; pin it.
    director.sim = fo.sim
    nav = SimpleNamespace(ident="ITE", freq_mhz=110.10)
    recipe = SimpleNamespace(family="ils", navaid=nav, circling=False)

    state = plant.state()
    state.nav1_freq = 109.90
    state.nav1_has_localizer = True
    state.nav1_has_glideslope = True
    assert fo._fly_recipe(state, recipe, 1000.0) is True
    fo._fly_computed.assert_called_once()
    director.approach.assert_not_called()

    fo._fly_computed.reset_mock()
    state.nav1_freq = 110.10
    assert fo._fly_recipe(state, recipe, 1000.0) is True
    director.approach.assert_called_once_with(True)
    fo._fly_computed.assert_not_called()


def test_the_no_sim_manual_nav_radio_really_tunes_nav1():
    """The no-sim radio used to refuse every NAV write, so an instrument
    approach could never be verified end to end without a simulator."""
    from meridianatc.sim.source import ManualSource

    source = ManualSource()
    assert source.set_nav(110.10, 1) is True
    assert source.read().nav1_freq == pytest.approx(110.10)
    assert source.set_nav(118.00, 1) is False
    assert source.set_nav(110.10, 2) is False


def test_the_approach_navaid_is_tuned_into_nav1_in_no_sim():
    plant = _start(5.0, 1640.0)
    fo = _fo(plant)
    from meridianatc.sim.source import ManualSource
    source = ManualSource()
    fo.sim = source
    nav = SimpleNamespace(ident="ITE", freq_mhz=110.10)
    recipe = SimpleNamespace(navaid=nav)
    fo._maybe_tune_nav(plant.state(), recipe, 1000.0)
    assert source.read().nav1_freq == pytest.approx(110.10)


def test_an_ndb_approach_is_tuned_on_adf_not_the_impossible_nav_band():
    plant = _start(5.0, 1640.0)
    fo = _fo(plant)
    from meridianatc.sim.source import ManualSource
    source = ManualSource()
    fo.sim = source
    nav = SimpleNamespace(ident="TES", freq_mhz=0.350, kind="NDB")
    recipe = SimpleNamespace(navaid=nav)
    fo._maybe_tune_nav(plant.state(), recipe, 1000.0)
    assert source.read().adf1_freq_khz == pytest.approx(350.0)
    assert source.read().nav1_freq == 0.0


def _steep_recipe(angle=5.5):
    """A London-City-like steep RNAV final on the closed-loop runway."""
    import math

    from meridianatc.atc import approach_flight
    anchor_alt = 50.0
    faf_lat, faf_lon = project(RWY_LAT, RWY_LON,
                               (RWY_HDG + 180.0) % 360.0, 5.0)
    per_nm = 6076.12 * math.tan(math.radians(angle))
    faf_alt = anchor_alt + 5.0 * per_nm
    return approach_flight.ApproachRecipe(
        ident="EGLC", name="RNP 09", family="rnav", approach_runway="09",
        landing_runway="09", line="LNAV/VNAV", minima_ft=400.0,
        circle_minima_ft=0.0, final_course=RWY_HDG,
        threshold_lat=RWY_LAT, threshold_lon=RWY_LON, field_elev_ft=0.0,
        faf_lat=faf_lat, faf_lon=faf_lon, faf_alt_ft=faf_alt,
        missed_alt_ft=3000.0,
        leg_path=((faf_lat, faf_lon, faf_alt, 0.0),
                  (RWY_LAT, RWY_LON, anchor_alt, 0.0)),
        map_lat=RWY_LAT, map_lon=RWY_LON, map_course=RWY_HDG,
        glide_angle_deg=angle, vpa_lat=RWY_LAT, vpa_lon=RWY_LON,
        vpa_alt_ft=anchor_alt)


def test_a_steep_rnav_final_lands_without_a_level_three_degree_segment(
        monkeypatch):
    """No-sim London-City case: begun on a 5.5-degree path, the FO keeps
    the published steep vertical path and still flares to a survivable
    landing instead of levelling off on the generic three-degree model."""
    import math
    angle = 5.5
    per_nm = 6076.12 * math.tan(math.radians(angle))
    plant = _start(3.0, 50.0 + 3.0 * per_nm, ias=90.0)
    fo = _fo(plant, type_code="C172")
    fo.state.approach_recipe = _steep_recipe(angle)
    fo.state.approach_recipe_tried = True
    fo.state.approach_recipe_key = fo._recipe_key(plant.state())
    trace = []
    _fly_final(fo, plant, monkeypatch, trace=trace)
    _assert_landed_on_the_runway(plant, max_sink_fpm=700.0)
    # It must actually have descended steeply: a generic three-degree
    # fallback would never command a thousand-foot-per-minute segment.
    assert min(row[4] for row in trace if row[1] < 0) < -800.0


def test_an_unchanged_flap_position_is_not_rewritten_every_tick():
    """FLAPS_SET is absolute. On final the configuration gate used to
    reissue the same lever position on every control tick, flooding the
    simulator with hundreds of writes that could not move the surface."""
    from meridianatc.atc.autonomous import AutonomousFlight
    flight = SimpleNamespace(
        director=Mock(), _flaps_asked=0.0, _flaps_owed=None,
        _flaps_allowed=lambda state: True)
    state = SimpleNamespace(flaps_index=0, flaps_detents=4,
                            indicated_airspeed_kt=90.0)

    AutonomousFlight._set_flaps(flight, state, 0.75)
    state.flaps_index = 2      # the handle answer the command produces
    AutonomousFlight._set_flaps(flight, state, 0.75)
    assert flight.director.flaps.call_count == 1

    state.flaps_index = 1      # a hardware/control input moved it afterwards
    AutonomousFlight._set_flaps(flight, state, 0.75)
    assert flight.director.flaps.call_count == 2

    state.flaps_index = 2
    AutonomousFlight._set_flaps(flight, state, 0.5)
    # 0.5 and 0.75 both snap to detent 2 (2/3) on a 4-detent handle, so no
    # redundant write is sent; moving down to detent 1 (0.25 -> 1/3) sends one.
    assert flight.director.flaps.call_count == 2
    AutonomousFlight._set_flaps(flight, state, 0.25)
    assert flight.director.flaps.call_count == 3
    assert abs(flight.director.flaps.call_args.args[0] - (1.0 / 3.0)) < 1e-6
