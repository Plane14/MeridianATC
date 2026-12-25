"""Regression tests for the lifelike taxi/tailwheel/free-castor refactor."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import auto_nav, tailwheel
from meridianatc.atc.ap import FlightDirector
from meridianatc.atc.autonomous import (
    AutonomousFlight,
    AutonomousPhase,
    AutonomousState,
)
from meridianatc.atc.autonomous import ground_control as gc_mod
from meridianatc.atc.autonomous.shared_helpers import (
    SharedHelpersMixin,
    castor_direct_steer,
    castor_rate_cap,
    sim_is_msfs,
    sim_is_xplane,
    surface_friction_for,
)
from meridianatc.atc.session import Phase
from meridianatc.sim import xpcontrols
from meridianatc.sim.state import AircraftState


def _flight(aircraft_class="piston_single"):
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.state.phase = AutonomousPhase.TAXI_OUT
    flight.state.sub = "taxi"
    flight.state.sub_entered_at = 0.0
    flight.session = SimpleNamespace(
        ifr=True, cleared_landing=True, going_around=False,
        destination=SimpleNamespace(ident="LPPT"),
        departure=SimpleNamespace(ident="TEST"),
        taxi_path=[], taxi_split_at=None, hold_position=False,
        cleared_takeoff=False, lined_up=False, phase="",
        runway_crossing_ahead=None, pending_crossing=None,
        crossing_granted="", hold_short_of="", expedite_until=0.0,
        current_station=None, pending=None, held_for_landing="",
    )
    flight.sim = None
    flight._aircraft_class = aircraft_class
    flight._dir = Mock()
    flight._dir.sim = None
    flight._last_lever = 0.0
    flight._weather_reactions = False
    flight._perf = SimpleNamespace(
        taxi_kt=10.0, cruise_kt=120.0, rotate_kt=60.0,
        approach_kt=70.0, touchdown_kt=60.0, goaround_kt=70.0,
        takeoff_kt_s=4.0, turn_rate=5.0)
    flight.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_pid=False))
    flight.crew = SimpleNamespace(
        checklists=Mock(), transmit=Mock(), radio_busy=None)
    flight._transition = Mock()
    flight._set_error = Mock()
    flight._emit = Mock()
    flight._run_checklist_for_phase = Mock()
    flight._prop_levers = Mock()
    flight._stuck_probe = Mock(return_value=0)
    flight._turn_rate = Mock(return_value=0.0)
    flight._yaw_authority_at = Mock(return_value=30.0)
    flight._pedal_dir = Mock(return_value=1.0)
    flight._slew_lever = lambda value, **_k: value
    flight._brake_check = Mock()
    return flight


def _state(**kw):
    base = dict(
        on_ground=True, ground_speed_kt=6.0, heading_true=0.0,
        type_code="SR22", title="Cirrus SR22", source="simconnect",
        surface_type=0, latitude=42.23, longitude=-8.63,
        parking_brake_trap=False,
        ambient_wind_direction=0.0, ambient_wind_velocity=0.0,
        ambient_precip_rate_mmh=0.0, ambient_precip_state=0,
        ambient_temperature_c=15.0, structural_ice_pct=0.0,
    )
    base.update(kw)
    return AircraftState(**base)


class _RecordingXPlaneSource:
    """Minimal X-Plane source recording every translated write."""

    connected = True
    center_event_centres_elevator = True

    def __init__(self):
        import threading
        self._lock = threading.Lock()
        self._values = {}
        self.writes = []
        self.commands = []
        self._controls = xpcontrols.XPlaneControls(self)

    def _dref(self, path, value):
        self.writes.append((path, value))
        return True

    def _command(self, command):
        self.commands.append(command)
        return True

    def set_variable(self, name, value, unit=None):
        self.writes.append((f"var:{name}", float(value)))
        return True

    def _send(self, name, value):
        return self._controls.send(name, value)

    def last(self, path):
        hits = [v for p, v in self.writes if p == path]
        return hits[-1] if hits else None

    def index_last(self, path, predicate):
        found = -1
        for i, (p, v) in enumerate(self.writes):
            if p == path and predicate(v):
                found = i
        return found


# -- 1/2. stop and shutdown brake ordering / holding brake -----------------


def test_xplane_stop_keeps_final_brake_after_centering():
    source = _RecordingXPlaneSource()
    director = FlightDirector(source)
    flight = _flight()
    flight.sim = source
    flight._dir = director
    state = _state(
        type_code="BE58", title="Beechcraft Baron 58", ground_speed_kt=0.0,
        parking_brake_trap=True)
    flight._stop_since = time.monotonic() - 20.0

    # The trapped-pressure hold uses the toe brakes, not the ratchet.
    AutonomousFlight._stop(flight, state)

    left = source.last("sim/cockpit2/controls/left_brake_ratio")
    right = source.last("sim/cockpit2/controls/right_brake_ratio")
    assert left is not None and left > 0.5
    assert right is not None and right > 0.5
    toe = "sim/operation/override/override_toe_brakes"
    assert source.last(toe) == 1
    last_on = source.index_last(toe, lambda v: int(v) == 1)
    last_off = source.index_last(toe, lambda v: int(v) == 0)
    assert last_on > last_off
    # A centre event must have preceded the final brake writes.
    centres = [i for i, (p, v) in enumerate(source.writes)
               if p == "sim/cockpit2/controls/left_brake_ratio" and v == 0.0]
    last_brake = source.index_last(
        "sim/cockpit2/controls/left_brake_ratio", lambda v: v > 0.5)
    assert not centres or last_brake > max(centres)


def test_xplane_trapped_pressure_shutdown_keeps_holding_toe_brake():
    source = _RecordingXPlaneSource()
    director = FlightDirector(source)
    flight = _flight()
    flight.sim = source
    flight._dir = director
    flight.state = AutonomousState(
        phase=AutonomousPhase.SHUTDOWN, sub="secure",
        sub_entered_at=time.monotonic() - 10.0)
    flight._checklists_settled = lambda: True
    flight._sub_age = lambda: 100.0
    flight._goto_sub = Mock()
    state = _state(
        type_code="BE58", title="Beechcraft Baron 58", ground_speed_kt=0.0,
        parking_brake_trap=True)

    AutonomousFlight._phase_shutdown(flight, state, time.monotonic())

    toe = "sim/operation/override/override_toe_brakes"
    left = source.last("sim/cockpit2/controls/left_brake_ratio")
    assert left is not None and left >= 0.6 - 1e-6
    assert source.last(toe) == 1
    last_on = source.index_last(toe, lambda v: int(v) == 1)
    last_off = source.index_last(toe, lambda v: int(v) == 0)
    assert last_on > last_off
    flight._goto_sub.assert_called_once_with("cooldown")


def test_warm_engine_holding_short_reasserts_holding_brake_every_tick():
    # Normal parking-brake aircraft: asserted every stopped tick.
    flight = _flight()
    flight._runway_crossing_ahead = lambda: False
    flight._clearance_strobes = Mock()
    flight._departure_engines_ready = lambda s, n: True
    flight._checklists_settled = lambda: True
    flight._checklist_ready = lambda name: True
    flight.session.phase = Phase.HOLDING_SHORT
    state = _state(type_code="C172", title="Cessna 172",
                   ground_speed_kt=0.0)
    for now in (10.0, 11.0):
        flight._phase_holding_short(state, now)
    assert flight.director.parking_brake.call_count >= 2
    flight.director.parking_brake.assert_called_with(True)

    # Trapped-pressure aircraft: toe-brake hold written every tick.
    trapped = _flight()
    trapped._runway_crossing_ahead = lambda: False
    trapped._clearance_strobes = Mock()
    trapped._departure_engines_ready = lambda s, n: True
    trapped._checklists_settled = lambda: True
    trapped._checklist_ready = lambda name: True
    trapped.session.phase = Phase.HOLDING_SHORT
    tstate = _state(type_code="BE58", title="Beechcraft Baron 58",
                    ground_speed_kt=0.0, parking_brake_trap=True)
    for now in (10.0, 11.0):
        trapped.director.brakes.reset_mock()
        trapped._phase_holding_short(tstate, now)
        trapped.director.brakes.assert_called_with(0.6)
        trapped.director.parking_brake.assert_called_with(False)


# -- 3/4. polarity voter + persistence -------------------------------------


class _FakeAdapt:
    enabled = True

    def __init__(self):
        self.values = {}
        self.signs = {}
        self.learned = {}
        self.votes = {}
        self.set_calls = []

    def set(self, name, value):
        self.set_calls.append((name, value))
        self.values[name] = value

    def value(self, name, default=0.0):
        return self.values.get(name, default)

    def learn(self, name, value, blend=0.0):
        self.learned[name] = value

    def learn_votes(self, name, votes):
        self.votes[name] = votes
        self.signs[name] = votes


def test_pedal_flip_persists_stays_latched_and_authority_learns():
    flight = _flight()
    flight.sim = SimpleNamespace(kind="simconnect")
    flight._adapt = _FakeAdapt()
    flight._pedal_demand = 0.0
    flight._pedal_sent_demand = 0.0
    flight._demand_streak = 0
    flight._weak_streak = 0
    flight._pedal_votes = 0
    flight._pedal_flip = False
    flight._yaw_authority = 0.0
    flight._yaw_authority_b = {}
    del flight._pedal_dir
    state = _state(source="simconnect")

    for _ in range(10):
        flight._pedal_check(0.2, -1.5, gs=1.0, state=state)
    assert flight._pedal_flip is True
    assert flight._adapt.values.get("steer.flip") == 1.0
    assert ("steer.flip", 1.0) in flight._adapt.set_calls
    assert flight._pedal_votes >= 0

    # With the axis flipped, logical +0.5 is sent as physical -0.5 and
    # a correct left-going yaw response (-20 deg/s) must stay valid:
    # no second flip, and the yaw authority learns 20/0.5 = 40.
    for _ in range(5):
        flight._pedal_check(0.5, -20.0, gs=30.0, state=state)
    assert flight._pedal_flip is True
    assert flight._yaw_authority_b.get(3, 0.0) == pytest.approx(40.0, rel=1e-3)
    assert flight._adapt.values.get("steer.flip") == 1.0


# -- 5. MSFS castor authority / brake authority ----------------------------


def test_msfs_castor_keeps_yaw_authority_and_learns_brake_authority():
    flight = _flight()
    flight.sim = SimpleNamespace(kind="simconnect")
    flight._dir.sim = flight.sim
    flight._adapt = _FakeAdapt()
    flight._turn_rate = Mock(return_value=2.0)
    flight._yaw_authority_b = {0: 30.0}
    flight._yaw_authority = 30.0
    flight._brake_authority_b = {}
    del flight._brake_check
    flight._pedal_demand = 0.0
    flight._pedal_sent_demand = 0.0
    flight._demand_streak = 0
    flight._weak_streak = 0
    flight._pedal_votes = 0
    flight._pedal_flip = False
    flight._breakaway_lever = Mock(return_value=0.25)
    flight._lever_at = 0.0
    flight._slew_lever = lambda value, **_k: value
    state = _state(
        type_code="SR22", title="Cirrus SR22", source="simconnect",
        ground_speed_kt=6.0, heading_true=0.0)

    for _ in range(9):
        flight._steer(state, 30.0, 6.0, brake_turn=True)

    assert flight._yaw_authority_b[0] == pytest.approx(30.0)
    assert flight._yaw_authority == pytest.approx(30.0)
    assert "steer.authority.0" not in flight._adapt.learned
    assert flight._brake_authority_b.get(0, 0.0) > 0.0
    assert any(k.startswith("brake.authority.") for k in flight._adapt.learned)
    assert flight.director.steering.call_count == 0
    left, right = flight.director.brakes_split.call_args.args
    assert max(left, right) > min(left, right) >= 0.0


# -- 6. castor overswing detector -----------------------------------------


def test_castor_overswing_ignores_lagging_turn_and_keeps_true_swing():
    assert gc_mod._castor_overswing(5.0, 10.0) is False
    assert gc_mod._castor_overswing(12.0, 5.0) is True
    assert gc_mod._castor_overswing(-6.0, 5.0) is True
    assert gc_mod._castor_overswing(5.0, 0.0) is True
    assert gc_mod._castor_overswing(3.0, 6.0) is False

    flight = _flight()
    flight.sim = SimpleNamespace(kind="xplane")
    flight._dir.sim = flight.sim
    flight._aircraft_class = "piston_single"
    flight._ground_still = lambda s, n: False
    flight._turn_rate = Mock(return_value=5.0)
    flight._last_lever = 0.4
    flight._lever_at = time.monotonic()
    state = _state(
        type_code="SR22", title="Cirrus SR22", source="xplane",
        ground_speed_kt=2.0, heading_true=0.0)
    flight._steer(state, 90.0, 3.0, brake_turn=True)
    # Lagging behind the turn (rate 5 against the 5 deg/s ask) is not
    # an overswing: the lever stays open rather than being cut.
    assert flight.director.throttle.call_args.args[0] > 0.3


# -- 7. taxi/lineup/stop brake grip scaling --------------------------------


def _dry_wet_ice(**kw):
    return (
        _state(**kw),
        _state(ambient_precip_rate_mmh=6.0, ambient_temperature_c=10.0,
               ambient_precip_state=4, **kw),
        _state(ambient_precip_rate_mmh=4.0, ambient_temperature_c=-5.0,
               ambient_precip_state=2, structural_ice_pct=60.0, **kw),
    )


def test_taxi_and_stop_brake_commands_scale_with_surface():
    flight = _flight()
    flight._turn_rate = Mock(return_value=0.0)
    flight._last_lever = 0.0
    flight._lever_at = time.monotonic()
    flight._breakaway_lever = Mock(return_value=0.25)

    def taxi_brake(state):
        flight.director.brakes.reset_mock()
        flight._steer(state, 0.0, 2.0)
        return flight.director.brakes.call_args.args[0]

    dry_st, wet_st, ice_st = _dry_wet_ice(
        type_code="C172", title="Cessna 172", ground_speed_kt=12.0,
        source="simconnect")
    dry = taxi_brake(dry_st)
    wet = taxi_brake(wet_st)
    ice = taxi_brake(ice_st)
    assert dry > wet > ice > 0.0

    def stop_brake(state):
        flight.director.brakes.reset_mock()
        flight._rolling_stop_since = time.monotonic()
        flight._stop_since = None
        AutonomousFlight._stop(flight, state)
        return flight.director.brakes.call_args.args[0]

    s_dry = stop_brake(dry_st)
    s_wet = stop_brake(wet_st)
    s_ice = stop_brake(ice_st)
    assert s_dry > s_wet > s_ice > 0.0


def test_castor_and_tailwheel_differential_brake_scale_with_surface():
    # MSFS castor differential assist.
    flight = _flight()
    flight.sim = SimpleNamespace(kind="simconnect")
    flight._dir.sim = flight.sim
    flight._turn_rate = Mock(return_value=0.0)
    flight._last_lever = 0.0
    flight._lever_at = time.monotonic()
    flight._breakaway_lever = Mock(return_value=0.25)
    flight._brake_authority_b = {}
    flight._brake_check = Mock()

    def castor_add(state):
        flight.director.brakes_split.reset_mock()
        flight._pedal_out = 0.0
        flight._steer(state, 60.0, 8.0, brake_turn=True)
        left, right = flight.director.brakes_split.call_args.args
        return max(left, right)

    states = _dry_wet_ice(
        type_code="SR22", title="Cirrus SR22", source="simconnect",
        ground_speed_kt=5.0)
    c_dry, c_wet, c_ice = [castor_add(s) for s in states]
    assert c_dry > c_wet > c_ice > 0.0

    # Tailwheel brake assist.
    flight2 = _flight()
    flight2._turn_rate = Mock(return_value=0.0)
    flight2._last_lever = 0.0
    flight2._lever_at = time.monotonic()
    flight2._breakaway_lever = Mock(return_value=0.25)

    def tail_add(state):
        flight2._pedal_out = 0.0
        for _ in range(6):
            flight2._steer(state, 60.0, 4.0, brake_turn=True)
        left, right = flight2.director.brakes_split.call_args.args
        return max(left, right)

    tstates = _dry_wet_ice(
        type_code="PA18", title="Piper PA-18 Super Cub",
        source="simconnect", ground_speed_kt=4.0)
    t_dry, t_wet, t_ice = [tail_add(s) for s in tstates]
    assert t_dry > t_wet > t_ice > 0.0


def test_lineup_and_crossing_lookahead_scale_with_surface():
    flight = _flight(aircraft_class="turboprop_twin")
    flight.state.runway_heading = 0.0
    flight._prop_levers = Mock()
    flight._turn_rate = Mock(return_value=0.0)
    flight._stuck_probe = Mock(return_value=0)
    flight._pedal_out = 0.0
    flight._slew_lever = lambda value, **_k: value
    flight._last_lever = 0.0
    flight._breakaway_lever = Mock(return_value=0.3)

    def lineup_brake(state):
        flight.director.brakes.reset_mock()
        flight._lineup_steer(state, 0.0)
        return flight.director.brakes.call_args.args[0]

    states = _dry_wet_ice(
        type_code="BE20", title="Beechcraft King Air", source="simconnect",
        ground_speed_kt=25.0, heading_true=0.0)
    l_dry, l_wet, l_ice = [lineup_brake(s) for s in states]
    assert l_dry > l_wet > l_ice > 0.0

    # Crossing stop lookahead stretches on low grip.
    flight._bars_stop_m = lambda: 25.0
    dry = _state(source="simconnect", ground_speed_kt=4.0)
    wet = _state(source="simconnect", ground_speed_kt=4.0,
                 ambient_precip_rate_mmh=6.0, ambient_temperature_c=10.0,
                 ambient_precip_state=4)
    ice = _state(source="simconnect", ground_speed_kt=4.0,
                 ambient_precip_rate_mmh=4.0, ambient_temperature_c=-5.0,
                 ambient_precip_state=2, structural_ice_pct=60.0)
    dry_geom = flight._crossing_hold_geometry(dry, 15.0)
    wet_geom = flight._crossing_hold_geometry(wet, 15.0)
    ice_geom = flight._crossing_hold_geometry(ice, 15.0)
    assert dry_geom[1] < wet_geom[1] < ice_geom[1]
    assert dry_geom[2] > dry_geom[1]


# -- 8. surface friction from precip state + classifier --------------------


def test_surface_friction_uses_precip_state_snow_not_rain():
    snow_cold = tailwheel.surface_friction(
        precip_state=2, temperature_c=-5.0)
    snow_mild = tailwheel.surface_friction(
        precip_state=2, temperature_c=10.0)
    rain_mild = tailwheel.surface_friction(
        precip_state=4, temperature_c=10.0)
    wet_rate = tailwheel.surface_friction(
        precip_rate_mmh=6.0, temperature_c=10.0)
    assert snow_cold == pytest.approx(0.35)
    assert snow_cold < snow_mild < rain_mild
    assert rain_mild == pytest.approx(0.75)
    assert wet_rate == pytest.approx(0.55)

    class _Probe(SharedHelpersMixin):
        def _on_water(self, state):
            return bool(getattr(state, "_water_hint", False))

    probe = _Probe()
    rain = SimpleNamespace(
        ambient_precip_state=4, ambient_precip_rate_mmh=0.0,
        ambient_temperature_c=10.0, structural_ice_pct=0.0,
        surface_type=0)
    snow = SimpleNamespace(
        ambient_precip_state=2, ambient_precip_rate_mmh=0.0,
        ambient_temperature_c=-5.0, structural_ice_pct=0.0,
        surface_type=0)
    dry_paved = SimpleNamespace(
        ambient_precip_state=0, ambient_precip_rate_mmh=0.0,
        ambient_temperature_c=15.0, structural_ice_pct=0.0,
        surface_type=0)
    grass = SimpleNamespace(
        ambient_precip_state=0, ambient_precip_rate_mmh=0.0,
        ambient_temperature_c=15.0, structural_ice_pct=0.0,
        surface_type=1)
    water = SimpleNamespace(
        ambient_precip_state=0, ambient_precip_rate_mmh=0.0,
        ambient_temperature_c=15.0, structural_ice_pct=0.0,
        surface_type=-1, _water_hint=True)
    assert surface_friction_for(probe, dry_paved) == pytest.approx(1.0)
    assert surface_friction_for(probe, rain) == pytest.approx(0.75)
    assert surface_friction_for(probe, snow) == pytest.approx(0.35)
    assert surface_friction_for(probe, grass) < 0.9
    assert surface_friction_for(probe, water) < 0.8


# -- 9. wind correction all classes + tailwheel takeoff --------------------


def test_taxi_controls_crosswind_is_nonzero_and_into_wind_at_90():
    for rel, sign in ((90.0, 1.0), (-90.0, -1.0)):
        tri = tailwheel.taxi_controls(rel, 12.0, 0.0, False)
        tw = tailwheel.taxi_controls(rel, 12.0, 0.0, True)
        assert tri[1] * sign > 0.7
        assert tw[1] * sign > 0.7
        assert abs(tri[1]) > abs(tailwheel.taxi_controls(45.0, 12.0, 0.0, False)[1])
        assert tw[0] > 0.0
    # Dead head/tail wind still leaves the aileron neutral.
    assert tailwheel.taxi_controls(0.0, 12.0, 0.0, False)[1] == 0.0
    assert tailwheel.taxi_controls(180.0, 12.0, 0.0, False)[1] == 0.0


def test_wind_correction_applies_to_jet_turboprop_twin_and_tailwheel():
    for cls, code, title in (
        ("business_jet", "C25A", "Cessna Citation CJ2"),
        ("airliner", "A320", "Airbus A320"),
        ("turboprop_twin", "BE20", "Beechcraft King Air 200"),
    ):
        flight = _flight(aircraft_class=cls)
        flight._ground_still = lambda s, n: False
        state = _state(
            type_code=code, title=title, source="simconnect",
            ground_speed_kt=5.0, heading_true=0.0,
            ambient_wind_direction=90.0, ambient_wind_velocity=12.0)
        flight._steer(state, 0.0, 5.0)
        assert flight.director.aileron.call_args.args[0] > 0.0, cls
        assert abs(flight.director.aileron.call_args.args[0]) <= 0.7

    # Tailwheel pure crosswind takeoff roll gets the same into-wind yoke.
    class _Tail(SharedHelpersMixin):
        def _roll_aileron(self, state, gs, takeoff):
            return -float(getattr(state, "aircraft_wind_x_kt", 0.0)) * 0.02

    tail = _Tail()
    state = _state(
        type_code="PA18", title="Piper PA-18 Super Cub",
        aircraft_wind_x_kt=0.0, ambient_wind_direction=90.0,
        ambient_wind_velocity=12.0, heading_true=0.0)
    elev, ail = tail._tailwheel_takeoff_controls(state, 10.0)
    assert elev > 0.0
    assert ail > 0.0
    calm_wind_state = _state(
        type_code="PA18", title="Piper PA-18 Super Cub",
        aircraft_wind_x_kt=10.0, ambient_wind_direction=0.0,
        ambient_wind_velocity=0.0, heading_true=0.0)
    _elev, fallback_ail = tail._tailwheel_takeoff_controls(
        calm_wind_state, 10.0)
    assert fallback_ail < 0.0


# -- 10. tailwheel schedule meaningful + continuous ------------------------


def test_tailwheel_schedule_is_continuous_and_speed_aware():
    below = tailwheel.tailwheel_steering(0.499, 5.0)
    edge = tailwheel.tailwheel_steering(0.5, 5.0)
    above = tailwheel.tailwheel_steering(0.501, 5.0)
    full = tailwheel.tailwheel_steering(1.0, 5.0)
    fast = tailwheel.tailwheel_steering(0.5, 30.0)

    assert not below.castoring and not edge.castoring
    assert above.castoring
    assert below.brake_demand == 0.0 and edge.brake_demand == 0.0
    assert 0.0 < above.brake_demand < 0.03
    assert full.brake_demand == pytest.approx(1.0)
    assert abs(above.steer_scale - edge.steer_scale) < 0.02
    assert full.steer_scale < edge.steer_scale
    assert fast.steer_scale < edge.steer_scale
    assert edge.authority == edge.steer_scale
    assert edge.rudder_scale == edge.steer_scale
    assert not hasattr(tailwheel, "s_turn_offset")
    assert not hasattr(tailwheel, "S_TURN_PERIOD_S")


def test_ground_control_tailwheel_controls_change_continuously_at_break_free():
    flight = _flight()
    flight._last_lever = 0.0
    flight._lever_at = time.monotonic()
    flight._breakaway_lever = Mock(return_value=0.25)
    state = _state(
        type_code="PA18", title="Piper PA-18 Super Cub", source="xplane",
        ground_speed_kt=4.0, heading_true=0.0)
    flight._turn_rate = Mock(return_value=0.0)
    flight._yaw_authority_at = Mock(return_value=30.0)
    flight._pedal_out = 0.0
    rudders = []
    brakes = []
    for _ in range(8):
        flight._steer(state, 70.0, 4.0, brake_turn=True)
        rudders.append(flight.director.rudder.call_args.args[0])
        left, right = flight.director.brakes_split.call_args.args
        brakes.append((left, right))
    assert max(abs(r) for r in rudders) > 0.0
    assert max(max(b) for b in brakes) > 0.0
    # No teleporting step between adjacent ticks in either channel.
    assert max(abs(b - a) for a, b in zip(rudders, rudders[1:], strict=False)) < 0.25
    assert max(abs(b[0] - a[0]) + abs(b[1] - a[1])
               for a, b in zip(brakes, brakes[1:], strict=False)) < 0.5


# -- 11. crossing stop/request geometry ------------------------------------


def test_taxi_in_restart_holds_the_aeroplane_while_the_engine_is_out():
    flight = _flight()
    flight.state.phase = AutonomousPhase.TAXI_IN
    flight.state.sub = "taxi"
    flight.session.phase = Phase.TAXI_IN
    flight._engines_out = Mock(return_value=(1, 1))
    flight._start_engines = Mock()
    flight._taxi_along_path = Mock()
    flight._manage_radio = False
    state = _state(type_code="BE58", title="Beechcraft Baron 58",
                   ground_speed_kt=6.0, flaps_index=0)

    flight._phase_taxi_in(state, 10.0)

    flight._start_engines.assert_called_once_with(state)
    flight._taxi_along_path.assert_not_called()
    assert any(call.args[:2] == (
        "warning", "Engine out during taxi-in; restarting")
        for call in flight._emit.call_args_list)


def test_crossing_stop_threshold_is_inside_request_band_and_radios_ask():
    flight = _flight()
    flight.state.phase = AutonomousPhase.TAXI_OUT
    flight.state.sub = "taxi"
    flight.state.last_radio_at = 0.0
    flight.session.phase = Phase.TAXI_OUT
    flight.session.pending_crossing = lambda: "15"
    flight.session.crossing_granted = ""
    flight.session.current_station = None
    flight._bars_stop_m = lambda: 25.0
    flight._unkeyed = lambda: True
    flight._fo_say = Mock(return_value=True)
    flight._call_tried_at = float("-inf")
    state = _state(source="simconnect", ground_speed_kt=0.0)
    _hold, stop_point, request = flight._crossing_hold_geometry(state, 15.0)
    assert request > stop_point
    flight._pending_crossing_distance = Mock(
        return_value=(stop_point, 15.0))
    flight._work_the_calls(state, flight.session, 1000.0)
    flight._fo_say.assert_called_once_with("cross_runway")

    # Beyond the request band the crew waits silently.
    flight._fo_say.reset_mock()
    flight._pending_crossing_distance = Mock(
        return_value=(request + 25.0, 15.0))
    flight._work_the_calls(state, flight.session, 1001.0)
    flight._fo_say.assert_not_called()


# -- 12. same-phase stop resets steering memory ----------------------------


def test_stopping_mid_taxi_out_resets_steering_memory_then_resumes_clean():
    flight = _flight()
    path = [(42.23, -8.63), (42.232, -8.63), (42.232, -8.628)]
    flight.session.taxi_path = list(path)
    flight._taxi_route = flight.session.taxi_path
    flight._taxi_progress = 0
    flight._clearance_strobes = Mock()
    flight._yield_to_traffic = Mock(return_value=object())
    flight._pending_crossing_distance = Mock(return_value=None)
    flight._runway_crossing_ahead = Mock(return_value=False)
    flight._bars_stop_m = Mock(return_value=25.0)
    flight._stand_reached_m = Mock(return_value=5.0)
    flight._stand_overshoot_m = Mock(return_value=15.0)
    flight._expedite_kt = lambda _s, kt: kt
    flight._pedal_out = 0.42
    flight._steer_want = 123.0
    flight._turn_commit = 1
    flight._turn_rate_dps = 6.0
    flight._pedal_demand = 0.31
    flight._pedal_sent_demand = 0.31
    flight._brake_demand = 0.2
    flight._brake_check_until = time.monotonic() + 5.0
    flight._turn_stall_since = 50.0
    flight._soft_rollout_until = time.monotonic() + 20.0
    flight._steer = Mock()
    state = _state(
        source="simconnect", latitude=42.231, longitude=-8.63,
        heading_true=0.0, ground_speed_kt=0.0)
    flight._taxi_along_path(state, outbound=True)

    assert flight._pedal_out == 0.0
    assert flight._steer_want is None
    assert flight._turn_commit == 0
    assert flight._turn_rate_dps == 0.0
    assert flight._pedal_demand == 0.0
    assert flight._brake_demand == 0.0
    assert flight._brake_check_until == 0.0
    assert flight._turn_stall_since == 0.0
    assert flight._soft_rollout_until == 0.0

    # Resume the same phase and route: steering starts from clean memory.
    flight._yield_to_traffic = Mock(return_value=None)
    flight._steer_want = 77.0
    flight._pedal_out = 0.3
    flight._taxi_along_path(state, outbound=True)
    assert flight._steer.called
    # A new route also clears the old steering state.
    flight._pedal_out = 0.4
    flight._steer_want = 90.0
    flight._turn_commit = -1
    flight._turn_stall_since = 12.0
    flight.session.taxi_path = [(42.23, -8.63), (42.233, -8.63)]
    state.latitude, state.longitude = 42.231, -8.63
    flight._taxi_along_path(state, outbound=True)
    assert flight._pedal_out == 0.0
    assert flight._steer_want is None
    assert flight._turn_commit == 0
    assert flight._turn_stall_since == 0.0


def test_phase_sub_sync_resets_new_steering_clocks():
    flight = _flight()
    flight.state.phase = AutonomousPhase.TAXI_OUT
    flight.state.sub = "taxi"
    flight._sync_steer_regime()
    flight._brake_check_until = 99.0
    flight._turn_stall_since = 88.0
    flight._soft_rollout_until = 77.0
    flight._castor_swing_latch = True
    flight.state.phase = AutonomousPhase.LINE_UP
    flight.state.sub = ""
    flight._sync_steer_regime()
    assert flight._brake_check_until == 0.0
    assert flight._turn_stall_since == 0.0
    assert flight._soft_rollout_until == 0.0
    assert flight._castor_swing_latch is False


# -- 13. 180-degree corner side / ambiguous clamp --------------------------


def test_turns_ahead_preserves_side_of_180_corner_and_marks_collinear():
    # Right-hand near-180 hairpin: outbound slightly east of south.
    a = (42.0, -8.0)
    b = (42.001, -8.0)
    c_right = (42.0 - 0.001, -7.99999)
    c_left = (42.0 - 0.001, -8.00001)
    right = auto_nav.turns_ahead(a[0], a[1], [a, b, c_right], 500.0)
    left = auto_nav.turns_ahead(a[0], a[1], [a, b, c_left], 500.0)
    assert right and left
    assert abs(abs(right[0][1]) - 180.0) < 1.0
    assert abs(abs(left[0][1]) - 180.0) < 1.0
    assert right[0][1] > 0.0       # right-hand hairpin
    assert left[0][1] < 0.0        # left-hand hairpin

    collinear = auto_nav.turns_ahead(
        a[0], a[1], [a, b, (42.0, -8.0)], 500.0)
    assert collinear
    assert auto_nav.turn_is_ambiguous(collinear[0][1]) is True
    # The ambiguous corner is not clamped to one side: the taxi over-swing
    # guard is symmetric, so mirrored errors remain mirrored.
    over = 25.0
    for err_in in (40.0, -40.0):
        err = err_in
        if auto_nav.turn_is_ambiguous(-180.0):
            err = max(-over, min(over, err))
        assert abs(err) == over


# -- 14/15. shared castor cap + source classification ----------------------


def test_castor_rate_cap_shared_between_geometry_and_controller():
    class _Owner:
        def __init__(self, sim):
            self.sim = sim

    msfs = _state(type_code="SR22", title="Cirrus SR22",
                  source="simconnect")
    xplane = _state(type_code="SR22", title="Cirrus SR22", source="xplane")
    owner_msfs = _Owner(SimpleNamespace(kind="simconnect"))
    owner_xplane = _Owner(SimpleNamespace(kind="xplane"))
    from meridianatc.atc.autonomous._shared import _yaw_rate_cap
    assert castor_rate_cap(owner_msfs, msfs, 5.0) == pytest.approx(3.0)
    assert castor_rate_cap(owner_xplane, xplane, 5.0) == pytest.approx(
        _yaw_rate_cap(5.0))
    # Both use the shared helper: taxi corner geometry and _steer agree.
    assert castor_rate_cap(owner_msfs, msfs, 5.0) < castor_rate_cap(
        owner_xplane, xplane, 5.0)
    assert castor_rate_cap(owner_msfs, msfs, 12.0) > 3.0


def test_source_classification_consistent_across_taxi_lineup_directional():
    def probe(source_kind, sim, sim_kind):
        flight = _flight()
        flight.sim = sim
        if sim is not None:
            flight._dir.sim = sim
            flight._last_lever = 0.0
        flight._lever_at = time.monotonic()
        flight._breakaway_lever = Mock(return_value=0.25)
        flight._turn_rate = Mock(return_value=0.0)
        flight._yaw_authority_at = Mock(return_value=15.0)
        flight._brake_check = Mock()
        flight._brake_authority_b = {}
        flight.state.runway_heading = 0.0
        state = _state(
            type_code="SR22", title="Cirrus SR22", source=source_kind,
            ground_speed_kt=6.0, heading_true=0.0)
        # Taxi steering.
        flight._steer(state, 45.0, 6.0)
        taxi_steering = flight.director.steering.call_args
        taxi_brakes = flight.director.brakes_split.call_args
        # Line-up steering.
        flight.director.steering.reset_mock()
        flight._pedal_out = 0.0
        flight._lineup_steer(state, 35.0)
        lineup_steering = flight.director.steering.call_args
        lineup_brakes = flight.director.brakes_split.call_args
        # Air-phase directional actuation.
        steer_act, left, right = flight._directional_actuation(
            state, 0.6, 6.0)
        return {
            "is_xplane": sim_is_xplane(flight, state),
            "is_msfs": sim_is_msfs(flight, state),
            "direct": castor_direct_steer(flight, state, 6.0),
            "taxi_steering": taxi_steering,
            "taxi_brake_diff": abs(
                taxi_brakes.args[0] - taxi_brakes.args[1]),
            "lineup_steering": lineup_steering,
            "lineup_brake_diff": abs(
                lineup_brakes.args[0] - lineup_brakes.args[1]),
            "directional_steering": steer_act,
            "directional_brake": max(left, right),
        }

    # state.source alone drives the decision with no sim object.
    xp = probe("xplane", None, None)
    ms = probe("simconnect", None, None)
    assert xp["is_xplane"] and not xp["is_msfs"] and xp["direct"]
    assert ms["is_msfs"] and not ms["is_xplane"] and not ms["direct"]
    assert xp["taxi_steering"].args[0] != 0.0
    assert xp["lineup_steering"].args[0] != 0.0
    assert xp["directional_steering"] is not None
    assert xp["directional_brake"] == 0.0
    assert ms["taxi_brake_diff"] > 0.0
    assert ms["lineup_brake_diff"] > 0.0
    assert ms["directional_brake"] > 0.0
    assert ms["directional_steering"] is None

    # Generic manual sim with no source keeps one consistent direct behaviour.
    manual = probe("", SimpleNamespace(kind=""), None)
    assert not manual["is_xplane"] and not manual["is_msfs"]
    assert manual["direct"]
    assert manual["taxi_steering"].args[0] != 0.0
    assert manual["lineup_steering"].args[0] != 0.0
    assert manual["directional_steering"] is not None


# -- 16. tailwheel title fallback ------------------------------------------


def test_tailwheel_title_fallback_common_blank_code_types():
    def tail(title):
        return tailwheel.is_tailwheel(
            SimpleNamespace(type_code="", title=title))
    for title in (
        "Cessna 120", "Cessna 140", "Cessna 170B",
        "Cessna 180 Skywagon", "Cessna 185 Skywagon",
        "Cessna 188 Agwagon", "Cessna 195", "Cessna 305 Bird Dog",
        "De Havilland Beaver", "DHC-2 Beaver", "DHC-3 Otter",
        "Piper PA-25 Pawnee", "Antonov AN-2", "Air Tractor AT-502",
        "Pilatus PC-6 Porter",
    ):
        assert tail(title), title
    for title in (
        "Cessna 150", "Cessna 172 Skyhawk", "Cessna 182 Skylane",
        "Cessna Citation Mustang", "Piper PA-28-236 Dakota",
        "DHC-6 Twin Otter", "De Havilland Twin Otter",
        "Antonov An-22", "Antonov An-24", "Antonov An-225",
    ):
        assert not tail(title), title
