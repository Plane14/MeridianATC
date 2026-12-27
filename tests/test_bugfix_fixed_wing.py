"""Regression tests for Batch 2 (Fixed-Wing & Flight Director) bug fixes."""

from __future__ import annotations

from types import SimpleNamespace

from meridianatc.atc.ap import FlightDirector
from meridianatc.atc.autonomous import circling as circling_mod
from meridianatc.atc.autonomous._shared import AutonomousPhase, Phase
from meridianatc.atc.autonomous.approach_exec import ApproachExecMixin
from meridianatc.atc.autonomous.circling import CirclingMixin
from meridianatc.atc.autonomous.emergencies import AutonomousEmergenciesMixin
from meridianatc.atc.autonomous.fuel import FuelMixin
from meridianatc.atc.autonomous.ground_control import GroundControlMixin
from meridianatc.atc.autonomous.phases_air import PhasesAirMixin
from meridianatc.atc.autonomous.shared_helpers import SharedHelpersMixin


class _FakeDirector:
    def __init__(self):
        self.calls: list[tuple[str, tuple]] = []

    def _rec(self, name: str, *args):
        self.calls.append((name, args))
        return True

    def airspeed_hold(self, on: bool):
        return self._rec("airspeed_hold", on)

    def altitude(self, ft: float):
        return self._rec("altitude", ft)

    def alt_hold(self, on: bool):
        return self._rec("alt_hold", on)

    def approach(self, on: bool):
        return self._rec("approach", on)

    def autopilot(self, on: bool):
        return self._rec("autopilot", on)

    def brakes(self, pos: float):
        return self._rec("brakes", pos)

    def elevator(self, pos: float):
        return self._rec("elevator", pos)

    def aileron(self, pos: float):
        return self._rec("aileron", pos)

    def rudder(self, pos: float):
        return self._rec("rudder", pos)

    def steering(self, pos: float):
        return self._rec("steering", pos)

    def heading(self, deg: float):
        return self._rec("heading", deg)

    def landing_light(self, on: bool):
        return self._rec("landing_light", on)

    def level_change(self, on: bool):
        return self._rec("level_change", on)

    def parking_brake(self, on: bool):
        return self._rec("parking_brake", on)

    def speed(self, kt: float):
        return self._rec("speed", kt)

    def spoilers(self, pos: float):
        return self._rec("spoilers", pos)

    def spoilers_arm(self, on: bool):
        return self._rec("spoilers_arm", on)

    def throttle(self, pos: float):
        return self._rec("throttle", pos)

    def throttle_idle(self):
        return self._rec("throttle_idle")

    def vs_hold(self, on: bool):
        return self._rec("vs_hold", on)

    def last(self, name: str):
        matches = [args for call_name, args in self.calls if call_name == name]
        return matches[-1] if matches else None

    def count(self, name: str) -> int:
        return sum(1 for call_name, _ in self.calls if call_name == name)


# ---------------------------------------------------------------------------
# 1. circling._on_established_final negative along_m tolerance
# ---------------------------------------------------------------------------


class _CirclingHost(CirclingMixin):
    def __init__(self):
        self.state = SimpleNamespace(
            sub="final",
            runway_heading=360.0,
            runway_lat=40.0,
            runway_lon=-74.0,
        )


def test_established_final_uses_abs_along_tolerance(monkeypatch):
    host = _CirclingHost()
    state = SimpleNamespace(has_position=True, latitude=39.98, longitude=-74.0)

    # 2000 m before threshold -> limit = min(1000, max(30, 2000 * 0.05)) = 100 m
    monkeypatch.setattr(
        circling_mod.auto_nav,
        "align",
        lambda *_a, **_kw: {"along_m": -2000.0, "offset_m": 90.0},
    )
    assert host._on_established_final(state) is True

    monkeypatch.setattr(
        circling_mod.auto_nav,
        "align",
        lambda *_a, **_kw: {"along_m": -2000.0, "offset_m": 110.0},
    )
    assert host._on_established_final(state) is False

    # Close in -> floor of 30 m still applies
    monkeypatch.setattr(
        circling_mod.auto_nav,
        "align",
        lambda *_a, **_kw: {"along_m": -100.0, "offset_m": 25.0},
    )
    assert host._on_established_final(state) is True

    # Very long final -> cap of 1000 m still applies
    monkeypatch.setattr(
        circling_mod.auto_nav,
        "align",
        lambda *_a, **_kw: {"along_m": -30000.0, "offset_m": 1050.0},
    )
    assert host._on_established_final(state) is False


# ---------------------------------------------------------------------------
# 2. emergencies._monitor_emergency must not disable engine/fuel watches
# ---------------------------------------------------------------------------


class _EmergencyHost(AutonomousEmergenciesMixin):
    def __init__(self):
        self.state = SimpleNamespace(
            phase=AutonomousPhase.CRUISE,
            minimum_fuel_said=False,
        )
        self.director = _FakeDirector()
        self.declared: list[tuple[str, bool]] = []
        self._bus_volts_ref = 28.0
        self._electrical_since = 0.0
        self._low_volts_since = 0.0
        self._low_volts_said = False
        self._engines_since = 0.0
        self._fuel_capacity_seen = 100.0
        self._fuel_known = True
        self._fuel_leg_since = 0.0
        self._fuel_min_since = 0.0

    def _declare_emergency(self, kind: str, _state, mayday: bool = True):
        self.declared.append((kind, mayday))

    def _emit(self, *_a, **_kw):
        pass

    def _engines_out(self, state):
        return state._test_engines_out


def test_monitor_emergency_continues_past_electrical_to_fuel():
    host = _EmergencyHost()
    state = SimpleNamespace(
        main_bus_volts=0.0,
        on_ground=False,
        altitude_agl_ft=5000.0,
        engine_count=2,
        fuel_total_lb=0.0,
        fuel_total_gal=0.0,
        fuel_capacity_gal=100.0,
        _test_engines_out=(0, 2),
    )
    host._electrical_since = 1.0
    host._monitor_emergency(state, now=20.0)
    assert ("electrical", True) in host.declared
    assert ("fuel", True) in host.declared


def test_monitor_emergency_continues_past_engine_out_to_fuel():
    host = _EmergencyHost()
    state = SimpleNamespace(
        main_bus_volts=28.0,
        on_ground=False,
        altitude_agl_ft=5000.0,
        engine_count=2,
        fuel_total_lb=0.0,
        fuel_total_gal=0.0,
        fuel_capacity_gal=100.0,
        _test_engines_out=(1, 2),
    )
    host._engines_since = 1.0
    host._monitor_emergency(state, now=20.0)
    assert ("engine-out", False) in host.declared
    assert ("fuel", True) in host.declared


def test_monitor_emergency_all_engines_out_does_not_also_declare_engine_out():
    host = _EmergencyHost()
    state = SimpleNamespace(
        main_bus_volts=28.0,
        on_ground=False,
        altitude_agl_ft=5000.0,
        engine_count=2,
        fuel_total_lb=0.0,
        fuel_total_gal=0.0,
        fuel_capacity_gal=100.0,
        _test_engines_out=(2, 2),
    )
    host._engines_since = 1.0
    host._monitor_emergency(state, now=20.0)
    assert ("engine", True) in host.declared
    assert ("engine-out", False) not in host.declared
    assert ("fuel", True) in host.declared


# ---------------------------------------------------------------------------
# 3. fuel._declare_emergency keeps arrival_runway when staying at same field
# ---------------------------------------------------------------------------


class _FuelHost(FuelMixin):
    DIVERT_MIN_AGL_FT = 400.0

    def __init__(self, current_ident: str, dest_ident: str, nearest_ident: str):
        self.state = SimpleNamespace(
            emergency="",
            emergency_declared=False,
            emergency_destination=None,
            aircraft_range_nm=300.0,
            checklists_completed=set(),
            checklist_deferred=[],
            phase=AutonomousPhase.APPROACH,
            sub="final",
            emergency_descent=False,
        )
        self._current = SimpleNamespace(ident=current_ident, lat=40.6, lon=-73.8, elev_ft=13.0)
        self._nearest = SimpleNamespace(ident=nearest_ident, lat=40.6, lon=-73.8, elev_ft=13.0)
        self.session = SimpleNamespace(
            aircraft=SimpleNamespace(callsign=SimpleNamespace(written="N123AB")),
            destination=(SimpleNamespace(ident=dest_ident, lat=40.6, lon=-73.8, elev_ft=13.0)
                         if dest_ident is not None else None),
            arrival_runway="31L",
            assigned_altitude_ft=0.0,
        )
        self.sim = SimpleNamespace(set_squawk=lambda _code: True)
        self.navdb = SimpleNamespace(nearest_airports=lambda *_a, **_kw: [(self._nearest, 2.0)])
        self.crew = SimpleNamespace(checklists=None, transmit=None)
        self._is_helicopter = False
        self.routed = False

    def _get_current_airport(self):
        return self._current

    def _airport_suitable(self, _airport):
        return True

    def _emit(self, *_a, **_kw):
        pass

    def _route_diversion(self, _state):
        self.routed = True

    def _field_elevation(self, _state):
        return 13.0


def test_declare_emergency_preserves_arrival_runway_at_same_airport():
    host = _FuelHost(current_ident="KJFK", dest_ident="kjfk", nearest_ident="KJFK")
    state = SimpleNamespace(on_ground=False, altitude_agl_ft=1500.0)
    host._declare_emergency("fuel", state, mayday=True)
    assert host.session.arrival_runway == "31L"


def test_declare_emergency_clears_arrival_runway_on_diversion_or_missing_prev_dest():
    divert = _FuelHost(current_ident="KJFK", dest_ident="KJFK", nearest_ident="KEWR")
    state = SimpleNamespace(on_ground=False, altitude_agl_ft=1500.0)
    divert._declare_emergency("fuel", state, mayday=True)
    assert divert.session.arrival_runway == ""

    no_prev = _FuelHost(current_ident="KJFK", dest_ident=None, nearest_ident="KJFK")
    no_prev._declare_emergency("fuel", state, mayday=True)
    assert no_prev.session.arrival_runway == ""


# ---------------------------------------------------------------------------
# 4. phases_air._phase_descent holds cruise before TOD when cda is False
# ---------------------------------------------------------------------------


class _DescentHost(PhasesAirMixin):
    DESAT_TIMEOUT = 9999.0

    def __init__(self):
        self.director = _FakeDirector()
        self.state = SimpleNamespace(
            tod_nm=20.0,
            configured="",
            windshear_since=0.0,
            sub="",
            emergency_descent=False,
            phase_entered_at=0.0,
        )
        self.session = SimpleNamespace(
            assigned_altitude_ft=0.0,
            hold=None,
            assigned_speed_kt=0.0,
            assigned_heading=None,
            cruise_altitude_ft=10000.0,
            phase=Phase.DESCENT,
        )
        self.performance = SimpleNamespace(
            cruise_kt=180.0,
            approach_kt=90.0,
            landing_flaps=1.0,
            descend_fpm=1000.0,
            climb_fpm=800.0,
        )
        self.fd_calls: list[dict] = []

    def _refresh_speeds(self, _state):
        pass

    def _run_checklist_for_phase(self, _phase):
        pass

    def _descent_floor(self, _state):
        return 3000.0

    def _route_level(self, _state):
        return 0.0, ""

    def _plan_tod(self, _state):
        pass

    def _distance_to_destination_nm(self, _state):
        return 40.0  # > tod_nm + 1.5 -> cda is False

    def _field_elevation(self, _state):
        return 0.0

    def _limits(self, _state):
        return {"flap_max_kt": 120.0}

    def _flaps_out(self, _state):
        return False

    def _flap_up_kt(self):
        return 90.0

    def _set_flaps(self, _state, _pos):
        pass

    def _gear_allowed(self, _state):
        return False

    def _spoilers_allowed(self, _state):
        return False

    def _vapp(self, _state):
        return 90.0

    def _cruise_speed_kt(self, _state):
        return 180.0

    def _star_nav(self, _state):
        return None

    def _flown_altitude_ft(self, state):
        return state.indicated_altitude_ft

    def _route_lateral(self, _state, _now):
        return 270.0

    def _apply_flight_director(self, _state, **kw):
        self.fd_calls.append(kw)

    def _maybe_tune_nav(self, _state, _recipe, _now):
        pass

    def _approach_recipe(self, _state):
        return None

    def _phase_overdue(self, *_a, **_kw):
        pass

    def _transition(self, _phase):
        pass


def test_phase_descent_holds_cruise_before_tod_when_not_cda():
    host = _DescentHost()
    state = SimpleNamespace(
        altitude_ft=10000.0,
        indicated_altitude_ft=10000.0,
        indicated_airspeed_kt=150.0,
        ground_speed_kt=180.0,
        typical_descent_fpm=1000.0,
        gear_down=False,
    )
    host._phase_descent(state, now=10.0)
    assert len(host.fd_calls) == 1
    assert host.fd_calls[0]["vs_fpm"] == 0.0


# ---------------------------------------------------------------------------
# 5. ground_control._lineup_steer settling release matches offset_tol_m & boundary
# ---------------------------------------------------------------------------


class _LineupSteerHost(GroundControlMixin, PhasesAirMixin):
    BACKTRACK_MIN_M = 200.0
    CORNER_LOOK_M = 100.0
    CORNER_CUT_DEG = 45.0
    CORNER_SLOW = ()
    NEAREST_SKIP_M = 6.0

    def __init__(self, runway_width_ft: float = 60.0):
        self.director = _FakeDirector()
        self.state = SimpleNamespace(
            sub="align",
            runway_heading=360.0,
            runway_lat=40.0,
            runway_lon=-74.0,
            runway_length_ft=6000.0,
            runway_width_ft=runway_width_ft,
            wrong_pavement_said=False,
            aligned=False,
            rejected=False,
            _lineup_within_since=0.0,
        )
        self.session = SimpleNamespace(
            departure_runway="36",
            cleared_takeoff=False,
            lineup_path=[],
            taxi_path=[],
            departure_remaining_m=0.0,
        )
        self.performance = SimpleNamespace(taxi_kt=15.0, rotate_kt=60.0, takeoff_kt_s=2.0)
        self._lineup_settling = True
        self.stopped = False
        self._pedal_out = 0.0

    def _sync_steer_regime(self):
        pass

    def _prop_levers(self):
        pass

    def _turn_rate(self, _hdg):
        return 0.0

    def _stuck_probe(self, _state, _now, _rate):
        return 0

    def _stop(self, _state, target_kt: float = 0.0):
        self.stopped = True

    def _yaw_authority_at(self, _gs):
        return 10.0

    def _pedal_dir(self):
        return 1.0

    def _slew_lever(self, want: float, **_kw):
        return want

    def _taxi_wind_controls(self, _state, _hdg):
        return 0.0, 0.0

    def _runway_half_m(self):
        return self.state.runway_width_ft * 0.3048 * 0.5


def test_lineup_settling_releases_at_narrow_runway_tolerance_and_boundaries():
    state = SimpleNamespace(
        heading_true=360.0,
        ground_speed_kt=0.0,
        on_ground=True,
        surface_type=1,
        tail_dragger=False,
        castoring_wheel=False,
        type_code="C172",
        title="C172",
    )

    # Narrow runway: offset_m=2.5 >= offset_tol_m=2.25 releases even though |corr|=3.75 <= 6.0
    host = _LineupSteerHost()
    host._lineup_steer(state, correction_deg=-3.75, geom_ready=False, offset_m=2.5, offset_tol_m=2.25)
    assert host._lineup_settling is False
    assert host.stopped is False

    # Inside narrow runway tolerance stays settled
    host = _LineupSteerHost()
    host._lineup_steer(state, correction_deg=-2.25, geom_ready=False, offset_m=1.5, offset_tol_m=2.25)
    assert host._lineup_settling is True
    assert host.stopped is True

    # Exact 4.0 m boundary (with explicit offset_m) releases
    host = _LineupSteerHost()
    host._lineup_steer(state, correction_deg=-6.0, geom_ready=False, offset_m=4.0, offset_tol_m=4.0)
    assert host._lineup_settling is False

    # Exact 4.0 m boundary (backward-compatible caller without offset_m) releases
    host = _LineupSteerHost()
    host._lineup_steer(state, correction_deg=6.0, geom_ready=False)
    assert host._lineup_settling is False

    # Exact 4.0 deg heading boundary releases
    state_hdg = SimpleNamespace(**{**state.__dict__, "heading_true": 4.0})
    host = _LineupSteerHost()
    host._lineup_steer(state_hdg, correction_deg=0.0, geom_ready=False, offset_m=0.0, offset_tol_m=4.0)
    assert host._lineup_settling is False


def test_phase_line_up_passes_offset_and_tolerance_to_lineup_steer(monkeypatch):
    from meridianatc.atc.autonomous import phases_air as phases_air_mod

    host = _LineupSteerHost(runway_width_ft=60.0)  # half_m ~= 9.144 -> tol ~= 2.286
    captured: dict = {}

    host._clearance_strobes = lambda _s: None
    host._find_runway = lambda _s: None
    host._wrong_pavement = lambda _s: ""
    host._runway_blocked = lambda: False
    host._runway_inbound = lambda: False
    host._expedite_kt = lambda _s, kt: kt
    host._emit = lambda *_a, **_kw: None
    host._lineup_done = True
    synth = [(40.0, -74.0), (40.001, -74.0)]
    host._lineup_synth = synth
    host._lineup_on = synth

    def _spy(state, correction_deg, geom_ready=False, offset_m=None, offset_tol_m=4.0):
        captured["correction_deg"] = correction_deg
        captured["geom_ready"] = geom_ready
        captured["offset_m"] = offset_m
        captured["offset_tol_m"] = offset_tol_m

    host._lineup_steer = _spy
    monkeypatch.setattr(
        phases_air_mod.auto_nav,
        "align",
        lambda *_a, **_kw: {"offset_m": 2.5, "along_m": 10.0, "correction_deg": -3.0},
    )

    state = SimpleNamespace(
        parking_brake=False,
        taxi_light=True,
        strobe_light=True,
        on_ground=True,
        latitude=40.0,
        longitude=-74.0,
        heading_true=360.0,
        ground_speed_kt=2.0,
        tail_dragger=False,
        castoring_wheel=False,
        type_code="C172",
        title="C172",
    )
    host._phase_line_up(state, now=10.0)

    expected_tol = min(4.0, host._runway_half_m() * 0.25)
    assert captured["offset_m"] == 2.5
    assert captured["offset_tol_m"] == expected_tol
    assert captured["geom_ready"] is False


# ---------------------------------------------------------------------------
# 6 & 7. FlightDirector.trim_elevator fallback & FlightDirector.collective
# ---------------------------------------------------------------------------


class _EventSim:
    def __init__(self, reject: set[bytes] | None = None, kind: str = ""):
        self.connected = True
        self.reject = set(reject or ())
        self.sent: list[tuple[bytes, int]] = []
        if kind:
            self.kind = kind

    def _send(self, name: bytes, value: int = 0) -> bool:
        self.sent.append((name, value))
        return name not in self.reject


def test_trim_elevator_fallback_uses_bipolar_range():
    for pos, expected in [(-1.0, -16383), (0.0, 0), (0.5, 8192), (1.0, 16383), (2.0, 16383), (-2.0, -16383)]:
        sim = _EventSim(reject={b"AXIS_ELEV_TRIM_SET"})
        director = FlightDirector(sim)
        assert director.trim_elevator(pos) is True
        assert sim.sent == [
            (b"AXIS_ELEV_TRIM_SET", expected),
            (b"ELEVATOR_TRIM_SET", expected),
        ]


def test_collective_routes_through_send_collective_for_msfs_and_xplane():
    msfs_sim = _EventSim(kind="simconnect")
    director = FlightDirector(msfs_sim)
    assert director.collective(0.0) is True
    assert director.collective(50.0) is True
    assert director.collective(100.0) is True
    assert msfs_sim.sent == [
        (b"AXIS_COLLECTIVE_SET", 0),
        (b"AXIS_COLLECTIVE_SET", 8192),
        (b"AXIS_COLLECTIVE_SET", 16384),
    ]

    neutral_sim = _EventSim()
    director_xp = FlightDirector(neutral_sim)
    xp_state = SimpleNamespace(source="xplane")
    assert director_xp.collective(0.0, state=xp_state) is True
    assert director_xp.collective(50.0, state=xp_state) is True
    assert director_xp.collective(100.0, state=xp_state) is True
    assert neutral_sim.sent == [
        (b"AXIS_COLLECTIVE_SET", -16383),
        (b"AXIS_COLLECTIVE_SET", 0),
        (b"AXIS_COLLECTIVE_SET", 16383),
    ]

    fallback_sim = _EventSim(reject={b"AXIS_COLLECTIVE_SET"}, kind="simconnect")
    director_fb = FlightDirector(fallback_sim)
    assert director_fb.collective(50.0) is True
    assert fallback_sim.sent == [
        (b"AXIS_COLLECTIVE_SET", 8192),
        (b"HELICOPTER_COLLECTIVE_SET", 8192),
    ]

    # Existing adapter dispatch remains intact
    called: list[float] = []
    adapter_sim = _EventSim(kind="simconnect")
    director_ad = FlightDirector(adapter_sim)
    director_ad._adapter_model = ""
    director_ad._adapter_obj = SimpleNamespace(collective=lambda p: (called.append(p), True)[1])
    assert director_ad.collective(42.0) is True
    assert called == [42.0]
    assert adapter_sim.sent == []


# ---------------------------------------------------------------------------
# 8. phases_air._phase_cruise avoids double throttle & clamps speed in else
# ---------------------------------------------------------------------------


class _CruiseHost(PhasesAirMixin, SharedHelpersMixin):
    def __init__(self, alt_ft: float, target_ft: float):
        self.director = _FakeDirector()
        self.state = SimpleNamespace(
            windshear_since=0.0,
            emergency_descent=False,
            ap_alt_mode=False,
            ap_vs_mode=False,
            ap_hdg_mode=False,
            tod_nm=10.0,
        )
        self.session = SimpleNamespace(
            assigned_heading=None,
            assigned_altitude_ft=0.0,
            cruise_altitude_ft=int(target_ft),
            phase=Phase.ENROUTE,
        )
        self.performance = SimpleNamespace(climb_fpm=800.0, descend_fpm=1000.0, cruise_kt=180.0)
        self._alt_ft = alt_ft
        self._target_ft = target_ft
        self.fd_calls: list[dict] = []
        self.throttle_calls: list[float] = []

    def _refresh_speeds(self, _state):
        pass

    def _run_checklist_for_phase(self, _phase):
        pass

    def _flaps_out(self, _state):
        return False

    def _flap_up_kt(self):
        return 90.0

    def _set_flaps(self, _state, _pos):
        pass

    def _sid_nav(self, _state):
        return None

    def _fms_departure_direct(self, _state):
        pass

    def _route_lateral(self, _state, _now):
        return 90.0

    def _altitude_target(self, _state):
        return self._target_ft

    def _flown_altitude_ft(self, _state):
        return self._alt_ft

    def _route_level(self, _state):
        return 0.0, ""

    def _under_vfr_ceiling(self, ft, _state):
        return ft

    def _speed_target(self, _state):
        return 250.0

    def _safe_speed(self, _state, kt):
        return min(kt, 110.0)

    def _apply_flight_director(self, _state, **kw):
        self.fd_calls.append(kw)

    def _manage_throttle(self, _state, kt):
        self.throttle_calls.append(kt)

    def _ensure_tod(self, _state):
        pass

    def _distance_to_destination_nm(self, _state):
        return 100.0

    def _transition(self, _phase):
        pass


def test_phase_cruise_does_not_double_manage_throttle_or_overwrite_speed():
    state = SimpleNamespace(indicated_airspeed_kt=110.0, engine_type=0, autothrottle=False)

    climbing = _CruiseHost(alt_ft=9000.0, target_ft=10000.0)
    climbing._phase_cruise(state, now=10.0)
    assert len(climbing.fd_calls) == 1
    assert climbing.throttle_calls == []
    assert climbing.director.count("speed") == 0

    level = _CruiseHost(alt_ft=10000.0, target_ft=10000.0)
    level._phase_cruise(state, now=10.0)
    assert level.fd_calls == []
    assert level.throttle_calls == [110.0]
    assert level.director.last("speed") == (110.0,)


# ---------------------------------------------------------------------------
# 9. phases_air._phase_takeoff await does not auto-reset brake aborts
# ---------------------------------------------------------------------------


class _TakeoffAwaitHost(PhasesAirMixin):
    def __init__(self, abort_reason: str):
        self.director = _FakeDirector()
        self.state = SimpleNamespace(
            sub="await",
            stopping_call=True,
            abort_reason=abort_reason,
            rejected=True,
            abort_announced=True,
            aligned=True,
        )
        self.session = SimpleNamespace(
            taxi_path=[],
            phase=Phase.TAKEOFF,
            cleared_takeoff=True,
            takeoff_cancelled=True,
        )
        self.transitions: list[AutonomousPhase] = []

    def _compute_speeds(self, _state):
        pass

    def _stop(self, _state, target_kt: float = 0.0):
        pass

    def _fo_say(self, _key: str):
        return True

    def _sub_age(self):
        return 20.0

    def _transition(self, phase: AutonomousPhase):
        self.transitions.append(phase)

    def _goto_sub(self, sub: str):
        self.state.sub = sub


def test_takeoff_await_does_not_autoreset_brake_abort_or_set_parking_brake():
    brake_reason = _TakeoffAwaitHost("brakes still applied")
    brake_reason._phase_takeoff(SimpleNamespace(ground_speed_kt=0.0, parking_brake=False), now=30.0)
    assert brake_reason.state.rejected is True
    assert brake_reason.transitions == []

    brake_engaged = _TakeoffAwaitHost("clearance cancelled")
    brake_engaged._phase_takeoff(SimpleNamespace(ground_speed_kt=0.0, parking_brake=True), now=30.0)
    assert brake_engaged.state.rejected is True
    assert brake_engaged.transitions == []

    recoverable = _TakeoffAwaitHost("clearance cancelled")
    recoverable._phase_takeoff(SimpleNamespace(ground_speed_kt=0.0, parking_brake=False), now=30.0)
    assert recoverable.state.rejected is False
    assert recoverable.transitions == [AutonomousPhase.LINE_UP]
    assert recoverable.state.sub == "align"


# ---------------------------------------------------------------------------
# 10. phases_air._phase_landing flare honors negative and zero threshold elevs
# ---------------------------------------------------------------------------


class _LandingFlareHost(PhasesAirMixin):
    def __init__(self, airport_elev_ft: float | None, threshold_elev_ft: float | None):
        self.director = _FakeDirector()
        self.state = SimpleNamespace(
            sub="flare",
            flare_at=0.0,
            ap_master=True,
            runway_heading=0.0,
        )
        self.session = SimpleNamespace(
            destination=SimpleNamespace(ident="EHAM", elev_ft=airport_elev_ft),
            departure=None,
            arrival_runway="18R",
        )
        row = SimpleNamespace(le_ident="18R", he_ident="36L", le_elev_ft=threshold_elev_ft, he_elev_ft=None)
        self.navdb = SimpleNamespace(runways=lambda _ident: [row])
        self._use_pids = False
        self._last_lever = 0.2
        self._aircraft_class = "piston_single"
        self.short_final_called = False

    def _refresh_speeds(self, _state):
        pass

    def _controller_go_around(self):
        return False

    def _run_checklist_for_phase(self, _phase):
        pass

    def _configure_final(self, _state):
        pass

    def _vapp(self, _state):
        return 65.0

    def _is_tailwheel_aircraft(self, _state):
        return False

    def _g_pull_cap(self, _state, pull):
        return pull

    def _field_elevation(self, _state):
        airport = self.session.destination or self.session.departure
        if airport is not None:
            return float(getattr(airport, "elev_ft", 0.0) or 0.0)
        return 0.0

    def _fly_short_final(self, _state, _now):
        self.short_final_called = True

    def _check_stabilized(self, _state):
        pass

    def _should_go_around(self, _state):
        return False

    def _clear_flare_sink(self):
        pass


def test_flare_uses_negative_and_zero_threshold_elevations():
    # Negative threshold (-11 ft) with altitude_ft=25 -> agl=36 (<60), even though terrain_agl=100
    neg = _LandingFlareHost(airport_elev_ft=-11.0, threshold_elev_ft=-11.0)
    neg._phase_landing(
        SimpleNamespace(
            landing_light=True, on_ground=False, altitude_ft=25.0, altitude_agl_ft=100.0,
            vertical_speed_fpm=-500.0, indicated_airspeed_kt=65.0, pitch_deg=0.0,
            type_code="C172", aircraft_wind_x_kt=0.0, unavailable=(),
        ),
        now=10.0,
    )
    assert neg.state.flare_at == 10.0
    assert neg.short_final_called is False

    # Negative threshold (-11 ft) with altitude_ft=0 -> agl=11 (<60)
    neg_zero_msl = _LandingFlareHost(airport_elev_ft=-11.0, threshold_elev_ft=-11.0)
    neg_zero_msl._phase_landing(
        SimpleNamespace(
            landing_light=True, on_ground=False, altitude_ft=0.0, altitude_agl_ft=100.0,
            vertical_speed_fpm=-500.0, indicated_airspeed_kt=65.0, pitch_deg=0.0,
            type_code="C172", aircraft_wind_x_kt=0.0, unavailable=(),
        ),
        now=10.0,
    )
    assert neg_zero_msl.state.flare_at == 10.0

    # Zero threshold (0.0 ft) beats airport elev_ft (25.0): alt=70 -> agl=70 (>=60), NOT 45
    zero_thr = _LandingFlareHost(airport_elev_ft=25.0, threshold_elev_ft=0.0)
    zero_thr._phase_landing(
        SimpleNamespace(
            landing_light=True, on_ground=False, altitude_ft=70.0, altitude_agl_ft=20.0,
            vertical_speed_fpm=-500.0, indicated_airspeed_kt=65.0, pitch_deg=0.0,
            type_code="C172", aircraft_wind_x_kt=0.0, unavailable=(),
        ),
        now=10.0,
    )
    assert zero_thr.state.flare_at == 0.0
    assert zero_thr.short_final_called is True

    # Unknown threshold & unknown airport elev_ft falls back to terrain_agl
    unknown = _LandingFlareHost(airport_elev_ft=None, threshold_elev_ft=None)
    unknown._phase_landing(
        SimpleNamespace(
            landing_light=True, on_ground=False, altitude_ft=100.0, altitude_agl_ft=35.0,
            vertical_speed_fpm=-500.0, indicated_airspeed_kt=65.0, pitch_deg=0.0,
            type_code="C172", aircraft_wind_x_kt=0.0, unavailable=(),
        ),
        now=10.0,
    )
    assert unknown.state.flare_at == 10.0

    # Unset default altitude_ft=0.0 at sea-level airport falls back to terrain_agl=35.0
    unset_alt = _LandingFlareHost(airport_elev_ft=0.0, threshold_elev_ft=0.0)
    unset_alt._phase_landing(
        SimpleNamespace(
            landing_light=True, on_ground=False, altitude_ft=0.0, altitude_agl_ft=35.0,
            vertical_speed_fpm=-500.0, indicated_airspeed_kt=65.0, pitch_deg=0.0,
            type_code="C172", aircraft_wind_x_kt=0.0, unavailable=(),
        ),
        now=10.0,
    )
    assert unset_alt.state.flare_at == 10.0


# ---------------------------------------------------------------------------
# 11. approach_exec._fly_recipe ILS branch respects _at_distrusted
# ---------------------------------------------------------------------------


class _ApproachHost(ApproachExecMixin):
    def __init__(self, at_distrusted: bool):
        self.director = _FakeDirector()
        self.state = SimpleNamespace(
            ap_apr_mode=False,
            ap_vs_mode=True,
            ap_speed_mode=False,
        )
        self.session = SimpleNamespace(ifr=True)
        self.performance = SimpleNamespace(cruise_kt=450.0)
        self._at_distrusted = at_distrusted
        self.throttled: list[float] = []

    def _until_established_floor(self, _state, _recipe):
        return False

    def _approach_speed(self, _state):
        return 140.0

    def _manage_throttle(self, _state, speed):
        self.throttled.append(speed)


def test_fly_recipe_ils_clears_ap_speed_mode_when_at_distrusted():
    recipe = SimpleNamespace(
        family="ils",
        circling=False,
        navaid=SimpleNamespace(freq_mhz=110.3),
    )
    state = SimpleNamespace(
        nav1_freq=110.3,
        nav1_has_localizer=True,
        nav1_has_glideslope=True,
        engine_type=1,
        autothrottle=True,
    )

    distrusted = _ApproachHost(at_distrusted=True)
    assert distrusted._fly_recipe(state, recipe, now=10.0) is True
    assert distrusted.director.last("airspeed_hold") == (False,)
    assert distrusted.state.ap_speed_mode is False
    assert distrusted.throttled == [140.0]

    trusted = _ApproachHost(at_distrusted=False)
    assert trusted._fly_recipe(state, recipe, now=10.0) is True
    assert trusted.director.last("airspeed_hold") == (True,)
    assert trusted.state.ap_speed_mode is True
    assert trusted.throttled == [140.0]


def test_fast_rejected_takeoff_does_not_automatically_reline():
    fast = _TakeoffAwaitHost("clearance cancelled")
    fast.state.abort_max_speed_kt = 45.0
    fast._phase_takeoff(SimpleNamespace(ground_speed_kt=0.0, parking_brake=False), now=30.0)
    assert fast.state.rejected is True
    assert fast.transitions == []


def test_slow_reject_off_the_runway_does_not_automatically_reline():
    host = _TakeoffAwaitHost("clearance cancelled")
    host.state.abort_max_speed_kt = 8.0
    host.state.runway_lat = 40.370240221264886
    host.state.runway_lon = -3.776372213204695
    host.state.runway_heading = 273.8398742675781
    host.state.runway_length_ft = 4878.145709409179
    telemetry = SimpleNamespace(
        ground_speed_kt=0.0, parking_brake=False,
        latitude=40.370689, longitude=-3.779595, heading_true=74.2)
    host._phase_takeoff(telemetry, now=30.0)
    assert host.state.rejected is True
    assert host.transitions == []
