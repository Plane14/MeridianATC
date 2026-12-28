"""Vertical capture is armed in flight and asserted in the right order."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous.pushback_helpers import PushbackHelpersMixin
from meridianatc.atc.autonomous.shared_helpers import SharedHelpersMixin


class _SharedHarness(SharedHelpersMixin):
    pass


def _shared_fo():
    fo = _SharedHarness()
    fo.state = AutonomousState()
    fo.performance = SimpleNamespace(max_bank_deg=0.0)
    fo._vector_fms = lambda state: None
    fo._limits = lambda state: {"vs_dn_fpm": -3000.0, "vs_up_fpm": 3000.0}
    fo._terrain_floor_altitude = lambda state: 0.0
    fo._flown_altitude_ft = lambda state: float(state.altitude_ft)
    fo._safe_altitude = lambda state, altitude, lim: altitude
    fo._avoid_heading_bug = lambda state: -1.0
    fo._heading_slew = lambda heading, now, state=None: heading
    fo._safe_speed = lambda state, speed, lim: speed
    fo._manage_throttle = lambda state, speed: None
    fo._climb_within_speed = lambda state, vs, lim: vs
    fo._vs_slew = lambda state, vs, now: vs
    fo._demeanor = lambda state: "smooth"
    fo._cap_bank = lambda cap: None
    fo._ap_mode = "direct"
    return fo


def test_vertical_rate_arms_altitude_capture_after_releasing_alt_hold():
    fo = _shared_fo()
    fo.state.ap_alt_mode = True
    director = Mock()
    director.altitude_arm.return_value = True
    director.vs_hold.return_value = True
    director.sim = SimpleNamespace(value=lambda key: None)
    fo.director = director
    state = SimpleNamespace(
        altitude_ft=20000.0, vertical_speed_fpm=900.0,
        autopilot=True, autothrottle=False, altitude_agl_ft=19000.0)

    fo._apply_flight_director(state, altitude=21000.0, vs_fpm=1000.0)

    names = [call[0] for call in director.method_calls]
    assert names.index("alt_hold") < names.index("vs_hold")
    assert names.index("vs_hold") < names.index("altitude_arm")
    director.altitude_arm.assert_called_with()


def test_visual_path_releases_capture_and_does_not_rearm_it():
    fo = _shared_fo()
    director = Mock()
    director.vs_hold.return_value = True
    director.sim = SimpleNamespace(
        value=lambda key: {"control:altitude_hold_status": 1.0}.get(key))
    fo.director = director
    state = SimpleNamespace(
        altitude_ft=950.0, vertical_speed_fpm=-500.0,
        autopilot=True, autothrottle=False, altitude_agl_ft=600.0)

    fo._apply_flight_director(
        state, altitude=1.0, vs_fpm=-500.0, arm_capture=False)

    director.alt_hold.assert_called_with(False)
    director.altitude_arm.assert_not_called()
    assert fo.state.ap_alt_mode is False


def test_level_capture_waits_for_xplane_capture_not_mere_proximity():
    fo = _shared_fo()
    status = {"control:altitude_hold_status": 1.0}
    fo.director = SimpleNamespace(
        sim=SimpleNamespace(value=lambda key: status.get(key)))
    state = SimpleNamespace(altitude_ft=20960.0, vertical_speed_fpm=40.0)

    assert not fo._level_capture_done(state, 21000.0)
    status["control:altitude_hold_status"] = 2.0
    assert fo._level_capture_done(state, 21000.0)


def test_level_capture_without_mode_readback_needs_close_and_slow():
    fo = _shared_fo()
    fo.director = SimpleNamespace(sim=SimpleNamespace(value=lambda key: None))
    state = SimpleNamespace(altitude_ft=20825.0, vertical_speed_fpm=198.0)

    assert not fo._level_capture_done(state, 21000.0)
    state.vertical_speed_fpm = 40.0
    state.altitude_ft = 20980.0
    assert fo._level_capture_done(state, 21000.0)


class _PushbackHarness(PushbackHelpersMixin):
    pass


def test_cruise_level_off_releases_vs_before_asserting_altitude_hold():
    fo = _PushbackHarness()
    fo.state = AutonomousState()
    fo.session = SimpleNamespace(assigned_heading=None)
    fo.performance = SimpleNamespace(cruise_kt=180.0)
    fo._route_lateral = lambda state: 90.0
    fo._speed_target = lambda state: 160.0
    fo._at_distrusted = True
    director = Mock()
    fo.director = director
    state = SimpleNamespace(engine_type=5, autothrottle=False)

    fo._level_off_at_cruise(state)

    names = [call[0] for call in director.method_calls]
    assert names.index("level_change") < names.index("vs_hold")
    assert names.index("vs_hold") < names.index("alt_hold")


def test_initial_xplane_climb_engagement_arms_capture():
    fo = _PushbackHarness()
    fo.state = AutonomousState()
    fo.session = SimpleNamespace(assigned_heading=90.0, runway_heading=False)
    fo.performance = SimpleNamespace(climb_fpm=1200.0, cruise_kt=180.0)
    fo._altitude_target = lambda state: 5000.0
    fo._speed_target = lambda state: 150.0
    fo._route_lateral = lambda state: 90.0
    fo._manage_throttle = lambda state, speed: None
    fo._at_distrusted = True
    fo._ap_mode = "managed"
    fo.sim = SimpleNamespace(flc_pitch_only=True)
    director = Mock()
    fo.director = director
    state = SimpleNamespace(
        autopilot=False, vertical_speed_fpm=700.0, engine_type=5,
        autothrottle=False)

    fo._engage_climb(state)

    names = [call[0] for call in director.method_calls]
    assert names.index("vs_hold") < names.index("altitude_arm")
    director.altitude_arm.assert_called_with()


def test_zibo_vertical_modes_use_custom_guarded_mcp_presses():
    from meridianatc.sim.adapters.boeing import BoeingAdapter

    class _Sim:
        def __init__(self):
            self.commands = []
            self._values = {"alias:zibo_vs_status": 0.0}

        def _command(self, name):
            self.commands.append(name)
            return True

    sim = _Sim()
    adapter = BoeingAdapter(SimpleNamespace(sim=sim), model="zibo_738")

    assert adapter.vs_hold(True) is True
    assert sim.commands == ["laminar/B738/autopilot/vs_press"]
    assert adapter.vs_hold(True) is True
    assert sim.commands == ["laminar/B738/autopilot/vs_press"]
    sim._values["alias:zibo_vs_status"] = 1.0
    assert adapter.vs_hold(True) is True
    assert len(sim.commands) == 1
    assert adapter.altitude_arm() is True


def test_zibo_vertical_mode_does_not_blind_toggle_without_readback():
    from meridianatc.sim.adapters.boeing import BoeingAdapter

    class _Sim:
        def __init__(self):
            self.commands = []
            self._values = {}

        def _command(self, name):
            self.commands.append(name)
            return True

    sim = _Sim()
    adapter = BoeingAdapter(SimpleNamespace(sim=sim), model="zibo_738")
    assert adapter.vs_hold(True) is False
    assert sim.commands == []


def test_b2707_vertical_modes_use_custom_afcs_detents():
    from meridianatc.sim.adapters.b2707 import B2707Adapter

    class _Sim:
        def __init__(self):
            self.commands = []
            self.drefs = []
            self._values = {
                "alias:b2707_altitude_switch_position": 1.0,
                "alias:b2707_vertical_selector_position": 1.0,
            }

        def _command(self, name):
            self.commands.append(name)
            return True

        def _dref(self, path, value):
            self.drefs.append((path, value))
            return True

    sim = _Sim()
    adapter = B2707Adapter(SimpleNamespace(sim=sim))

    assert adapter.altitude(12000.0) is True
    assert adapter.vertical_speed(1500.0) is True
    assert adapter.altitude_arm() is True
    assert adapter.vs_hold(True) is True
    assert adapter.level_change(True) is True
    assert adapter.alt_hold(True) is True

    assert ("b2707/afcs/selected_altitude_ft", 12000.0) in sim.drefs
    assert ("b2707/afcs/selected_vertical_speed_fpm", 1500.0) in sim.drefs
    assert "b2707/commands/avionics/altitude_switch/sel" in sim.commands
    assert "b2707/commands/avionics/vertical_selector/2" in sim.commands
    assert "b2707/commands/avionics/vertical_selector/3" in sim.commands
    assert "b2707/commands/avionics/altitude_switch/hold" in sim.commands
    assert not any(command.startswith("sim/autopilot/") for command in sim.commands)

    sim.commands.clear()
    sim._values["alias:b2707_vertical_selector_position"] = 2.0
    assert adapter.vs_hold(True) is True
    assert sim.commands == []


def test_custom_capture_readback_is_authoritative():
    fo = _shared_fo()
    adapter = Mock()
    adapter.altitude_capture_done.return_value = False
    fo.director = SimpleNamespace(
        _adapter=adapter,
        sim=SimpleNamespace(value=lambda key: 2.0))
    state = SimpleNamespace(altitude_ft=20990.0, vertical_speed_fpm=20.0)

    assert not fo._level_capture_done(state, 21000.0)
    adapter.altitude_capture_done.return_value = True
    assert fo._level_capture_done(state, 21000.0)


def test_zibo_capture_readback_uses_alt_hold_status():
    from meridianatc.sim.adapters.boeing import BoeingAdapter

    sim = SimpleNamespace(_values={"alias:zibo_alt_hld_status": 1.0})
    adapter = BoeingAdapter(SimpleNamespace(sim=sim), model="zibo_738")
    assert adapter.altitude_capture_done(SimpleNamespace(), 5000.0) is True
    sim._values["alias:zibo_alt_hld_status"] = 0.0
    assert adapter.altitude_capture_done(SimpleNamespace(), 5000.0) is False


def test_b2707_capture_readback_uses_alt_hold_detent():
    from meridianatc.sim.adapters.b2707 import B2707Adapter

    sim = SimpleNamespace(_values={"alias:b2707_altitude_switch_position": 2.0})
    adapter = B2707Adapter(SimpleNamespace(sim=sim))
    assert adapter.altitude_capture_done(SimpleNamespace(), 5000.0) is True
    sim._values["alias:b2707_altitude_switch_position"] = 0.0
    assert adapter.altitude_capture_done(SimpleNamespace(), 5000.0) is False
