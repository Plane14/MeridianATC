"""Regression coverage for simulator control/source realism fixes.

Covers the X-Plane centre-vs-brake handoff, precipitation/surface mapping,
main-rotor Nr and rotor-brake availability, software prop-governor cadence,
and artificial-stability override policy across aircraft/handoff.
"""

from __future__ import annotations

import threading

import pytest
from test_xplane import DATAREFS, EXTRA, FakeXPlane, eventually

from meridianatc.atc.ap import FlightDirector
from meridianatc.atc.autonomous.shared_helpers import SharedHelpersMixin
from meridianatc.sim.state import AircraftState
from meridianatc.sim.xpcontrols import (
    BRAKES,
    DIRECT_HEADING,
    JSTICK,
    OVR,
    READS,
    XPlaneControls,
)
from meridianatc.sim.xplane import (
    XPlaneSource,
    acf_design_values,
)


@pytest.fixture
def xp_link():
    peer = FakeXPlane()
    peer.values[READS["control:autothrottle"]] = -1
    source = XPlaneSource(port=peer.port, discovery_s=0, timeout_s=.2)
    try:
        assert source.connect()
        eventually(lambda: all(key in source._values for key in READS))
        yield peer, source
    finally:
        source.close()
        peer.close()


# -- 1. centre controls must not erase a holding brake ---------------------


def test_brakes_persist_after_center_controls_ordering(xp_link):
    peer, source = xp_link
    director = FlightDirector(source)
    assert director.brakes_split(0.35, 0.55)
    eventually(lambda: any(path == BRAKES["AXIS_LEFT_BRAKE_SET"]
                          for path, _ in peer.writes))
    assert "override_toe_brakes" in source._controls._latched_overrides
    left = "sim/cockpit2/controls/left_brake_ratio"
    right = "sim/cockpit2/controls/right_brake_ratio"
    eventually(lambda: peer.values.get(left) == pytest.approx(0.35, abs=1e-3)
               and peer.values.get(right) == pytest.approx(0.55, abs=1e-3))

    mark = len(peer.writes)
    assert director.center_controls()
    eventually(lambda: (OVR + "override_joystick_heading", 0)
               in peer.writes[mark:])
    # The centre event centres the stick and tiller and releases only
    # those overrides; the brake ratios and toe-brake override stay put.
    assert (DIRECT_HEADING, 0.0) in peer.writes[mark:]
    assert not any(path in (left, right)
                   for path, _value in peer.writes[mark:])
    assert not any(path == OVR + "override_toe_brakes"
                   for path, _value in peer.writes[mark:])
    assert "override_toe_brakes" in source._controls._latched_overrides
    eventually(lambda: peer.values.get(left) == pytest.approx(0.35, abs=1e-3)
               and peer.values.get(right) == pytest.approx(0.55, abs=1e-3))

    # Explicit release is the only path that hands the brakes back.
    mark = len(peer.writes)
    assert source._controls.center_controls(release_brakes=True)
    eventually(lambda: (OVR + "override_toe_brakes", 0)
               in peer.writes[mark:])
    assert any(path == left and value == 0.0
               for path, value in peer.writes[mark:])
    assert any(path == right and value == 0.0
               for path, value in peer.writes[mark:])
    assert "override_toe_brakes" not in source._controls._latched_overrides


def test_center_controls_preserves_msfs_brakes_unless_explicit():
    sent = []

    class Sim:
        connected = True

        def _send(self, name, value):
            sent.append((name, value))
            return True

    director = FlightDirector(Sim())
    assert director.brakes(0.5)
    mark = len(sent)
    assert director.center_controls()
    names = [name for name, _ in sent[mark:]]
    assert b"CENTER_AILER_RUDDER" in names
    assert b"ELEVATOR_SET" in names
    assert not any(name in (b"AXIS_LEFT_BRAKE_SET",
                            b"AXIS_RIGHT_BRAKE_SET", b"BRAKES")
                   for name in names)

    sent.clear()
    assert director.center_controls(release_brakes=True)
    names = [name for name, _ in sent]
    assert b"CENTER_AILER_RUDDER" in names
    assert b"AXIS_LEFT_BRAKE_SET" in names
    assert b"AXIS_RIGHT_BRAKE_SET" in names


# -- 2. precipitation and surface mapping ----------------------------------


def test_xplane_rain_reports_wet_not_snow_and_populates_intensity(xp_link):
    peer, source = xp_link
    peer.values[EXTRA["rain_rate"]] = 0.08
    peer.values[DATAREFS["ambient_temperature_c"][0]] = 12.0
    peer.values[EXTRA["surface_texture"]] = 4.0      # X-Plane grass
    eventually(lambda: source.read().ambient_precip_state == 4)
    state = source.read()
    assert state.ambient_precip_state == 4
    assert state.snow is False
    assert state.ambient_precip_rate_mmh == pytest.approx(0.08 * 20.0)
    assert "ambient_precip_rate_mmh" not in state.unavailable
    assert "ambient_precip_state" not in state.unavailable
    assert state.surface_type == 1                   # MSFS grass
    assert "surface_type" not in state.unavailable

    class Flow(SharedHelpersMixin):
        pass

    wet = Flow()._surface_friction(state)
    dry = Flow()._surface_friction(
        AircraftState(source="xplane", surface_type=0,
                      ambient_temperature_c=12.0))
    assert dry == pytest.approx(1.0)
    assert wet < dry

    # Freezing precipitation is snow, with a rate and explicit flag.
    peer.values[DATAREFS["ambient_temperature_c"][0]] = -3.0
    eventually(lambda: source.read().ambient_precip_state == 2)
    snow_state = source.read()
    assert snow_state.snow is True
    assert snow_state.ambient_precip_rate_mmh == pytest.approx(0.08 * 20.0)
    assert Flow()._surface_friction(snow_state) <= wet

    # The legacy percent spelling also normalizes (50 -> 0.5 ratio).
    peer.values[EXTRA["rain_rate"]] = 50.0
    peer.values[DATAREFS["ambient_temperature_c"][0]] = 10.0
    eventually(lambda: source.read().ambient_precip_state == 4)
    assert source.read().ambient_precip_rate_mmh == pytest.approx(10.0)


def test_xplane_surface_texture_maps_to_simconnect_surface_types(xp_link):
    peer, source = xp_link
    cases = [
        (1, 2),    # Water -> Water
        (7, 2),    # Lake -> Water
        (2, 0),    # Concrete -> Concrete
        (3, 4),    # Asphalt -> Asphalt
        (4, 1),    # grass -> Grass
        (5, 12),   # Dirt -> Dirt
        (6, 14),   # Gravel -> Gravel
        (8, 8),    # Snow -> Snow
    ]
    for raw, expected in cases:
        peer.values[EXTRA["surface_texture"]] = float(raw)
        eventually(lambda e=expected: source.read().surface_type == e)
    # Unpublished/meaningless ground material stays unavailable, not fake.
    peer.values[EXTRA["surface_texture"]] = 0.0
    eventually(lambda: source.read().surface_type == -1)
    state = source.read()
    assert "surface_type" in state.unavailable


# -- 3. rotor Nr and rotor-brake availability ------------------------------


def test_xplane_helicopter_nr_is_unavailable_with_only_n2(xp_link):
    peer, source = xp_link
    peer.values[EXTRA["helicopter"]] = 1.0
    peer.values[EXTRA["n2_0"]] = 91.0
    peer.values[DATAREFS["engine_count"][0]] = 1.0
    eventually(lambda: source.read().category == "Helicopter")
    # Simulate a model with no main-rotor speed source at all: only N2.
    for path, key in ((EXTRA["prop_rpm0"], "prop_rpm0"),
                      (EXTRA["acf_des_rpm0"], "acf_des_rpm0")):
        peer.missing.add(path)
        source._values.pop(key, None)
    eventually(lambda: "prop_rpm0" not in source._values
               and "acf_des_rpm0" not in source._values)
    state = source.read()
    assert "rotor_rpm_pct" in state.unavailable
    assert state.rotor_rpm_pct == 0.0


def test_xplane_nr_uses_selected_main_rotor_index(xp_link):
    peer, source = xp_link
    peer.values.update({
        DATAREFS["engine_count"][0]: 2.0,
        EXTRA["helicopter"]: 1.0,
        EXTRA["prop_type0"]: 5.0,       # tail rotor
        EXTRA["prop_type1"]: 3.0,       # main rotor at prop index 1
        EXTRA["prop_rpm1"]: 322.5,
        EXTRA["acf_des_rpm1"]: 313.0,
        EXTRA["prop_rpm0"]: 0.0,
        EXTRA["acf_des_rpm0"]: 0.0,
        EXTRA["n2_0"]: 91.0,
    })
    eventually(lambda: source._values.get("prop_type1") == 3.0
               and source._values.get("prop_rpm1") == 322.5
               and source._values.get("acf_des_rpm1") == 313.0)
    state = source.read()
    assert state.category == "Helicopter"
    assert state.rotor_rpm_pct == pytest.approx(322.5 / 313.0 * 100.0)
    assert "rotor_rpm_pct" not in state.unavailable


def test_xplane_rotor_brake_available_from_config_or_handle(tmp_path, xp_link):
    acf = tmp_path / "Aircraft" / "Heli" / "heli.acf"
    acf.parent.mkdir(parents=True)
    acf.write_text("P acf/_rotor_brake 1.000000000\n", encoding="utf-8")
    assert acf_design_values("Aircraft/Heli/heli.acf",
                             roots=[tmp_path])["has_rotor_brake"] is True
    acf.write_text("P acf/_rotor_brake 0.000000000\n", encoding="utf-8")
    assert acf_design_values("Aircraft/Heli/heli.acf",
                             roots=[tmp_path])["has_rotor_brake"] is False
    acf.write_text("P acf/_has_rotor_brake 1.000000000\n", encoding="utf-8")
    assert acf_design_values("Aircraft/Heli/heli.acf",
                             roots=[tmp_path])["has_rotor_brake"] is True

    peer, source = xp_link
    peer.values[EXTRA["helicopter"]] = 1.0
    eventually(lambda: source.read().category == "Helicopter")
    # Unknown model: the brake channel is tri-state unpublished, not False.
    unknown = source.read()
    assert unknown.rotor_brake_available is None
    assert "rotor_brake_available" in unknown.unavailable

    # A non-zero handle ratio proves the model has a rotor brake fitted.
    peer.values[DATAREFS["rotor_brake_handle_pos"][0]] = 1.0
    eventually(lambda: source.read().rotor_brake_available is True)
    assert "rotor_brake_available" not in source.read().unavailable


# -- 4. software prop governor cadence independence ------------------------


class _GovernorSource:
    def __init__(self):
        self._lock = threading.Lock()
        self._values = {
            "prop_type0": 1.0,
            "prop_rpm0": 800.0,
            "acf_des_rpm0": 2700.0,
            "acf_min_pitch0": 8.0,
            "acf_max_pitch0": 45.0,
        }
        self.writes = []

    def _dref(self, path, value):
        self.writes.append((path, value))
        return True


def _governor_run(rate_hz: float, elapsed: float = 1.0) -> float:
    source = _GovernorSource()
    controls = XPlaneControls(source)
    now = [1000.0]
    controls._clock = lambda: now[0]
    assert controls.set_variable(
        "GENERAL ENG PROPELLER LEVER POSITION:1", 100)
    controls.govern_props()                # first call, default dt
    steps = int(round(rate_hz * elapsed))
    for _ in range(steps):
        now[0] += 1.0 / rate_hz
        controls.govern_props()
    return controls._prop_deg[0]


def test_prop_governor_is_cadence_independent():
    slow = _governor_run(20.0)
    fast = _governor_run(200.0)
    assert slow == pytest.approx(fast, abs=1e-6)
    assert slow != 8.0  # moved, but not saturated, so the compare is meaningful


def test_prop_governor_does_not_advance_without_elapsed_time():
    source = _GovernorSource()
    controls = XPlaneControls(source)
    now = [2000.0]
    controls._clock = lambda: now[0]
    assert controls.set_variable(
        "GENERAL ENG PROPELLER LEVER POSITION:1", 100)
    controls.govern_props()
    held = controls._prop_deg[0]
    for _ in range(100):
        controls.govern_props()
    assert controls._prop_deg[0] == pytest.approx(held)


# -- 5. artificial-stability override policy across aircraft/handoffs ------


def test_xplane_artstab_policy_resets_across_bare_and_equipped(xp_link):
    peer, source = xp_link
    controls = source._controls
    # Bare airframe: Meridian wrote its own artstab gains; cyclic must not
    # latch the override that would silence X-Plane's inner loop.
    controls.enable_xplane_artstab()
    mark = len(peer.writes)
    assert source._send(b"AXIS_CYCLIC_LONGITUDINAL_SET", 5000)
    eventually(lambda: any(path == JSTICK + "yoke_pitch_ratio"
                           for path, _ in peer.writes[mark:]))
    assert not any(path == OVR + "override_artstab" and value == 1
                   for path, value in peer.writes[mark:])
    assert "override_artstab" not in controls._latched_overrides

    # Handoff/release resets the policy: an equipped airframe's cyclic now
    # latches override_artstab because its native SAS is additive.
    source.release_overrides()
    assert controls._xplane_artstab_flies is False
    mark = len(peer.writes)
    assert source._send(b"AXIS_CYCLIC_LONGITUDINAL_SET", 5000)
    eventually(lambda: (OVR + "override_artstab", 1)
               in peer.writes[mark:])
    assert "override_artstab" in controls._latched_overrides

    # Reverse handoff: enabling Meridian's bare-airframe loop releases the
    # stale override and exempts subsequent cyclic writes again.
    mark = len(peer.writes)
    controls.enable_xplane_artstab()
    eventually(lambda: (OVR + "override_artstab", 0)
               in peer.writes[mark:])
    mark = len(peer.writes)
    assert source._send(b"AXIS_CYCLIC_LONGITUDINAL_SET", -3000)
    eventually(lambda: any(path == JSTICK + "yoke_pitch_ratio" and value < 0
                           for path, value in peer.writes[mark:]))
    assert not any(path == OVR + "override_artstab" and value == 1
                   for path, value in peer.writes[mark:])
    assert "override_artstab" not in controls._latched_overrides


def test_xplane_aircraft_change_resets_artstab_policy(xp_link):
    peer, source = xp_link
    controls = source._controls
    first = "Aircraft/Laminar Research/R22/r22.acf"
    second = "Aircraft/Custom/Equipped/equipped.acf"
    peer.string("sim/aircraft/view/acf_relative_path", first)
    eventually(lambda: source.read().acf_path == first)
    controls.enable_xplane_artstab()
    assert controls._xplane_artstab_flies is True
    peer.string("sim/aircraft/view/acf_relative_path", second)
    eventually(lambda: source.read().acf_path == second)
    assert controls._xplane_artstab_flies is False
    mark = len(peer.writes)
    assert source._send(b"AXIS_CYCLIC_LONGITUDINAL_SET", 2500)
    eventually(lambda: (OVR + "override_artstab", 1)
               in peer.writes[mark:])
    assert "override_artstab" in controls._latched_overrides


# -- 6. director adapter caching and axis/flap scaling ---------------------

def test_director_caches_adapter_state_and_switches_on_model_change():
    from types import SimpleNamespace

    from meridianatc.sim.adapters import BoeingAdapter

    commands = []

    class Sim:
        connected = True
        _model = "zibo_738"
        _state = SimpleNamespace(autopilot=None)

        def _command(self, name):
            commands.append(name)
            return True

    sim = Sim()
    director = FlightDirector(sim)
    adapter = director._adapter
    assert isinstance(adapter, BoeingAdapter)
    assert director._adapter is adapter

    # The Zibo AP is toggle-driven with no state feedback: the debounce
    # must survive across calls through the director, not reset each time.
    assert director.autopilot(True) is True
    assert director.autopilot(True) is True
    assert commands == ["laminar/B738/autopilot/cmd_a_press"]

    # A leg reset forgets the debounce and the same cached adapter is used.
    director.reset()
    assert director._adapter is adapter
    assert adapter._last_ap is None
    assert director.autopilot(True) is True
    assert commands.count("laminar/B738/autopilot/cmd_a_press") == 2

    sim._model = "fenix"
    switched = director._adapter
    assert switched is not adapter


def test_director_flap_detent_snapping_and_axis_limits():
    sent = []

    class Sim:
        connected = True
        _values = {"flap_detents": 5}

        def _send(self, name, value=0):
            sent.append((name, value))
            return True

    sim = Sim()
    director = FlightDirector(sim)
    assert director.flaps(0.5)
    assert sent[-1] == (b"FLAPS_SET", 8192)
    assert director.flaps(0.6)       # 2.4 -> snaps to detent 2 (0.5)
    assert sent[-1] == (b"FLAPS_SET", 8192)
    assert director.flaps(0.7)       # 2.8 -> snaps to detent 3 (0.75)
    assert sent[-1] == (b"FLAPS_SET", 12287)

    # Corrupt detent metadata falls back to the clamped fraction.
    sim._values = {"flap_detents": "not-a-number"}
    assert director.flaps(0.25)
    assert sent[-1] == (b"FLAPS_SET", 4096)
    sim._values = {"flap_detents": float("inf")}
    assert director.flaps(0.25)
    assert sent[-1] == (b"FLAPS_SET", 4096)

    sent.clear()
    assert director.elevator(1.0, immediate=True)
    assert sent[-1] == (b"ELEVATOR_SET", 16384)
    assert director.elevator(-2.0, immediate=True)
    assert sent[-1] == (b"ELEVATOR_SET", -16383)

    # X-Plane's acf_flap_detents counts the stops above zero: the Baron's
    # 2 means the three positions 0/approach/full, not two positions.
    from types import SimpleNamespace
    sim.capabilities = SimpleNamespace(name="X-Plane 12",
                                       xplane_traffic=True)
    sim._values = {"flap_detents": 2}
    sent.clear()
    assert director.flaps(0.5)
    assert sent[-1] == (b"FLAPS_SET", 8192)
