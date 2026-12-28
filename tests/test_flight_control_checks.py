"""Regression tests for physical free-and-correct flight-control checks."""

from unittest.mock import Mock

from meridianatc.atc.autonomous.checklists import ChecklistsMixin
from meridianatc.sim.source import SimConnectSource
from meridianatc.sim.state import AircraftState
from meridianatc.sim.xplane import DATAREFS


class Item:
    execution = "manual"

    def challenge_in(self, lang):
        return "Flight controls"

    def response_in(self, lang):
        return "check freedom of movement and proper direction"


class RotorItem(Item):
    def challenge_in(self, lang):
        return "Cyclic, Collective, Pedals"

    def response_in(self, lang):
        return "full travel free"


def harness(category="Airplane"):
    class H(ChecklistsMixin):
        pass

    h = H()
    h.director = Mock()
    h.director.send = Mock()
    state = AircraftState(source="xplane", category=category, on_ground=True)
    return h, state


def test_fixed_wing_direction_uses_correct_surface_movement():
    h, _state = harness()
    baseline = {"left": 1.0, "right": -1.0, "elevator": 2.0, "rudder": -1.0}
    assert h._control_direction_correct(
        "roll_right", {"left": 6.0, "right": -6.0, "elevator": 2.0, "rudder": -1.0},
        baseline, False)
    assert h._control_direction_correct(
        "roll_left", {"left": -4.0, "right": 4.0, "elevator": 2.0, "rudder": -1.0},
        baseline, False)
    assert h._control_direction_correct(
        "pitch_up", {"left": 1.0, "right": -1.0, "elevator": -3.0, "rudder": -1.0},
        baseline, False)
    assert h._control_direction_correct(
        "pitch_down", {"left": 1.0, "right": -1.0, "elevator": 7.0, "rudder": -1.0},
        baseline, False)
    assert h._control_direction_correct(
        "yaw_right", {"left": 1.0, "right": -1.0, "elevator": 2.0, "rudder": 4.0},
        baseline, False)
    assert not h._control_direction_correct(
        "roll_right", {"left": -4.0, "right": 4.0, "elevator": 2.0, "rudder": -1.0},
        baseline, False)


def test_fixed_wing_check_sweeps_before_completing_and_recentres():
    h, state = harness()
    item = Item()
    start = 100.0
    assert h._flight_control_check_pending(state, item, "before_takeoff", start)
    h.director.aileron.assert_called_with(0.0, immediate=True)

    # Capture neutral trim offsets, then prove right roll in the correct
    # direction. The procedure must not advance while the surfaces are wrong.
    assert h._flight_control_check_pending(state, item, "before_takeoff", start + 0.8)
    state.left_aileron_deflection_deg = -5.0
    state.right_aileron_deflection_deg = 5.0
    assert h._flight_control_check_pending(state, item, "before_takeoff", start + 1.7)
    assert h._flight_control_check["step"] == 1
    state.left_aileron_deflection_deg = 5.0
    state.right_aileron_deflection_deg = -5.0
    assert h._flight_control_check_pending(state, item, "before_takeoff", start + 2.8)
    assert h._flight_control_check["step"] == 2
    h.director.aileron.assert_called_with(1.0, immediate=True)


def test_rotorcraft_check_requires_full_control_travel():
    h, state = harness("Helicopter")
    item = RotorItem()
    start = 200.0
    assert h._flight_control_check_item(state, item, "before_start")
    assert h._flight_control_check_pending(state, item, "before_start", start)
    state.collective_position = 82.0
    assert h._flight_control_check_pending(state, item, "before_start", start + 0.9)
    assert h._flight_control_check["step"] == 1
    state.collective_position = 10.0
    assert h._flight_control_check_pending(state, item, "before_start", start + 1.8)
    assert h._flight_control_check["step"] == 2


def test_surface_readbacks_are_mapped_in_both_simulators():
    assert DATAREFS["left_aileron_deflection_deg"][0] == "sim/flightmodel2/wing/aileron1_deg[0]"
    assert DATAREFS["right_aileron_deflection_deg"][0] == "sim/flightmodel2/wing/aileron1_deg[1]"
    assert DATAREFS["elevator_deflection_deg"][0] == "sim/flightmodel2/wing/elevator1_deg[8]"
    assert DATAREFS["rudder_deflection_deg"][0] == "sim/flightmodel2/wing/rudder1_deg[10]"
    msfs_names = {row[1]: row[0] for row in SimConnectSource.REQUESTS}
    assert msfs_names["left_aileron_deflection_deg"] == "AILERON LEFT DEFLECTION"
    assert msfs_names["right_aileron_deflection_deg"] == "AILERON RIGHT DEFLECTION"
    assert msfs_names["elevator_deflection_deg"] == "ELEVATOR DEFLECTION"
    assert msfs_names["rudder_deflection_deg"] == "RUDDER DEFLECTION"
    assert "AILERON_LEFT_DEFLECTION" in SimConnectSource.OUR_VARIABLES
    assert "RUDDER_PEDAL_POSITION" in SimConnectSource.OUR_VARIABLES
    assert SimConnectSource._convert(16383, "axis16k", "control_roll_ratio") == 1.0
    assert SimConnectSource._convert(-16383, "axis16k", "control_roll_ratio") == -1.0


def test_piston_rotorcraft_check_includes_throttle_full_travel():
    steps = ChecklistsMixin._control_check_steps(True, throttle=True)
    names = [step[0] for step in steps]
    assert names[-3:] == ["throttle_open", "throttle_closed", "centre"]
    assert "throttle_open" not in [
        step[0] for step in ChecklistsMixin._control_check_steps(True, throttle=False)]


def test_robinson_friction_and_collective_readbacks_are_mapped():
    assert DATAREFS["rotor_cyclic_friction_ratio"][0] == "laminar/r22/cyclic_friction_ratio"
    assert DATAREFS["rotor_collective_ratio"][0] == "laminar/r22/rotor_collective_ratio"


def test_rotorcraft_full_travel_check_is_pre_start_only():
    h, state = harness("Helicopter")
    item = RotorItem()
    assert h._flight_control_check_item(state, item, "preflight")
    assert h._flight_control_check_item(state, item, "before_start")
    assert not h._flight_control_check_item(state, item, "after_start")
    assert not h._flight_control_check_item(state, item, "before_takeoff")
