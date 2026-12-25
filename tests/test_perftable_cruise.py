"""Per-type typical cruise levels: the table carries the level each type
is actually filed at, and the consumers use it."""

from types import SimpleNamespace


def test_every_row_carries_a_typical_cruise_level():
    from meridianatc.atc.perftable import TABLE
    assert len(TABLE) >= 60
    for code, row in TABLE.items():
        assert row.cruise_ft > 0.0, code
        assert row.cruise_ft <= row.ceiling_ft, code


def test_concorde_and_2707_file_supersonic_levels():
    from meridianatc.atc.perftable import type_perf
    conc = type_perf("CONC")
    assert conc is not None
    assert conc.cruise_ft >= 50000
    sst = type_perf("B2707")
    assert sst is not None
    assert sst.cruise_ft > conc.cruise_ft


def test_alias_rows_share_one_dataset_and_canonical_lookup():
    from meridianatc.atc import perftable
    table = perftable.TABLE
    assert table["PA28"] == table["P28A"]
    assert table["BE58"] == table["B58"]
    assert table["B273"] == table["B2707"]
    assert perftable.type_perf("B58") == perftable.type_perf("BE58")
    assert perftable.traffic_performance("G2CA").approach_kt == \
        perftable.traffic_performance("CBRI").approach_kt


def test_traffic_performance_carries_the_typical_level():
    from meridianatc.atc.perftable import traffic_performance
    assert traffic_performance("CONC").cruise_ft == 51000.0
    assert traffic_performance("A320").cruise_ft == 36000.0


def test_long_leg_files_the_types_own_level_not_the_airliner_ladder():
    """A Concorde across the Atlantic is FL510, a Citation X FL410 --
    never the generic ladder's top, and a C172 never files 11,000."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight._is_helicopter = False
    flight._perf = SimpleNamespace(ceiling_ft=0.0)
    flight.get_state = lambda: SimpleNamespace(
        pressurization_on=True, engine_type=1,
        service_ceiling_ft=0.0, design_cruise_alt_ft=0.0)
    origin = SimpleNamespace(lat=43.0, lon=-8.0)
    destination = SimpleNamespace(lat=44.0, lon=-7.0)

    flight.state.aircraft_type = "CONC"
    assert flight._cruise_altitude(origin, destination, 3000.0, True) >= 50000
    flight.state.aircraft_type = "B2707"
    assert flight._cruise_altitude(origin, destination, 3000.0, True) >= 60000
    flight.state.aircraft_type = "C56X"
    level = flight._cruise_altitude(origin, destination, 1200.0, True)
    assert 39000 <= level <= 43000
    flight.state.aircraft_type = "C172"
    level = flight._cruise_altitude(origin, destination, 3000.0, True)
    assert level <= 8000


def test_ifr_rotorcraft_file_ifr():
    """An IFR-equipped helicopter is still an IFR flight: low level does
    not mean VFR, and the S76-class automation answers vectors and levels."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.state.aircraft_type = "S76"
    flight._is_helicopter = True
    flight._perf = SimpleNamespace(ceiling_ft=0.0)
    flight.get_state = lambda: SimpleNamespace(
        pressurization_on=False, engine_type=1,
        service_ceiling_ft=0.0, design_cruise_alt_ft=0.0)
    origin = SimpleNamespace(ident="LEST", name="Santiago", lat=43.0, lon=-8.0)
    destination = SimpleNamespace(ident="LECO", name="A Coruna", lat=44.0, lon=-7.0)
    plan = flight._create_flight_plan(origin, destination)
    assert plan["ifr"] is True
    assert plan["cruise_altitude_ft"] <= 5000


def test_short_legs_scale_down_proportionally():
    """Nobody climbs to the cruise level for a twenty-minute hop: the
    short-leg filing sits well under the type's long-leg level."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight._is_helicopter = False
    flight._perf = SimpleNamespace(ceiling_ft=0.0)
    flight.get_state = lambda: SimpleNamespace(
        pressurization_on=True, engine_type=1,
        service_ceiling_ft=0.0, design_cruise_alt_ft=0.0)
    origin = SimpleNamespace(lat=43.0, lon=-8.0)
    destination = SimpleNamespace(lat=44.0, lon=-7.0)

    flight.state.aircraft_type = "A320"
    short = flight._cruise_altitude(origin, destination, 150.0, True)
    long_ = flight._cruise_altitude(origin, destination, 2000.0, True)
    assert short < long_
    assert short <= 20000


def test_chain_rvsm_answer_uses_the_shared_pressurization_model(monkeypatch):
    """The planner must not fall back to treating every airframe as RVSM
    capable because its old private helper was renamed away."""
    from meridianatc.atc import atmosphere
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight._is_helicopter = False
    flight._perf = SimpleNamespace(ceiling_ft=0.0)
    flight.get_state = lambda: SimpleNamespace(
        engine_type=-1, service_ceiling_ft=0.0, design_cruise_alt_ft=0.0)
    origin = SimpleNamespace(lat=43.0, lon=-8.0)
    destination = SimpleNamespace(lat=44.0, lon=-7.0)
    seen = {}
    real = atmosphere.valid_ifr_level

    def capture(feet, **kwargs):
        seen["rvsm"] = kwargs.get("rvsm_capable")
        return real(feet, **kwargs)

    monkeypatch.setattr(atmosphere, "valid_ifr_level", capture)
    flight.state.aircraft_type = "SH33"
    flight._cruise_altitude(origin, destination, 500.0, True)
    assert seen["rvsm"] is False
    flight.state.aircraft_type = "B739"
    flight._cruise_altitude(origin, destination, 500.0, True)
    assert seen["rvsm"] is True
