"""The panel's typed flight-plan editor."""

from types import SimpleNamespace

from meridianatc.atc.route import Route, RouteFix, editable_string
from meridianatc.engine.session_mgr import SessionMixin


def _resolve(ident, _region="", _kind=""):
    places = {
        "ELLX": (49.6266, 6.2115),
        "EDRB": (49.9481, 6.5650),
        "DIK": (49.6000, 6.4000),
        "GTQ": (49.7000, 6.3000),
    }
    return places.get(ident.upper())


class _Owner(SessionMixin):
    def _route_resolver(self):
        return _resolve

    def use_route(self, route):
        self.route = route

    def begin_session(self):
        pass


def _owner():
    owner = _Owner()
    owner.config = SimpleNamespace(flight=SimpleNamespace(
        departure="", destination="", cruise_altitude_ft=0))
    owner.brain = SimpleNamespace(plan_runways={})
    owner.session = None
    owner.route = None
    return owner


def test_typed_route_loads_between_the_airports():
    owner = _owner()
    described = SessionMixin.load_route_string(
        owner, "DIK DCT GTQ", "ELLX", "EDRB", 4500)
    assert described == "ELLX DIK GTQ EDRB"
    assert owner.config.flight.departure == "ELLX"
    assert owner.config.flight.destination == "EDRB"
    assert owner.config.flight.cruise_altitude_ft == 4500
    assert [f.ident for f in owner.route.fixes] == [
        "ELLX", "DIK", "GTQ", "EDRB"]


def test_blank_typed_route_files_direct_not_a_stale_plan():
    owner = _owner()
    SessionMixin.load_route_string(owner, "", "ELLX", "EDRB", 4500)
    assert [f.ident for f in owner.route.fixes] == ["ELLX", "EDRB"]


def test_typed_route_serializes_back_in_the_same_form():
    owner = _owner()
    SessionMixin.load_route_string(owner, "DIK DCT GTQ", "ELLX", "EDRB", 4500)
    assert editable_string(owner.route) == "DIK DCT GTQ"


def test_editable_string_round_trips_the_editable_parts():
    route = Route(
        fixes=(
            RouteFix("LPPR", 41.2, -8.6, kind="apt"),
            RouteFix("SIDFIX", 41.3, -8.7, stage="CLB", on_procedure=True),
            RouteFix("INBOM", 41.0, -8.0, via="UN852"),
            RouteFix("XAMTA", 39.0, -9.0),
            RouteFix("LPPT", 38.7, -9.1, kind="apt"),
        ),
        origin="LPPR", destination="LPPT", sid="PORTO1A",
        star="XAMTA3B")
    assert editable_string(route) == (
        "PORTO1A SIDFIX UN852 INBOM DCT XAMTA XAMTA3B")
