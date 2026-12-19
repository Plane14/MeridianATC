"""Wire-level tests for the X-Plane Web API fallback transport."""

from __future__ import annotations

import asyncio
import base64
import socket
import threading
import time

import pytest

pytest.importorskip("fastapi")
pytest.importorskip("uvicorn")
from fastapi import Request, WebSocket


class FakeXPlaneWebAPI:
    def __init__(self):
        from fastapi import FastAPI

        self.app = FastAPI()
        self.writes = []
        self.activations = []
        self.subscriptions = []
        self.datarefs = {
            "sim/flightmodel/position/latitude": 1,
            "sim/flightmodel/position/longitude": 2,
            "sim/flightmodel/failures/onground_any": 3,
            "sim/aircraft/view/acf_ICAO": 4,
            "sim/cockpit2/controls/parking_brake_ratio": 5,
            "sim/operation/override/override_joystick_pitch": 6,
        }
        self.values = {
            1: 47.25,
            2: 8.75,
            3: 1,
            4: base64.b64encode(b"C172\0" + bytes(34)).decode("ascii"),
            5: 0.0,
            6: 1.0,
        }
        self.commands = {"sim/ground_ops/pushback_straight": 90}

        @self.app.get("/api/capabilities")
        def capabilities():
            return {"api": {"versions": ["v1", "v2", "v3"]},
                    "x-plane": {"version": "12.4.0"}}

        @self.app.get("/api/v3/datarefs")
        def datarefs(request: Request, start: int = 0, limit: int = 1000,
                     fields: str = "all"):
            rows = [{"id": ident, "name": name, "value_type": "float"}
                    for name, ident in sorted(self.datarefs.items(),
                                              key=lambda item: item[1])]
            name_filter = request.query_params.get("filter[name]")
            if name_filter:
                rows = [row for row in rows if name_filter in row["name"]]
            return {"data": rows[start:start + limit]}

        @self.app.patch("/api/v3/datarefs/{ident}/value")
        async def write_dataref(ident: int, request: Request):
            body = await request.json()
            index = request.query_params.get("index")
            self.writes.append((ident, body.get("data"), index))
            self.values[ident] = body.get("data")
            return {}

        @self.app.get("/api/v3/commands")
        def commands():
            rows = [{"id": ident, "name": name, "description": name}
                    for name, ident in self.commands.items()]
            return {"data": rows}

        @self.app.post("/api/v3/command/{ident}/activate")
        async def activate(ident: int, request: Request):
            body = await request.json()
            self.activations.append((ident, body.get("duration")))
            return {}

        @self.app.websocket("/api/v3")
        async def stream(websocket: WebSocket):
            await websocket.accept()
            sender = None
            try:
                while True:
                    request = await websocket.receive_json()
                    if request.get("type") != "dataref_subscribe_values":
                        continue
                    selections = request.get("params", {}).get("datarefs", [])
                    ids = [int(row["id"]) for row in selections]
                    self.subscriptions.append(ids)
                    if sender is None:
                        sender = asyncio.create_task(self._send_values(websocket))
                    await websocket.send_json({"type": "result", "req_id": request.get("req_id"),
                                               "success": True})
            except Exception:
                pass
            finally:
                if sender is not None:
                    sender.cancel()

    async def _send_values(self, websocket):
        while True:
            await websocket.send_json({
                "type": "dataref_update_values",
                "data": {str(ident): value for ident, value in self.values.items()},
            })
            await asyncio.sleep(.03)

    def start(self):
        import uvicorn

        probe = socket.socket()
        probe.bind(("127.0.0.1", 0))
        self.port = probe.getsockname()[1]
        probe.close()
        config = uvicorn.Config(self.app, host="127.0.0.1", port=self.port,
                                log_level="error", access_log=False)
        self.server = uvicorn.Server(config)
        self.thread = threading.Thread(target=self.server.run, daemon=True)
        self.thread.start()
        deadline = time.monotonic() + 5
        while not self.server.started and time.monotonic() < deadline:
            time.sleep(.02)
        if not self.server.started:
            raise RuntimeError("fake X-Plane Web API did not start")
        return self

    def stop(self):
        self.server.should_exit = True
        self.thread.join(timeout=3)


@pytest.fixture()
def fake_xplane_web():
    server = FakeXPlaneWebAPI().start()
    try:
        yield server
    finally:
        server.stop()


def test_web_api_streams_the_same_state_model(fake_xplane_web):
    from meridianatc.sim.xpweb import XPlaneWebSource

    source = XPlaneWebSource(port=1, web_port=fake_xplane_web.port,
                             timeout_s=1.0, disconnect_s=.5)
    try:
        assert source.connect()
        state = source.read()
        assert state.connected
        assert state.latitude == pytest.approx(47.25)
        assert state.longitude == pytest.approx(8.75)
        assert state.on_ground is True
        assert state.type_code == "C172"
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            flat = [ident for chunk in fake_xplane_web.subscriptions for ident in chunk]
            if set(flat) >= {1, 2, 3, 4, 5}:
                break
            time.sleep(.01)
        assert set(flat) >= {1, 2, 3, 4, 5}
    finally:
        source.close()


def test_web_api_writes_datarefs_and_activates_commands(fake_xplane_web):
    from meridianatc.sim.xpweb import XPlaneWebSource

    source = XPlaneWebSource(port=1, web_port=fake_xplane_web.port,
                             timeout_s=1.0, disconnect_s=.5)
    try:
        assert source.connect()
        assert source.set_variable("BRAKE PARKING POSITION", 1)
        assert source._dref("sim/operation/override/override_joystick_pitch", 1)
        assert source.pushback()
        deadline = time.monotonic() + 1
        while not fake_xplane_web.writes and time.monotonic() < deadline:
            time.sleep(.01)
        assert (5, 1.0, None) in fake_xplane_web.writes
        assert (90, 0) in fake_xplane_web.activations
    finally:
        source.close()
    assert (6, 0.0, None) in fake_xplane_web.writes


def test_open_source_uses_web_api_after_udp_failure(fake_xplane_web, monkeypatch):
    from meridianatc.sim import source as source_module
    from meridianatc.sim.xplane import XPlaneSource

    monkeypatch.setattr(XPlaneSource, "connect", lambda self: False)
    found = source_module.open_source(simulator="xplane", xplane_port=1,
                                      xplane_web_port=fake_xplane_web.port)
    try:
        assert type(found).__name__ == "XPlaneWebSource"
        assert found.read().connected
    finally:
        found.close()


def test_web_api_encode_value_respects_int_and_float_types():
    from meridianatc.sim.xpweb import XPlaneWebSource

    src = XPlaneWebSource()
    src._dataref_types = {"a": "int", "b": "int_array", "c": "float", "d": "float_array"}
    assert src._encode_value("a", 1.7) == 2
    assert src._encode_value("b", 0.0) == 0
    assert src._encode_value("c", 1) == 1.0
    assert src._encode_value("d", 2) == 2.0


def test_web_api_override_release_stops_rebroadcasting_its_channels():
    from meridianatc.sim.xpweb import XPlaneWebSource

    src = XPlaneWebSource()
    src._dataref_ids = {"sim/joystick/yoke_heading_ratio": 1,
                        "sim/flightmodel2/controls/heading_ratio": 2,
                        "sim/joystick/yoke_pitch_ratio": 3}
    src._sticky_thread = type("Alive", (), {"is_alive": lambda self: True})()
    src._stick(1, None, 0.4, "sim/joystick/yoke_heading_ratio")
    src._stick(2, None, 0.4, "sim/flightmodel2/controls/heading_ratio")
    src._stick(3, None, 0.1, "sim/joystick/yoke_pitch_ratio")
    src._stick(9, None, 1, "sim/operation/override/override_joystick_heading")
    assert (1, None) in src._sticky
    assert (2, None) in src._sticky
    src._stick(9, None, 0, "sim/operation/override/override_joystick_heading")
    assert (1, None) not in src._sticky
    assert (2, None) not in src._sticky
    assert (3, None) in src._sticky
    assert (9, None) not in src._sticky
