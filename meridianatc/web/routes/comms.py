"""Communications routes: PTT, say, transcript, history, CPDLC, tuning, squawk, ATIS."""

from __future__ import annotations

from ._shared import (
    Engine,
    FastAPI,
    as_written,
    asyncio,
    capabilities,
    log,
)


def register(app: FastAPI, engine: Engine) -> None:
    """Register comms, tuning, CPDLC, and transcript endpoints."""
    @app.get("/api/transcript")
    async def transcript(limit: int = 40) -> dict:
        """What has been said on the radio, newest last.

        For the panel inside the simulator, which polls rather than holding a
        connection open. The window on this machine is fed the same
        transmissions as they happen, over the socket, and does not use this.
        """
        transcript_lock = getattr(engine, "_transcript_lock", None)
        if transcript_lock is None:
            entries = list(engine.transcript)
        else:
            with transcript_lock:
                entries = list(engine.transcript)
        kept = entries[-max(1, min(limit, 200)):]
        return {"transmissions": kept}

    @app.get("/api/history")
    async def history(limit: int = 50, session: int = 0) -> dict:
        """Past flights and their transcripts, from the history database.

        Without ``session`` this is the session list, newest first; with it,
        that flight's exchanges in the order they happened.
        """
        store = getattr(engine, "history", None)
        if store is None:
            return {"sessions": [], "transcript": []}
        if not session:
            return {"sessions": [
                {"id": s.id, "started_at": s.started_at,
                 "ended_at": s.ended_at, "departure": s.departure,
                 "destination": s.destination, "callsign": s.callsign,
                 "aircraft": s.aircraft, "rules": s.rules}
                for s in store.sessions(limit=max(1, min(limit, 200)))]}
        return {"transcript": [
            {"id": t.id, "at": t.at, "who": t.who, "station": t.station,
             "text": t.text, "intent": t.intent}
            for t in store.transcript(session, limit=500)]}


    @app.post("/api/cpdlc/request")
    async def cpdlc_request(payload: dict) -> dict:
        """Type a downlink request on the data link rather than the radio."""
        raw_text = payload.get("text")
        if not isinstance(raw_text, str):
            return {"ok": False, "error": "invalid text"}
        text = raw_text.strip()
        if not text:
            return {"ok": False}
        ok = await asyncio.to_thread(engine.cpdlc_request, text)
        return {"ok": ok, "cpdlc": engine.cpdlc_view()}

    @app.post("/api/cpdlc")
    async def cpdlc_answer(payload: dict) -> dict:
        """The pilot's downlink: WILCO, UNABLE or ROGER on the open uplink."""
        answer = str((payload or {}).get("answer") or "").strip().lower()
        ok = await asyncio.to_thread(engine.cpdlc_respond, answer)
        return {"ok": ok, "cpdlc": engine.cpdlc_view()}


    @app.post("/api/ptt/{action}")
    async def ptt(action: str) -> dict:
        """Key the microphone on the machine running the engine."""
        if action == "start":
            await asyncio.to_thread(engine.begin_transmission)
        elif action == "stop":
            await asyncio.to_thread(engine.end_transmission)
        else:
            return {"ok": False, "error": "expected start or stop"}
        return {"ok": True, "recording": engine.microphone.recording}

    @app.post("/api/say")
    async def say(payload: dict) -> dict:
        """Type a transmission instead of speaking it."""
        raw_text = payload.get("text")
        if not isinstance(raw_text, str):
            return {"ok": False, "error": "invalid text"}
        text = raw_text.strip()
        if not text:
            return {"ok": False}
        language = payload.get("language") or None
        engine.emit("pilot", text, radio=f"com{engine._radio_talk}")
        try:
            await asyncio.to_thread(engine.handle_text, text, language)
        except Exception as exc:
            log.warning("typed transmission failed: %s", exc, exc_info=True)
            return {"ok": False, "error": str(exc)}
        return {"ok": True}

    @app.post("/api/tune")
    async def tune(payload: dict) -> dict:
        """Tune a frequency here, and in the aeroplane.

        Both, always. The panel is a radio the pilot is allowed to use, so
        picking a station on the Frequencies screen sets COM1 in the
        simulator through the same event the knob in the cockpit sends.
        """
        try:
            mhz = float(payload.get("mhz"))
        except (TypeError, ValueError):
            return {"ok": False, "error": "bad frequency"}
        standby = bool(payload.get("standby"))
        raw_radio = (payload or {}).get("radio")
        try:
            radio = 1 if raw_radio is None else int(raw_radio)
        except (TypeError, ValueError):
            return {"ok": False, "error": "radio must be 1 or 2"}
        if radio not in (1, 2):
            return {"ok": False, "error": "radio must be 1 or 2"}

        ok, why = await asyncio.to_thread(
            engine.set_radio, mhz, radio=radio, standby=standby)
        if not ok:
            return {"ok": False, "error": why}
        # Whether the aircraft's own radio moved, rather than only this
        # program's idea of it. A stand-in source reports itself connected --
        # it is, there is a state to read -- so asking it that question gets
        # a yes that means nothing.
        in_sim = capabilities(engine.state.source).live and engine.state.connected
        if radio == 1 and not standby:
            station = await asyncio.to_thread(engine.tune, mhz)
            return {"ok": True, "station": station.callsign if station else "",
                    "in_simulator": in_sim}
        if radio == 2 and not standby:
            # The listen-only radio resolves its station the same way, so the
            # panel can show who is on COM2 without asking. Under the text
            # lock: the engine's own COM2 bookkeeping writes the same pair.
            def _retune_com2() -> str:
                with engine._text_lock:
                    engine.station2 = engine._resolve_com2(engine.state)
                    engine._last_com2 = engine.state.com2_active or 0.0
                    return engine.station2.callsign if engine.station2 else ""

            station2 = await asyncio.to_thread(_retune_com2)
            return {"ok": True, "station": station2, "in_simulator": in_sim}
        return {"ok": True, "station": "", "in_simulator": in_sim}

    @app.post("/api/swap")
    async def swap(payload: dict) -> dict:
        """Swap active and standby, in the aeroplane as well as here."""
        raw_radio = (payload or {}).get("radio")
        try:
            radio = 1 if raw_radio is None else int(raw_radio)
        except (TypeError, ValueError):
            return {"ok": False, "error": "radio must be 1 or 2"}
        if radio not in (1, 2):
            return {"ok": False, "error": "radio must be 1 or 2"}
        ok, why = await asyncio.to_thread(engine.swap_radio, radio)
        if not ok:
            return {"ok": False, "error": why}
        if radio == 1:
            station = await asyncio.to_thread(
                engine.tune, engine.state.com1_active)
            return {"ok": True, "station": station.callsign if station else ""}
        if radio == 2:
            def _refresh_com2() -> str:
                with engine._text_lock:
                    engine.station2 = engine._resolve_com2(engine.state)
                    engine._last_com2 = engine.state.com2_active or 0.0
                    return engine.station2.callsign if engine.station2 else ""

            station2 = await asyncio.to_thread(_refresh_com2)
            return {"ok": True, "station": station2}
        return {"ok": True, "station": ""}

    @app.post("/api/talk_radio")
    async def talk_radio(payload: dict) -> dict:
        """The radio the next transmission goes out on: COM1 or COM2."""
        raw_radio = (payload or {}).get("radio")
        try:
            radio = 1 if raw_radio is None else int(raw_radio)
        except (TypeError, ValueError):
            return {"ok": False, "error": "radio must be 1 or 2"}
        if radio not in (1, 2):
            return {"ok": False, "error": "radio must be 1 or 2"}
        engine._radio_talk = radio
        engine.emit("info", f"Transmitting on COM{radio}.",
                    key=f"log.com{radio}_tx")
        return {"ok": True, "radio": radio}

    @app.post("/api/squawk")
    async def squawk(payload: dict) -> dict:
        """Dial a transponder code into the aircraft."""
        ok, why = await asyncio.to_thread(
            engine.set_squawk, str((payload or {}).get("code") or ""))
        return {"ok": ok, "error": "" if ok else why}


    @app.post("/api/atis")
    async def atis(payload: dict) -> dict:
        ident = (payload.get("ident") or "").upper() or None
        language = payload.get("language") or None
        report = await asyncio.to_thread(engine.play_atis, ident, language)
        if report is None:
            return {"ok": False}
        return {"ok": True, "letter": report.letter,
                "text": as_written(report.text)}

