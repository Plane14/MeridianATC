# Architecture

```
MSFS 2020/2024 ──SimConnect/WASM──> meridianatc/sim ──> meridianatc/engine/
X-Plane 12     ──RREF/Web API/v0.3.0──> ↑                    │
                                        │                    ▼
                        navdata db (SQLite)          atc/* deterministic engine
                                        │                    │ approved text
                                        ▼                    ▼
                     web/server.py + web/routes/     llm/* (opt-in, grounded)
                              │ REST + /ws                   │
         ┌────────────────────┼──────────────────┐           ▼
         ▼                    ▼                  ▼       audio/* (STT→intent,
  web/static/ + js/    MSFS Panel & EFB    desktop/ WPF    TTS←phraseology,
   (pywebview SPA)     (strict ES5/COUI)      shell       text-only fallback)
```

## The rule

* **The simulator is the physical truth.** State comes from SimConnect (MSFS)
  or X-Plane's built-in UDP RREF subscriptions, with the 12.1.1+ local Web
  API as the fallback when UDP input is blocked. Auto selection tries MSFS first.
* **The deterministic engine decides what is permitted.** Phraseology,
  clearances, frequencies, runways, separation — all fixed rules and
  fixed templates.
* **A language model may only listen or rephrase.** `llm/understanding`
  classifies pilot transmissions the rules could not place;
  `llm/rendering` rephrases engine-approved text with every fact token
  validated against the approved wording. Either can be absent entirely.

## Runtime lanes

The engine runs three cooperating lanes after startup:

* **Telemetry** (`MeridianATC-telemetry`) owns simulator reads and publishes
  one whole immutable `AircraftState` snapshot at a time. A slow SimConnect
  round trip therefore cannot hold up ATC radio work or aircraft control.
* **Controls** (`MeridianATC-controls`) owns the First Officer at a 20 Hz
  cadence. Rotorcraft axes, stall recovery, engine/weather watches and the
  fixed-wing phase machine are serialized by the FO's control lock; engage,
  disengage, handoff and session replacement cannot interleave with a tick.
* **Situation** (`MeridianATC-situation`) remains the ATC sequencer. It
  consumes the newest published snapshot, compares it with the last snapshot
  the sequencer itself consumed, and does not perform a blocking live-sim
  read of its own.

Simulator-source I/O is serialized per connection (MSFS SimConnect, X-Plane
UDP/Web API, manual and replay sources), so telemetry reads cannot interleave with
radio, axis or flight-plan writes. Operator radio writes optimistically
publish replacement snapshots rather than mutating state other lanes are
already reading. Continuous axis demands are slewed by elapsed time rather
than by tick count, preserving the validated control rates independent of
cadence.

## Layout

Invented and live traffic use interchangeable render backends: `SimTraffic` drives
MSFS AI objects; `XPlaneTraffic` sends JSON snapshots (or chunked v2 packets) over
localhost UDP (default 49010) to the modular C++17 `MeridianATC-XP v0.3.0` plugin
(`xplane/plugin/src/`: `TelemetryBridge`, `TcasObserver`, `FmsWeatherGround`,
`TrafficRenderer`, `CockpitWindow`). `MeridianATC-XP v0.3.0` adds 10 Hz ownship
telemetry, fast dataref/command writes, live TCAS target observation (`xpobserved.py`),
`XPLMLoadFMSFlightPlan`, `XPLMGetWeatherAtLocation`, BetterPushback/openSAM/jetway ops,
expanded CSL discovery, cached terrain probes, XPMP2 spoiler/reverser/touchdown/contrail
animations, and a Vulkan/Metal-safe `XPLMCreateWindowEx` cockpit overlay (zero raw OpenGL).
On MSFS 2020/2024, `MeridianWasmBridge` pairs with `msfs/package/modules/MeridianATC.wasm`
(built with the MSFS 2024 SDK) for RPN/`L:`/`H:` execution and 8.33 kHz standby COM tuning,
alongside the strict-ES5 toolbar panel and MSFS 2024 EFB tablet app fed by `GET /api/phrases`.

| Path | What it is |
| --- | --- |
| `meridianatc/engine/` | modular situation loop (`core`, `setup`, `situation`, `traffic_bridge`, `ground_service`, `watch_runner`, `handoff_cpdlc`, `weather_service`) |
| `meridianatc/atc/` | deterministic ATC (`controller/`, `traffic/`, `autonomous/`, `crew/`, phraseology, intents, navdata, checklists) |
| `meridianatc/audio/` | Whisper STT, Supertonic/Piper/Chatterbox TTS, radio effects, PTT, text-only fallback on missing voices |
| `meridianatc/integrations/` | SimConnect, `MeridianWasmBridge` (`lvars`), GSX, FSLTL, SimBrief, Deepgram, X-Plane plugin/TCAS/ground |
| `meridianatc/sim/adapters/` | aircraft-specific avionics adapters (e.g. Concorde) separated from core autopilot |
| `meridianatc/llm/` | providers (Anthropic/Ollama/OpenAI-compat), grounded slot understanding, safety-validated phrasing renderer, bounded advisor pool |
| `meridianatc/web/` | FastAPI (`server.py` + `routes/`) and browser-native UI (`static/js/{phrases,api,cpdlc}.js` + `app.js`) |
| `meridianatc/navdata/` | worldwide SQLite airport, runway, CIFP procedure, frequency, and airspace database |
| `meridianatc/security/` | DPAPI secrets, endpoint policy, log redaction |
| `meridianatc/web/` | the FastAPI server + translated panel UI |
| `desktop/` | the .NET 10 WPF shell: a client of the local API, nothing more |
| `prompts/` | StormATC's prompt set, shipped for the renderer/intent parser |
| `tests/` | pytest suite for the merged ports |
| `tools/` | data converters (checklists, etc.) |
