# Architecture

```
MSFS 2024 ──SimConnect──> meridianatc/sim ──> meridianatc/engine.py
X-Plane 12 ──UDP RREF/Web API──> ↑
                                │                    │
                navdata db (SQLite)          atc/* deterministic engine
                                │                    │ approved text
                                ▼                    ▼
                web/server.py (FastAPI)      llm/* (opt-in, validated)
                     │  REST + /ws                  │
        ┌────────────┴───────────────┐              │
        ▼                            ▼              ▼
  webview panel (pywebview)   desktop/ WPF shell   audio/* (STT→intent,
                                              TTS←phraseology)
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

Invented traffic uses interchangeable render backends: `SimTraffic` drives
MSFS AI objects; `XPlaneTraffic` sends full JSON snapshots over localhost UDP
49010 to the native `xplane/plugin` XPMP2 renderer. Only plugin-confirmed
`drawn` IDs count as spawned. Missing plugins/models leave traffic radio-only.
The state link (UDP 49000, or Web API 8086 fallback) is independent of this optional renderer. MSFS-only
GSX/facility/LVAR features are guarded; native X-Plane TCAS contact import is
not implemented (identity/deduplication is unresolved).

`meridianatc/xplane_plugin.py` discovers Laminar's official install lists,
locates bundled or developer-built native payloads, and installs/uninstalls
without overwriting user INI/CSL data. CLI and installer share this module;
doctor probes RREF and plugin hello separately. CMake produces a version
manifest beside each plugin; older payloads without it report version unknown.
The PyInstaller spec and Windows build include a native payload only when
built, and both installer formats carry it with the app.

| Path | What it is |
| --- | --- |
| `meridianatc/engine.py` | the situation loop, radio state, session orchestration |
| `meridianatc/atc/` | phraseology, intents, sessions, ground/departure/arrival, checklists, crew, autonomous flight, guidance, continuous, surface, trainer |
| `meridianatc/audio/` | Whisper STT, Supertonic/Piper/Chatterbox TTS, radio effects, PTT |
| `meridianatc/integrations/` | SimConnect, GSX, FSLTL, SimBrief, Deepgram, network, LVARs |
| `meridianatc/llm/` | providers, understanding, opt-in phrasing renderer |
| `meridianatc/navdata/` | the worldwide frequency/airport/airspace database |
| `meridianatc/security/` | DPAPI secrets, endpoint policy, log redaction |
| `meridianatc/web/` | the FastAPI server + translated panel UI |
| `desktop/` | the .NET 10 WPF shell: a client of the local API, nothing more |
| `prompts/` | StormATC's prompt set, shipped for the renderer/intent parser |
| `tests/` | pytest suite for the merged ports |
| `tools/` | data converters (checklists, etc.) |
