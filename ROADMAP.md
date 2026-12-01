# Roadmap

## Done in this merge

- WilcoATC engine + StormATC feature set in one Python package
- Deepgram STT/TTS (opt-in, endpoint-pinned)
- OpenAI-compatible LLM providers (OpenRouter, OpenAI, Groq, DeepSeek, custom)
- Opt-in phrasing renderer with fact validation
- Voice trainer (keyterms + corrections, no audio stored)
- Continuous flights / Mission Builder
- Guidance advisor (non-authoritative next-call hints)
- SQLite session/transcript history + `/api/history`
- DPAPI secrets, endpoint allow-list, log redaction, offline mode, cloud consent
- Surface-training indicators on the airport taxi graph
- 66 converted checklists + StormATC prompt files
- .NET 10 WPF shell (10 screens) + xunit tests
- pytest suite, ruff, CI, Inno installer script
- X-Plane 12 UDP aircraft-state/radio link and automatic/explicit simulator selection
- Native MeridianATC-XP XPMP2 traffic renderer and Python snapshot/status backend
- X-Plane plugin discovery, preserving install/uninstall CLI, Windows setup option,
  optional native payload packaging, and doctor installation/UDP/CSL checks
- X-Plane AP-level FO assistance through standard commands/datarefs (airborne fixed-wing only)
- X-Plane 12.1.1+ Web API fallback for telemetry/radios/controls when UDP input is blocked
- FAA-correct reclearance after a tower runway change: "change to runway …, runway … cleared to land"
- Wrong-runway final alignment detection with the FAA 3-10-5 go-around warning
- Complete zero-mixin modularization (all 75 `x_*.py` mixins decomposed into cohesive packages across `engine/`, `atc/`, `cli_cmds/`, `sim/adapters/`, and `web/routes/` + `web/static/js/`)
- `MeridianATC-XP v0.3.0`: modular C++17 plugin, protocol v2 + chunked UDP, 10 Hz telemetry + `set_dref`/`cmd`, TCAS observer, `XPLMLoadFMSFlightPlan`, `XPLMGetWeatherAtLocation`, BetterPushback/openSAM/jetway, full XPMP2 animations + cached terrain probes, Vulkan/Metal-safe `XPLMCreateWindowEx` cockpit overlay (zero OpenGL)
- MSFS 2020/2024 parity: `MeridianATC.wasm` module + `MeridianWasmBridge` (RPN + 8.33 kHz standby COM), strict-ES5 modernized panel + CPDLC banner, MSFS 2024 EFB tablet app, unified `GET /api/phrases`, configurable port install/WPF support
- Grounded LLM slot preservation, safety-validated phrasing renderer, bounded advisor thread pool, and text-only graceful startup when local TTS voices are absent

## Next

- Rebuild MSFS toolbar `.spb` via DevMode / `fspackagetool` using `msfs/source/meridianatc.xml` when simulator session allows
- Live-flight tuning of XP12 TCAS target deduplication, AP assistance across third-party study add-ons, and MSFS 2024 EFB in-cockpit QA
- Package macOS universal `MeridianATC.xpl` and Inno installer artifacts in CI
