# MSFS 2020 & 2024 Integration Package

The `msfs/package` Community package ships:

1. **In-Game Toolbar Panel** (`InGamePanels/` + `html_ui/InGamePanels/WilcoATC/`, registered via `wilcoatc.spb`; source rebrand descriptor in `source/meridianatc.xml` with `ICON_TOOLBAR_MERIDIANATC.svg`).
   - Strict ES5 + Coherent GT-safe CSS (no `gap:` / `fetch`).
   - Fetches canonical quick replies from `GET /api/phrases`, renders COM1/COM2/ATIS/SQK status badges, CPDLC alert bar (WILCO / ROGER / UNABLE), and a 40-line scrollable transcript.
2. **MSFS 2024 EFB App** (`html_ui/EFB/MeridianATC/MeridianEfb.html` + `efb_manifest.json`).
   - Shares `/api/state`, `/api/transcript`, `/api/frequencies`, `/api/phrases`, `/api/cpdlc`, and `/api/say`.
3. **Standalone WASM Bridge** (`modules/MeridianATC.wasm`, built from `msfs/wasm/MeridianATC.cpp`).
   - Exposes `MeridianATC.Command` / `MeridianATC.Response` SimConnect ClientData areas for RPN execution (`execute_calculator_code`), `L:`/`H:`/`B:` interaction, and 8.33 kHz standby COM tuning (`COM1_STBY_HZ:` / `COM2_STBY_HZ:`).
   - Stays MSFS 2020-compatible by never importing the 2024-only Planned Route API.
4. **MSFS 2024 Planned Route Module** (`modules/MeridianATCRoute.wasm`, built from `msfs/wasm/MeridianATCRoute.cpp`).
   - Reads the live world-map/EFB route through `fsPlannedRouteGetEfbRoute()` rather than requiring a saved `.pln`.
   - Answers `ROUTE` commands on `MeridianATC.RouteCommand` with an 8 KiB snapshot on `MeridianATC.Route`; MSFS 2020 installations simply continue through the legacy `.pln` readback.

## Installing

```powershell
python msfs/install_panel.py
```

`meridianatc/msfs_panel.py` copies `msfs/package` into every MSFS 2020/2024 `Community` folder discovered from `UserCfg.opt`, optionally patches `var PORT = <toolbar.port>;`, and writes an exact `layout.json`.
