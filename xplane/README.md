# MeridianATC-XP (X-Plane 12)

A native, main-thread XPMP2 renderer for MeridianATC's invented traffic. This
plugin does not generate traffic. MeridianATC's Python `XPlaneTraffic` sender
automatically attaches when the aircraft-state source is X-Plane; XPlaneSource
reads the user's aircraft independently. Configure the traffic plugin host/port
under traffic settings (defaults `127.0.0.1:49020`). The source's UDP port 49000
is independent. Without a plugin response or usable CSL models, invented traffic
is not confirmed into the controller's picture. Existing radio-only/refusal
behavior is retained. The Python sender reports drawing only after status lists
the callsign in `drawn`; it does not expose MSFS object IDs, doors or LOD swaps.

Over the same channel the plugin also places the follow-me car, draws the
cleared taxi route on X-Plane's own map (`XPLMMap` markings layer), and
answers METAR requests with `XPLMGetMETARForAirport` -- the report the
simulator itself downloaded, for the ATIS.

### Native fleet renderer (optional)

The traffic setting "How X-Plane draws the traffic" offers a second
renderer: instead of XPMP2/CSL instances the plugin acquires the
simulator's AI-plane slots, loads a default-fleet `.acf` into each
(type-matched: airliners to the 737, props to the Skyhawk/King Air,
rotorcraft to the S-76/R22), and holds `override_plane_ai_autopilot` so
X-Plane's own flight model flies them. MeridianATC's `XPNativeTraffic`
then steers each slot through the `sim/multiplayer/controls` datarefs
with the same PID laws the First Officer uses. No CSL packs are needed
and real rotorcraft appear, at the price of the sim's 19-plane slot cap
and generic (non-airline) liveries. The roster travels as
`{"v":1,"t":"native","ac":[{"id","slot","type"}]}`; an empty roster
releases the planes and restores the TCAS override.

## Build

Clone with `git clone --recurse-submodules`, or run `git submodule update --init
--recursive` in an existing checkout. XPMP2 is pinned to release **v3.7.0**
(`fb543f9d063e7fc61e08f9d21c6e68136606fc23`). SDK **4.3.0** headers and libraries
are vendored in `plugin/lib/SDK`. nlohmann/json **3.12.0** and its MIT licence
are in `plugin/lib`. XPMP2 sound/FMOD is enabled (`INCLUDE_FMOD_SOUND=1`), linking against XPMP2's `fmod_vc.lib` and resolving `fmod.dll` from X-Plane 12's `Resources/dlls/64/` at runtime (FMOD Core API by Firelight Technologies Pty Ltd; FMOD Studio attribution applies).
XPLM feature macros are enabled through XPLM430 for both library and plugin.

Requires CMake 3.20+, C++17, and a 64-bit compiler. On Windows use an **x64 Native
Tools Command Prompt for VS 2022** (MSVC Build Tools and Windows SDK installed):

```console
cmake -S xplane/plugin -B xplane/plugin/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build xplane/plugin/build --parallel 2
ctest --test-dir xplane/plugin/build --output-on-failure
```

On Ubuntu install `build-essential cmake libgl-dev libglu1-mesa-dev`, then run
the same commands (omit `-G Ninja` if Ninja isn't installed). On macOS install
Xcode command-line tools and CMake; add
`-DCMAKE_OSX_ARCHITECTURES="x86_64;arm64"` for a universal build. The vendored
Mac framework aliases are expanded to real files/directories so Windows ZIP
extraction cannot leave broken symlinks. Mac builds/signing are not covered by
CI. Override SDK location with `-DXPlaneSDK_DIR=/absolute/path/to/SDK` if needed.

CI builds Release on Windows/MSVC and Ubuntu/GCC, runs native protocol/motion/
socket tests, and uploads platform-specific **MeridianATC** folders. Test only:
`cmake -S xplane/plugin -B xplane/plugin/build-tests -DMERIDIAN_BUILD_PLUGIN=OFF`
then build and run CTest in that directory.

## Install / CSL models

### Simulator parity

X-Plane uses MeridianATC's **desktop or browser panel**, not the MSFS toolbar
package. State and radio controls, fuel, native pushback, weather and pause
readout use the built-in UDP link. RREF switch values also drive the first
officer's checklists: brake, gear/flaps, lights, battery/avionics, barometer,
mixture, pitot heat, fuel selector, transponder, autopilot and engine-running
state. Checklist variable names are AircraftState attributes, not arbitrary
MSFS simvars; `read_now` accepts the known MSFS read aliases as well. Derived
flap/transponder/engine values are available, but a UDP cache is not a
synchronous confirmation that a cockpit switch just moved.

Unsupported or not-yet-received checklist variables are marked unavailable;
the checklist logs them as unchecked instead of treating dataclass defaults
as simulator evidence. Rotor RPM percent and custom add-on bindings remain
unavailable. Converted checklists with empty checks remain verbal: inventing
an add-on's bindings without measurements would give false confirmation.
The generic left/right/all fuel-selector numbering differs between simulators;
the shipped checklist tests only whether it is off.

MSFS-named writes/events map through `sim/xpcontrols.py` to verified standard
X-Plane datarefs/commands: HDG/ALT/VS/IAS/Mach bugs, AP/FD/AT, NAV/LOC/APR,
flight-level change, throttle levers, flap/speedbrake handles, gear, parking
brake, batteries, avionics, lights, altimeter and engine auto-start/shutdown.
VS engagement preserves the preselected VS; the heading EX1 and speed EX1
scales are converted. FD display writes do not disengage AP servos. AT arm
does not declutch a speed-hold command that is still awaiting RREF feedback.
Toggle-like AP buttons are guarded by subscribed mode status and a one-second
pending-command window, so repeated ON/OFF requests do not blindly toggle.
No combined autopilot bitmasks, override datarefs or direct heading/altitude
mode writes are used. An unanswered mode read returns False.

**X-Plane FO flight control is full gate-to-gate autonomous flight**, as on
MSFS. Hand-flown channels write the same joystick datarefs a hardware yoke
moves (`sim/joystick/yoke_*_ratio`) behind their `sim/operation/override/*`
flags, so the FO can taxi, steer, brake, rotate, flare and go around; the
overrides are released on handoff so a returned yoke is live, not dead.
Nosewheel steering writes `tire_steer_command_deg` scaled by the model's own
`acf_nw_steerdeg1` authority, toe brakes write the left/right ratios behind
`override_toe_brakes`, and the rotorcraft cyclic/pedal channels share the
three yoke axes with collective and throttle on the engine-actuator ratios.
Starters write the per-engine `ignition_key` (spring-loaded at *starting*)
plus the matching `engage_starter_n` command; reversers toggle
`thrust_reverse_toggle`; the open-ended ground-ops pushback is let go with
`pushback_stop` on a motion clock. AP bank-limit writes pick the nearest of
the model's six `bank_angles_values` steps. Mixture, propeller, cowl-flap,
carb-heat and anti-ice levers write their `sim/cockpit2` actuator ratios,
and the cooling watch reads `ENGN_CHT_c`/`ENGN_oil_temp_c` (converted by the
`acf_*_is_C` flags) against `red_hi_CHT` or the type's published figure.

The taxi routes the FO drives come from the airport's own `apt.dat`
(`integrations/xpground.py`): the 1200-series node/edge graph, the named
taxiways, the stands and the runway rectangles, read from the loaded
scenery's files rather than invented. The same file answers the engine's
runway, threshold and comm-frequency questions -- the row-100 runway
records (numbers, endpoints, width, surface, displaced thresholds) stand
in for SimConnect's facility runways, and the 1050-series rows give the
field's ATIS/CTAF/DEL/GND/TWR/APP/DEP channels. Enroute fixes in a loaded
route resolve from the install's `earth_fix.dat`. XPLM's navigation APIs
expose airports, navaids and the FMS but no taxiway graph -- the file is
the only source, on this sim as everywhere else. Where an airport carries
no taxi network the planner falls back to its invented straight-line
route, the same answer MSFS gives at a field without facilities. The
cleared route also goes to the plugin, which draws it on X-Plane's own
map as a `XPLMMap` markings layer ("MeridianATC taxi route" in the map's
layer list), refreshed while the taxi clearance stands. The layer uses
fixed-pipeline OpenGL, so it only draws when X-Plane runs the OpenGL
graphics driver; under Vulkan or Metal the layer registers empty and a
note is logged once. Ask the plugin for a
METAR and it answers `XPLMGetMETARForAirport` -- the report the simulator
itself downloaded, which the ATIS prefers over a network fetch; where the
sim is not in real-weather mode the answer is empty and the fetch stands.

The stall watch reads the horn (`sim/flightmodel/failures/stallwarning`),
the angle of attack against the model's `acf_stall_warn_alpha`, and the
indicated speed against the book's stall figure; MSFS answers the same
watch with `STALL WARNING`, `INCIDENCE ALPHA` and `STALL ALPHA`. A
trigger held past a gust above the flare's height hands the axes to the
recovery -- autopilot off, full power, push, wings level -- and the
instruments agreeing the wing is flying again hands them back, on either
simulator.

A route loaded in X-Plane's FMS is adopted as the flight's plan: the
plugin forwards the active primary plan's entry list on the status channel
(the pilot-side plan first, the copilot-side plan when the pilot side is
empty on X-Plane 12.1+) and the engine rebuilds it as origin, enroute
fixes and destination, re-adopting it whenever the FMS's own list changes.
Each entry carries that leg's required altitude. X-Plane's v1100 flight-plan
format and XPLM entry API have no separate global cruise-altitude field.
The airliner CDU does have a VNAV `CRZ ALT` page, and X-Plane 12.4.4's own
ATC filing can put a cruise altitude in the FMS, but SDK 4.4.0 still exposes
no semantic XPLM or dataref accessor for that value. On the ground only,
MeridianATC therefore uses X-Plane's local web API when it is available: it
briefly selects the default CDU's CRZ page, reads the documented screen-text
datarefs, and returns to FPLN. The exact value then beats waypoint-altitude
inference. GNS430/530, G1000 and similar units expose no screen-text rows or
cruise page; for those, MeridianATC uses the documented `fms_fpta` /
`altitude_vnav_ft` vertical-profile outputs only as a ground-only fallback.
They are dynamic target altitudes rather than a guaranteed filed-cruise
field, so an absent or sentinel value is ignored and ordinary waypoint
inference remains the final fallback. Unsuccessful probes retry with a
backoff because avionics are often still dark when the plan first loads.
In the entry flags, `active` is the destination entry
the FMS is flying to, while `shown` is only the page the pilot is viewing.
This does not write a MeridianATC plan *into* the simulator -- load the FMS
from SimBrief or by hand first.
Custom aircraft may intercept or ignore the standard AP commands. COM
and NAV frequency and squawk writes are confirmed by subscribed RREF
read-back before they report success; other UDP sends are not execution
acknowledgements, so monitor the aircraft's instruments and be ready to
take control. These mappings have fake-peer protocol tests; the axes,
brakes, steering and engine levers were additionally verified against a
live X-Plane 12 session.

FO radio and checklist conversation remain available. GSX/LVAR
integrations, native TCAS-contact import and writing a flight plan into
the simulator are not supported.

Connection attempts run on a worker, with adoption/session changes on the
situation thread. A slow MSFS timeout or X-Plane discovery/RREF timeout cannot
stall normal situation ticks. Disconnect releases simulator integrations and
holds the last position in manual mode; reconnection retries remain bounded
to one pending attempt. Switching simulator type/host/port in settings requires
the advertised app restart. Pausing continues to update the state readout and
holds situation watchers; no live simulator pause cadence has been measured.

The app's setup wizard offers this plugin when an X-Plane 12 install is found.
Alternatively run `meridianatc xplane-plugin install`, or pass
`--to "<X-Plane root>"`. Use `--from "<built MeridianATC folder>"` for a native
CI artifact; `--check` previews targets. `xplane-plugin uninstall` removes
the native renderer, keeping `meridianatc-xp.ini` and `Resources/CSL`.
The app uninstaller does the same for installations made by its setup wizard.

Discovery follows [Laminar's install-list convention](https://developer.x-plane.com/article/how-to-programmatically-locate-x-plane-9-or-10/):
`x-plane_install_12*.txt` in `%LOCALAPPDATA%` (Windows),
`~/Library/Preferences` (macOS), or `~/.x-plane` (Linux). Each line is an
install root; stale paths without `Resources/plugins` are ignored. An explicit
path bypasses discovery. Run X-Plane once if its install list is absent.

The app looks for `xplane-plugin/MeridianATC` in its frozen resources or beside
its executable, and `xplane/plugin/build/MeridianATC` in a checkout. A valid
payload needs this platform's `.xpl` and XPMP2 resources. CMake emits
`version.json` for installed-version diagnostics. `build.ps1` and the spec
bundle an already-built payload; otherwise they warn and skip it. Inno carries
the optional payload with the engine. CSL aircraft packages are not bundled.

Aircraft state needs **none of this**: built-in UDP RREF at port **49000**
works on localhost with no Data Output checkboxes or destination settings.
RREF subscriptions request their own replies; Data Output checkboxes concern
unsolicited DATA packets instead. Leave the simulator's receive port at 49000
or match `sim.xplane_port`. This is distinct from the plugin's **49020** port.
See [the RREF subscription reference](https://xppython3.readthedocs.io/en/latest/development/udp/rref.html)
and [RREF versus DATA setup](https://flyawaysimulation.com/ask/answers/x-plane-datarefs-network-access/).
`meridianatc doctor` reports roots, installed version, RREF response, hello
response and CSL model count; it never sends a traffic snapshot or clear.

Copy the generated **whole** `xplane/plugin/build/MeridianATC` directory into
`X-Plane 12/Resources/plugins/`. Keep the layout:

```text
MeridianATC/
  win_x64/MeridianATC.xpl       # Windows build
  lin_x64/MeridianATC.xpl       # Linux build
  mac_x64/MeridianATC.xpl       # macOS build
  Resources/                  # complete XPMP2 Resources, including Contrail/
    CSL/README
  Licenses/
  meridianatc-xp.ini           # optional, created by you
```

Each build supplies its own platform binary; folders can be merged for a fat
plugin. Resources include Doc8643.txt, related.txt, relOp.txt, Obj8DataRefs.txt,
MapIcons.png and the Contrail directory. No CSL aircraft models are bundled.
Install an XPMP2-compatible package such as **Bluebell**, preserving its
`xsb_aircraft.txt`, OBJ and texture hierarchy, under `Resources/CSL`. Respect
the model authors' licences; model packages are not automatically downloaded.

CSL roots are loaded in order: this plugin's `Resources/CSL`, X-Plane's
`Resources/CSL`, `Custom Data/CSL`, `Resources/plugins/Bluebell`,
`Resources/plugins/LiveTraffic/Resources/CSL`,
`Resources/plugins/xPilot/Resources/CSL`, then configured paths in INI order.
Missing roots are skipped and canonical duplicate paths are loaded only once.
XPMP2 performs matching and fallback; an aircraft with a usable fallback is
not considered unmatched. With no usable CSL, traffic is still tracked and
reported in `unmatched`, but cannot be drawn. **Reload CSL** discovers newly
installed models and re-creates traffic; XPMP2 doesn't unload existing packages,
so replacing/removing models requires disabling/re-enabling the plugin.

## Configuration / controls

Optional `MeridianATC/meridianatc-xp.ini` (read on enable; restart/re-enable after
editing; repeated `csl=` lines allowed; relative CSL paths are plugin-relative):

```ini
port=49020
labels=1
tcas=1
csl=D:/FlightModels/Bluebell
csl=Resources/ExtraCSL
```

Only `0` and `1` are valid booleans. Port is 1..65535. Missing values use the
above defaults. Invalid values are logged and ignored. `#`/`;` whole-line
comments and section headers are ignored. Paths containing spaces need no quotes.
The UDP address is always **127.0.0.1**, not configurable to remote interfaces.
Binding fails safely if the port is already occupied.

**Plugins > MeridianATC** offers show traffic, labels, TCAS control, reload CSL,
and log status. Menu toggles last until disable/re-enable (not saved to INI).
Hiding traffic keeps snapshots but removes aircraft from rendering/TCAS. TCAS
control is requested via XPMPMultiplayerEnable and may be refused when another
plugin owns AI targets; see Log.txt. Drawing doesn't require TCAS control.

Six commands are published for X-Plane's own keyboard/joystick bindings
(Settings > Keyboard or Joystick & Equipment, search "MeridianATC"):
`meridianatc/transmit_com1` and `meridianatc/transmit_com2` select the
transmit radio, `meridianatc/talk` and `meridianatc/talk_copilot` speak to
the controller as pilot and FO, `meridianatc/mic_push_to_talk` keys the
microphone, and `meridianatc/copy_error` copies the last refused-command
reason. They reach the engine over the status channel, so they do nothing
until the app has said hello.

Read-only integer datarefs:

* `meridianatc/xp/connected`: 1 while accepted owner traffic/clear was seen within
  10 seconds and the plugin is enabled; otherwise 0.
* `meridianatc/xp/aircraft`: number of IDs in the current snapshot, including
  unmatched/hidden aircraft; 0 after clear/timeout/disable.

Disable/stop destroys aircraft, the flight loop, socket, and XPMP2 state.

## UDP protocol v1

UTF-8 JSON, **one object per UDP datagram**, at most **65507 bytes**. Every
message must have integer `v:1` and string `t`. Send from a persistent localhost
UDP socket and receive status on that same source socket. No framing, ACK,
authentication or retransmission is used. Unknown additional fields are ignored.
Malformed/unsupported packets are silently dropped without changing the snapshot.
All aircraft in a traffic datagram are validated before applying it; one bad
aircraft rejects the whole datagram. Limit: 512 aircraft and 12 JSON nesting
levels. Up to 64 datagrams are handled per flight loop to bound main-thread work.

### Engine -> plugin

Full replacement snapshot (empty `ac:[]` is valid and removes all traffic):

```json
{"v":1,"t":"traffic","seq":1,"ac":[{"id":"DLH4AB","type":"A320","op":"DLH","livery":"","reg":"D-AIAB","lat":48.1,"lon":11.7,"alt_ft":12000,"hdg":359,"pitch":2,"roll":0,"gs_kt":250,"vs_fpm":600,"gnd":false,"gear":0.0,"flaps":0.0,"lights":{"taxi":0,"land":0,"bcn":1,"strb":1,"nav":1},"squawk":"2000"}]}
```

* `seq`: nonnegative unsigned 64-bit integer, strictly increasing per session.
  Duplicate/out-of-order snapshots are ignored and do not refresh timeouts.
* `id`: stable callsign/identity, nonempty, max 64 bytes, unique in snapshot.
* `type`: nonempty ICAO model designator, max 4 bytes.
* `op`: airline ICAO max 3 bytes; `livery`: XPMP2 livery selector max 128 bytes;
  `reg`: registration max 32 bytes. These three fields may be omitted (empty).
* `lat`/`lon`: WGS84 degrees, [-90,90]/[-180,180]. `alt_ft`: feet **MSL**,
  [-2000,100000]. `hdg`: true degrees [-360,360], normalized modulo 360.
* `pitch`: degrees [-90,90]; `roll`: degrees [-180,180].
* `gs_kt`: ground speed knots [0,2000]; `vs_fpm`: feet/min [-30000,30000].
* `gnd`: JSON boolean; ground positions are terrain-probed and clamped to terrain.
* `gear`/`flaps`: ratios [0,1]. `lights` requires all five keys shown, each a
  boolean or numeric 0/1. `squawk`: exactly four octal digits as a **string**.
* All fields except `op`, `livery`, `reg` are required. Numbers must be finite.
  Text fields reject control characters. XPMP2 info-text fields may truncate
  registration/callsign to their SDK-sized buffers; internal IDs remain intact.

Snapshot IDs absent from the next accepted snapshot are deleted immediately.
All aircraft are deleted **10 seconds after the last accepted traffic snapshot**
(hello packets do not extend aircraft lifetime). Timeout/clear resets sequence
tracking so a restarted sender can begin at zero. If restarting earlier, send
clear from the same socket or wait 10 seconds. Only one source address/port owns
the session; a new source can take over after 10 seconds without accepted owner
traffic/clear. **A hello claims the session once the current owner has gone
quiet** (no accepted owner packet for half a second) -- a restarted engine's
sequence numbers start from zero, so its first hello hands it the session
instead of its traffic being muted until the old owner expired. While the
owner is still being accepted, any sender's hello receives status without
changing aircraft, sequence tracking, the connected dataref or ownership;
the periodic status goes to whoever last said hello.

```json
{"v":1,"t":"clear"}
```

Immediately removes all aircraft and resets sequence tracking.

```json
{"v":1,"t":"hello"}
```

Requests immediate status, and -- once the current owner has gone quiet --
claims the session (see above). Send traffic periodically to maintain connected
status. No sender timestamp field is required: monotonic local arrival times
drive a 200 ms interpolation buffer. Heading/longitude interpolate on the short
arc (including north/dateline wrap). Beyond the newest snapshot, GS/heading/VS
extrapolation is capped at 2 seconds; aircraft then freeze until update/timeout.
Ground VS is ignored. Thrust is estimated from ground speed, not an engine-power
measurement. A steady snapshot rate of 5–10 Hz is recommended.

### Plugin -> engine

Sent to every hello's source immediately, plus once a second to the active
engine while accepted owner traffic/clear has arrived within the last 10 seconds:

```json
{"v":1,"t":"status","plugin":"MeridianATC-XP","version":"0.1.0","xpmp2":"3.7.0","xplane":120000,"csl_models":123,"aircraft":1,"drawn":["DLH4AB"],"unmatched":[]}
```

`xplane` is XPLMGetVersions' integer simulator version (example only).
`csl_models` is XPMP2's installed-model count. `aircraft` counts snapshot IDs.
`drawn` contains currently visible/render-enabled XPMP2 IDs (not a guarantee
of pixels on screen: frustum/distance/loading can prevent visible rendering).
`unmatched` contains IDs whose XPMP2 aircraft could not be constructed (normally
no usable CSL). Hidden traffic isn't unmatched. Model loading is asynchronous;
initial status may precede the first draw. Status also goes to Log.txt when
requested through the menu.

## Limitations / verification

No model redistribution, remote networking, audio, or automatic AI-control
arbitration is included. X-Plane's native TCAS traffic is not yet imported into
the controller's picture: TCAS slots can be sparse and include this plugin's own
aircraft, so importing anonymous positions would duplicate invented traffic.
Simulator rendering, ground probes,
labels and TCAS require live X-Plane validation; protocol/motion/socket unit
tests do not prove these visuals. macOS binaries need normal local signing/
quarantine handling. Windows requires the MSVC runtime used by the build.
