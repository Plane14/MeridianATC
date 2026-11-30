"""Extract the complete Colimata Concorde FXP dataref/command surface
from the installed plugin binary and write the reverse-engineering
reference document."""
import collections
import re

SRC = r"G:\X-Plane 12\Aircraft\Extra Aircraft\CONCORDE_FXP\plugins\Con_MAIN\64\win.xpl"
OUT = "docs/colimata-concorde-reverse-engineering.md"

with open(SRC, "rb") as fh:
    data = fh.read()
strings = sorted({s.decode("ascii") for s in re.findall(rb"[ -~]{6,}", data)
                  if s.startswith(b"Colimata/")})
cmds = [s for s in strings if s.startswith("Colimata/Concorde_FXP/")]
drefs = [s for s in strings if not s.startswith("Colimata/Concorde_FXP/")]


def group_of(c):
    p = c.split("/")
    return p[2] if len(p) > 2 else "?"


def syskey(d):
    m2 = re.match(r"Colimata/CON_([A-Z]+_[A-Z0-9]+)_", d)
    if m2:
        return m2.group(1)
    m3 = re.match(r"Colimata/CON_([A-Z]+)", d)
    return m3.group(1) if m3 else d.split("/")[1][:18]


HEADER = """# Colimata Concorde FXP — reverse-engineered systems surface

Extracted from `plugins/Con_MAIN/64/win.xpl` of the installed aircraft at
`G:/X-Plane 12/Aircraft/Extra Aircraft/CONCORDE_FXP` (v3.50),
cross-checked against the vendor manuals in `MANUALS/`
(`02 -10-essentials.pdf`, `04 Cold & Dark startup.pdf`,
`07 Changelog v350*.pdf`).

Names below are verbatim X-Plane dataref and command strings as registered
by the add-on's plugin. Datarefs end in a type suffix: `_i` integer,
`_f` float. Commands have no type suffix and live under
`Colimata/Concorde_FXP/`; most are `TOGGLE` style — writing state through
them requires the read-then-press discipline the FlightDirector's
`_colimata_toggle` already implements. Some are explicit
(`MAIN_BATTERY1_ON`/`OFF`, `nose_visor_1_UP`/`DOWN`,
`Trim_to_<MODE>`, `INS<n>_main_<MODE>`, `reverser_open`/`close`).

## The decisive integration point: the Virtual Flight Engineer

The aircraft ships a virtual flight engineer (VFE) whose GUI panel
(`GUI/GUI_07_VFE`: `SYS_off.png`, `SYS_startup.png`, `SYS_normal.png`,
`SYS_shutdown.png` plus trim mode icons) exposes systems modes
**off / startup / normal / shutdown** and trim modes
**manual / ground / takeoff / flight / descent / landing** — the trim
modes exactly mirroring the fuel-trim state machine
`meridianatc/atc/concorde.py` currently implements by hand. The vendor
sequence, correct by construction, is one command away:

- `Colimata/Concorde_FXP/VFE/ACF_startup` — full cold-and-dark power-up:
  electrics, hydraulics, fuel feed, engine start, in the documented
  order (the manual's cold & dark procedure is 70 pages of switch
  choreography; the VFE is the vendor's own automation of it).
- `Colimata/Concorde_FXP/VFE/ACF_shutdown` — the reverse.
- `Colimata/Concorde_FXP/VFE/Trim_to_GROUND|TAKEOFF|FLIGHT|DESCENT|LANDING|MANUAL`
  — fuel CG trim modes. The manual: "TRIM FUEL pumping is managed by the
  virtual Flight-Engineer following your commands (dropdown menu or GUI)".
- `Colimata/Concorde_FXP/VFE/Trim_to_next_mode` / `Trim_to_previous_mode`
  — the GUI dropdown's cycling pair.

The fuel system alone replicates Concorde's trim architecture across 187
pump/valve datarefs (engine feed tanks 1-4, mains 5/5A/6/7/7A/8/9,
trim tanks 9/10/11 and transfer galleries). Hand-sequencing it is
neither necessary nor wise: the FO should command the VFE and monitor
results, falling back to individual switches only where the VFE is off
or its automation refuses.

## Manual engine-start sequence (fallback / partial control)

From the cold & dark manual and the command surface, per engine N:

1. Electrical up: batteries (`EGNER/MAIN_BATTERY1_ON`, `_BATTERY2_ON`;
   positions at `CON_EG_ELEC2_sw_BATTERY_1_i`, `_2_i`). Generators come
   with running engines; ground power is a GUI service item, no cockpit
   switch.
2. Engine feed fuel pumps on — `EGNER/ENG_<N>_fuel_pumps_to` toggles the
   feed-tank pump pair (positions `CON_EG_TANK_sw_eng<N>_pump_1/2_i`).
3. HP fuel cock open — `ENG/Eng_<N>_HP_TOGGLE`. No HP cock, no fuel
   flow, no combustion.
4. Start air — `EGNER/ENG_<N>_bleed_to` / `ENG_<N>_cross_bleed_to`;
   start valve state `CON_EG_LL_sw_eng<N>_start_valve_i`.
5. Crank — `ENG/Eng_<N>_starter_TOGGLE`; start-pump lamps
   `CON_ENG_lgt_ENG_start_pump_<N>_i`.
6. Ignition — `ENG/Eng_<N>_CTY_TOGGLE` continuous,
   `ENG/Eng_1_relight_TOGGLE`; igniter lamps
   `CON_ENG_lgt_LLP_igniter_L_f` / `_r_f`. Automatic ignition stays OFF
   until all four run (safety checklist), then ON.
7. Reheat — `ENG/reheat_toggle`, lamps `CON_ENG_lgt_ENG_reheat_<N>_i`.
   Reversers explicit: `ENG/reverser_open` / `reverser_close` /
   `reverser_toggle`.

## Nose/visor — the droop nose (there are no flaps)

`SW/nose_visor_1_UP`, `SW/nose_visor_1_DOWN`, `SW/nose_visor_TOGGLE`;
emergency selector state `CON_CC_EMERG_sw_nose_visor_i`. Real-aircraft
positions: visor up / nose up for cruise; visor down / nose 5° for
takeoff; nose 12.5° for landing. The performance profile's flap numbers
mean nose positions on this airframe.

## Brakes

`SW/Wheelbrakes_FULL` / `HALF` / `OPEN` — carbon-brake mode selector;
park brake lever dataref `CON_CC_BRAKES_lever_i` (read 2 = parked in the
live probe; the generic write aliases in `models.py` already map it).

## INS alignment — triple CIVA inertial navigation

Per unit n = 1..3: `EGNER/INS<n>_main_OFF|STBY|ALGN|NAV|ATT`,
`INS<n>_main_NEXT`/`PREV` cycling, `EGNER/INS<n>_quickalign` for the
fast align; status `CON_FE_INS<n>_status_i`, readiness
`CON_FE_INS<n>_MCU_ready_i`, `CON_FE_INS<n>_MCU_bat_i`,
`CON_FE_INS<n>_quick_align_f`. The before-taxi flow should command ALGN
early (cold start) or quickalign on a reposition, and watch
`status`/`ready` — the AP's INS mode is dead without it.

## Complete command surface (198 commands)

"""

parts = [HEADER]

groups = collections.defaultdict(list)
for c in cmds:
    groups[group_of(c)].append(c.split("/", 2)[-1])
for g in sorted(groups):
    parts.append(f"### `{g}` — {len(groups[g])} commands\n")
    for c in groups[g]:
        parts.append(f"- `Colimata/Concorde_FXP/{g}/{c}`")
    parts.append("")

parts.append("""
## Dataref surface, by subsystem family

`sw_` entries are switch positions (mostly writable ints); `lgt_`/`lamp`
are lamp and flag states; counters/quantities are floats. Index-bearing
entries are collapsed to `<N>` patterns where they repeat per engine or
per unit. This is the complete family catalogue of the 2,269 datarefs.
""")

fams = collections.defaultdict(set)
for d in drefs:
    body = d.split("/", 1)[1]
    pat = re.sub(r"_(\d+)(_[if])?$", r"_<N>\2", body)
    fams[syskey(d)].add(pat)
for fam in sorted(fams):
    pats = sorted(fams[fam])
    parts.append(f"### `{fam}` — {len(pats)} patterns")
    for p in pats[:80]:
        parts.append(f"- `Colimata/{p}`")
    if len(pats) > 80:
        parts.append(f"- … +{len(pats) - 80} more")
    parts.append("")

parts.append("""
## Systems notes from the manuals

- **Electrical**: 2 batteries; 4 engine-driven AC generators, each
  feeding its own AC bus — Concorde's split-bus design, no parallel
  operation — with bus-tie breakers `CON_EG_ELEC_sw_btb_<N>_i`, 4 TRUs,
  and 2 guarded emergency generators. Batteries alone suffice for start.
- **Hydraulics**: three independent systems — green (pumps on engines
  1+2), yellow (2+4), blue (3+4) — plus electric standby pumps, switches
  `CON_EG_HYD_sw_pump_*` under protective covers. Flight controls are
  hydraulic-only: no hydraulics, no elevons.
- **Bleed / pressurisation**: per-engine bleed valves
  `CON_EG_BLEED_sw_bleed_valve_<N>_i` with covers, cross-bleed for
  starts, cabin pressure and temperature control on the engineer panel.
- **Anti-ice** (`ANTICE/` commands): windshield, visor, vanes, static
  ports, wingtip, demist. Verified OFF before start per the safety
  checklist, managed after.
- **Fire**: per-engine fire handles `FIRE/Fire_handle_<N>_TOGGLE`,
  two-shot extinguishers `FIRE/Ext_<N>_shot_A/B_TOGGLE`.
- **Flight controls** (`FLTCTL/`): autostab 1/2, artificial feel 1/2,
  electric trim, anti-stall, elevons override, inverters, rudders —
  powered flight controls, part of the preflight power-up scan.
- **AFCS** (`AP/`): two autopilots, two autothrottles, INS coupling,
  MAX CLIMB / MAX CRUISE (the supersonic modes), TURB, back beam,
  AUTOLAND/LAND, GO_AROUND — states under `CON_AP_*`, the first of which
  `models.py` already subscribes.
- **GUI services**: doors, ground power, ground equipment are GUI items
  (`GUI/` windows) — no cockpit dataref surface for some of them.
- **Engine management**: intake control, secondary air doors and nozzles
  (`CON_EG_*`, `CON_ENG_*`) — the intake computers automate these in
  normal operations; they are what Mach 2 flight is made of.

## Integration guidance for the autonomous FO

1. **Cold & dark**: send `VFE/ACF_startup` once; monitor combustion and
   bus volts. Never pulse it per tick — remember the press, exactly the
   `_colimata_toggle` discipline.
2. **Engines must hold, not flash**: require combustion stable several
   seconds before advancing past the start sub-state; an engine that was
   lit and is now dead on the ground must walk the phase machine back.
3. **Trim**: prefer the VFE trim commands per phase — GROUND on the
   apron, TAKEOFF from line-up, FLIGHT in climb/cruise, DESCENT in
   descent, LANDING on final — over the hand-rolled ladder in
   `meridianatc/atc/concorde.py`.
4. **INS**: align early in the cold start; quickalign on a reposition.
5. **Nose/visor**: schedule with configuration changes in place of
   flaps.
6. Everything else — bleeds, anti-ice, hydraulics, signs, lights — is a
   writable `sw_` dataref or a TOGGLE command named above; new entries
   belong in the alias tables in `meridianatc/sim/models.py`.
""")

with open(OUT, "w", encoding="utf-8") as fh:
    fh.write("\n".join(parts))
print("written:", OUT, "|", len(cmds), "commands |", len(drefs),
      "datarefs |", len(fams), "families")
