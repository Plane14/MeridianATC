# The first officer's checklists

The first officer runs challenge-and-response checklists with you: they read
an item, you answer ("check", "set", "on", "three green", "seven thousand"),
and where the simulator can tell, they check your answer against the
aeroplane ("landing light... I show it off").

## Which file is used

One file per class of aeroplane ships here:

| File | Aeroplanes |
| --- | --- |
| `piston_single.json` | C172, DA40, SR22, PA28, Bonanza... |
| `piston_twin.json` | DA62, Baron, Seneca... |
| `turboprop_single.json` | TBM, PC-12, Caravan... |
| `turboprop_twin.json` | King Air, ATR, Dash 8... |
| `business_jet.json` | Citation, Phenom, Learjet, Vision Jet... |
| `airliner.json` | A320, 737, 777, E-Jets, CRJ... |
| `helicopter.json` | H125, EC135, Bell 407, UH-1H, Robinson... |

Helicopters get the same phase checklists, but a thinner set of them: a
rotorcraft's systems are fewer, and the flows are distilled from the
rotary profiles on flightchecklist.app (H125, Bell 407, EC135, UH-1H)
rather than from a flight manual each. Where the simulator publishes a
variable the item is checked against it; where it does not -- most
helicopter systems -- the answer is taken on trust, and the item's
`note` says so. The rotorcraft variables are listed at the bottom.

The rotorcraft flows also cover shutdown cool-down with the rotor brake at
low rotor speed, governor and clutch checks, autorotation and a
`confined_area` procedure.

`types/` also carries files matched on add-on titles and on type codes
(including their aliases). Some hold a
type-specific preflight card; some hold `no_check` entries for variables a
study-level add-on does not publish truthfully. Cards converted from
StormATC are limited to their pre-start portion: their source flattened
later flight phases into a list incorrectly labelled preflight, so the
class cards own takeoff, cruise, landing and shutdown.

The class comes from the simulator first (its engine type and number of
engines), then from the type's ICAO designator; `logs crew` says which.

**Your own:** put a file in the `checklists` folder beside `config.yaml`:

- `C172.json` (the ICAO type designator) for one aeroplane, or
- `piston_single.json` for every aeroplane of that class.

What wins, from the bottom up: the class file here, any matching add-on
type file from `types/`, your class file, your type file. A file replaces
each checklist it names **as a whole** and leaves the others alone, so your
`C172.json` can hold just `before_takeoff` and the other checklists still
come from the class. Set a checklist to `null` to remove it. Type designator
aliases (B58/BE58, G2CA/CBRI) are matched canonically.

A file is read again as soon as you save it: no restart. A mistake in it is
reported in `logs crew` (a `checklist_file` line) and never stops the
program. An item with a bad check keeps its words and loses only the check.

## The format

```json
{
  "_comment": "Anything starting with an underscore is ignored.",
  "source": "Where the flows come from: the POH, the FAA Airplane Flying Handbook...",
  "checklists": {
    "before_takeoff": {
      "title": {"en": "before takeoff", "fr": "avant décollage"},
      "rules": "any",
      "items": [
        {
          "challenge": {"en": "Flaps", "fr": "Volets"},
          "response": {"en": "set for takeoff", "fr": "position décollage"},
          "accept": ["set", "check", "value"],
          "check": {"var": "flaps_index", "op": "eq", "value": 1}
        },
        {
          "challenge": "Transponder",
          "response": "set",
          "accept": ["set", "on", "value"],
          "rules": "vfr",
          "check": {"var": "transponder_code", "op": "eq", "value": "$squawk"}
        },
        {
          "challenge": "Parking brake",
          "response": "set",
          "accept": ["set", "on"],
          "check": {"var": "parking_brake", "op": "eq", "value": true},
          "note": "UNVERIFIED: whether it belongs in this checklist on this type"
        }
      ]
    },
    "cruise": null
  }
}
```

### A checklist

| Key | | |
| --- | --- | --- |
| `title` | words | What the first officer calls it: "before takeoff checklist". |
| `rules` | `any`, `vfr`, `ifr` | Which flights it is for. Default `any`. |
| `items` | list | In the order they are read. |

The checklist names the first officer knows: `preflight`, `before_start`, `after_start`,
`taxi`, `before_takeoff` (the run-up, for a piston), `after_takeoff`,
`cruise`, `descent`, `approach`, `before_landing`, `after_landing`,
`shutdown`. The helicopter book also carries `confined_area`. You may add
others; you start them by name.

### An item

| Key | | |
| --- | --- | --- |
| `challenge` | words | What the first officer reads. Required. |
| `response` | words | The answer expected, as you would say it. Default "check". |
| `accept` | list | What kinds of answer count: `check`, `set`, `on`, `off`, `up`, `down`, `green`, `complete`, `value` (a figure: "seven thousand", "one zero one three"). Default `["check"]`. |
| `rules` | `any`, `vfr`, `ifr` | Read only on that kind of flight. Default `any`. |
| `check` | object | How to verify your answer in the simulator. Optional. |
| `note` | text | Why the item is there; `UNVERIFIED: ...` where it is not sure it belongs. |

*Words* are either one string (English) or one per language,
`{"en": "Flaps", "fr": "Volets", "de": "Klappen"}`. A language with no
entry is read in English.

### A check

| Key | | |
| --- | --- | --- |
| `var` | name | A variable the program reads off the simulator (below). |
| `op` | `eq`, `ne`, `in`, `min`, `max`, `near` | Equal, not equal, one of a list, at least, at most, within `tolerance`. Default `eq`. |
| `value` | number, text, `true`/`false`, a list, or a reference | What the variable should be. Default `true`. |
| `tolerance` | number | Margin for `near`, `min` and `max` (`min` allows value − tolerance, `max` allows value + tolerance). |

A `value` can name what the controller gave you, or what you just said:
`$qnh`, `$squawk`, `$altitude`, `$heading`, `$frequency`, `$runway`, `$said`.

The variables are the fields of the program's aircraft state
(`meridianatc/sim/state.py`). The ones read off the simulator for a check:

| Variable | What it is |
| --- | --- |
| `parking_brake`, `gear_down`, `flaps_index` | the brake, the gear handle, the flaps handle's notch (0 up) |
| `landing_light`, `taxi_light`, `nav_light`, `strobe_light`, `beacon_light` | the lights' switches |
| `transponder_code`, `transponder_state` | the code; the mode, 0 off, 1 standby, 2 test, 3 on, 4 ALT |
| `kohlsman_hpa` | the altimeter setting, hectopascals (inches are converted) |
| `fuel_selector` | the simulator's tank number, 0 off |
| `mixture_pct` | engine 1's mixture lever, per cent |
| `autopilot`, `gps_drives_nav1`, `pitot_heat`, `spoilers_armed` | on or off |
| `avionics_master`, `battery_master`, `seatbelt_sign`, `engines_running` | on or off |
| `com1_active`, `com1_standby`, `com2_active`, `com2_standby` | megahertz |
| `collective_position`, `tail_rotor_pedal_position` | the levers, per cent |
| `rotor_rpm_pct`, `rotor_gov_target_pct`, `rotor_governor_on` | main rotor per cent of rated RPM; the governor's target and whether the governor is active |
| `num_main_rotors`, `rotor_clutch_active`, `rotor_brake_active`, `rotor_brake_handle_pos`, `rotor_brake_available` | the rotor installation and its brake and clutch |
| `magneto_pos`, `eng2_magneto_pos`…`eng16_magneto_pos` | the piston ignition key per engine: 0 off, 1 left, 2 right, 3 both, 4 start (the two switch booleans `magneto1_left`…`magneto16_right` are its parts) |
| `ignition_on`, `eng2_ignition_on`…`eng16_ignition_on`, `starter_active` | the turbine ignition switches; the starter cranking |
| `fuel_pump_on`…`eng16_fuel_pump_on` | the fuel pumps, per engine |
| `generator_on`…`eng16_generator_on`, `alternator_on`…`eng16_alternator_on` | the generators (X-Plane's one switch answers the alternator's name too) |
| `oil_pressure_psi`, `eng2_oil_pressure_psi`, `suction_inhg`, `eng_fuel_flow_pph`, `battery_amps` | the gauges |
| `exits_open_pct`, `exit1_open_pct`…`exit4_open_pct` | how open the most-open exit is, per cent; the per-door reads |
| `brake_left_pct`, `brake_right_pct` | the toe brakes, per cent |
| `carb_heat_pct`, `engine_anti_ice_on`, `wing_deice_on`, `window_heat_on`, `prop_deice_on`, `aoa_heat_on` | the ice protection's knob and switches |
| `antiskid_on`, `autobrake_pos`, `speedbrake_pct`, `yaw_damper_on` | the brake system and the speed-brake handle |
| `apu_on`, `apu_pct`, `apu_gen_on`, `apu_bleed_on`, `pack_left_on`, `pack_right_on` | the APU and the packs |
| `bleed_air_on`…`eng16_bleed_air_on` | the engine bleed valves, per engine |
| `hydraulic_pressure`, `hydraulic_pump_on` | the system's pressure (units are the model's; checks read nonzero) and the pump |
| `cabin_altitude_ft`, `cabin_altitude_goal_ft`, `pressurization_diff_psi` | the pressurisation's reads and the landing-altitude setting |
| `minimums_ft` | the approach minimums bug |
| `no_smoking_sign`, `logo_light`, `wing_light`, `recog_light` | the sign and the lamps past the usual six |
| `wiper_pos`, `oxygen_on` | the wipers' speed detent; the oxygen valve |

The MSFS helicopter variables were UNVERIFIED on a running 2024 at the
time they were added, and any of these can be missing on models that do
not publish them; a value that never arrives simply never checks
anything. On X-Plane `unavailable` names the fields the model never
answered, so a file can skip them instead.

A variable that is not in the state is reported as a problem and the item
is read without a check.

## Study-level add-ons: `types/`

Many add-ons (Fenix, PMDG, the Aerosoft CRJ, FlyByWire...) drive their own
switches rather than the simulator's, so the cockpit can show the landing
light on while the simulator's variable says off. Their files are in
`types/` here, one per add-on:

```json
{
  "match": ["fenix"],
  "no_check": ["landing_light", "strobe_light", "parking_brake"]
}
```

`match` is fragments of the simulator's title for the model (any one of
them, upper or lower case); `no_check` the variables whose checks are taken
off the shipped items for it. The item is still read and answered; only
the comparison with the simulator goes. A file may carry `checklists` too,
in the format above. Your own class or type file comes after it and may
check those variables again.

What these add-ons publish is not measured, so their files leave
everything but the gear and flap handles unchecked. Every disagreement the
first officer sees -- objected to or not -- is a `mismatch` line in
`logs crew` with the variable, the value read, your answer and the
aircraft's title. Those lines are how the list grows.

## How the first officer runs them

- **Start one** by saying its name: "before takeoff checklist". Or address
  the first officer -- "first officer", "copilot", or the name they have --
  first: "copilot, after landing checklist".
- **Answer** each item the way it is written: "set", "on", "three green",
  "one zero one three". "Check" is always accepted.
- "**Say again**", "**skip**", "**hold**", "**continue**", "**from the
  top**" do what they say.
- A bare answer reaches the first officer only while an item is waiting,
  no readback is owed to the controller, and the first officer spoke after
  the controller did. Anything else goes to the radio as before.
- Where the simulator disagrees with your answer, the first officer says
  so once ("landing light... I show it off"). Put it right, answer again,
  or say "continue": the item is left open and the checklist ends with how
  many are.
- No answer: the item is read once more, then the checklist is held until
  you say "continue". Intercom checklist items wait for the cabin speaker
  rather than the ATC radio; an item interrupted by another crew line is
  read again.
- The first officer offers the checklist that belongs to the moment, once
  a flight, never twice in two minutes, never below 500 ft or on short
  final, and never over the radio or the cabin.

Everything the first officer says or does not say is in `logs crew`, as
`checklist` lines.
