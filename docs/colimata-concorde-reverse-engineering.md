# Colimata Concorde FXP — reverse-engineered systems surface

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

- `Colimata/Concorde_FXP/VFE/ACF_startup` — the **systems startup**
  automation. Live probing showed batteries moving to their ON detent
  immediately and `CON_SYS_MAINMODE_i` sequencing `0 -> 1 -> 2` over
  about 23 seconds. It did not start the engines.
- `Colimata/Concorde_FXP/VFE/ACF_shutdown` — the matching systems
  shutdown automation.
- There are **no registered X-Plane commands for the GUI's ENGINE START
  or ENGINES SHUTDOWN buttons**. A full printable-string scan of
  `win.xpl` finds only the two `ACF_*` commands above plus the trim
  commands in the VFE family. The four-button GUI is therefore not a
  one-to-one command surface: engine start/shutdown are internal click
  handlers. `CON_GUI_FE_systems_i` is writable in the API sense but
  remained 0 throughout the observed systems-off/startup/normal
  transitions; there is no evidence that it is a command input, and it
  should not be treated as one.
- `CON_SYS_MAINMODE_i` was observed as `0` systems off, `1` startup in
  progress, and `2` normal. Web API command activation needed a nonzero
  duration (0.3 s in the probe); `duration: 0` only proves that the
  request was accepted, not that the cockpit automation ran.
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
   positions at `CON_EG_ELEC2_sw_BATTERY_1_i`, `_2_i`). Ground power is
   the electrical and bleed-air source until engines are running; the
   service vehicle is `CON_VEH_sw_load_gpu_i` and the cockpit ground-
   power selector `CON_EG_ELEC_sw_ground_power_i`.
2. Open crossbleeds and the engine bleed-air valve, then open the start
   valve. The checklist starts one engine at a time and repeats the
   sequence; it does not crank all four together.
3. Watch N2 rise. Open the HP fuel cock only after N2 is stable above
   12%. No HP cock, no fuel flow, no combustion.
4. Close the start valve when the engine is self-sustaining; idle is
   around 67% N2. Shut the crossbleed after the post-start generator/
   hydraulic items. Automatic ignition and probe heat are later checklist
   items, and CTY is a reheat-mode switch rather than the engine-start
   ignition control.

Live-verified switch detents, confirmed against shutdown/running states
and vendor toggle commands:

- battery: `0` ON, `2` OFF (`1` is accepted but is not the ON detent)
- feed pumps: `0` ON, `1` OFF
- engine bleed valve: `0` OPEN, `1` SHUT
- crossbleed: `1` OPEN, `0` SHUT
- start valve: `2` OPEN, `0` SHUT
- HP cock: `1` OPEN, `0` SHUT
- parking brake lever: `2` PARKED, `0` RELEASED

The plugin's own `CON_IP_ENG_N2_rpm_pct_vf` is the reliable N2 percent
source. X-Plane's stock `ENGN_N2_` array shows small ratio-like residual
values on this model and must not be compared directly with the vendor's
12% and 55% thresholds without normalisation.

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


### `ANTICE` — 6 commands

- `Colimata/Concorde_FXP/ANTICE/demist_TOGGLE`
- `Colimata/Concorde_FXP/ANTICE/static_TOGGLE`
- `Colimata/Concorde_FXP/ANTICE/vanes_TOGGLE`
- `Colimata/Concorde_FXP/ANTICE/visor_TOGGLE`
- `Colimata/Concorde_FXP/ANTICE/windshield_TOGGLE`
- `Colimata/Concorde_FXP/ANTICE/wingtip_TOGGLE`

### `AP` — 28 commands

- `Colimata/Concorde_FXP/AP/AP1_main_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP2_main_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_ALT_ACQ_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_ALT_hold_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_AUTOLAND_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_GLIDE_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_GO_AROUND_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_HDG_hold_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_HDG_pull_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_IAS_h_byap_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_INS_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_LAND_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_MAX_CLIMB_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_MAX_CRUISE_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_M_h_byap_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_PITCH_hold_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_TRK_HDG_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_TURB_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_VERT_SPEED_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE`
- `Colimata/Concorde_FXP/AP/AP_back_beam_TOGGLE`
- `Colimata/Concorde_FXP/AP/AT1_main_TOGGLE`
- `Colimata/Concorde_FXP/AP/AT2_main_TOGGLE`
- `Colimata/Concorde_FXP/AP/AT_ias_hold_TOGGLE`
- `Colimata/Concorde_FXP/AP/AT_mach_acq_TOGGLE`
- `Colimata/Concorde_FXP/AP/AT_mach_hold_TOGGLE`
- `Colimata/Concorde_FXP/AP/Flight_director_1`
- `Colimata/Concorde_FXP/AP/Flight_director_2`

### `EGNER` — 40 commands

- `Colimata/Concorde_FXP/EGNER/ENG_1_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_1_cross_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_1_fuel_pumps_to`
- `Colimata/Concorde_FXP/EGNER/ENG_2_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_2_cross_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_2_fuel_pumps_to`
- `Colimata/Concorde_FXP/EGNER/ENG_3_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_3_cross_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_3_fuel_pumps_to`
- `Colimata/Concorde_FXP/EGNER/ENG_4_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_4_cross_bleed_to`
- `Colimata/Concorde_FXP/EGNER/ENG_4_fuel_pumps_to`
- `Colimata/Concorde_FXP/EGNER/INS1_main_ALGN`
- `Colimata/Concorde_FXP/EGNER/INS1_main_ATT`
- `Colimata/Concorde_FXP/EGNER/INS1_main_NAV`
- `Colimata/Concorde_FXP/EGNER/INS1_main_NEXT`
- `Colimata/Concorde_FXP/EGNER/INS1_main_OFF`
- `Colimata/Concorde_FXP/EGNER/INS1_main_PREV`
- `Colimata/Concorde_FXP/EGNER/INS1_main_STBY`
- `Colimata/Concorde_FXP/EGNER/INS1_quickalign`
- `Colimata/Concorde_FXP/EGNER/INS2_main_ALGN`
- `Colimata/Concorde_FXP/EGNER/INS2_main_ATT`
- `Colimata/Concorde_FXP/EGNER/INS2_main_NAV`
- `Colimata/Concorde_FXP/EGNER/INS2_main_NEXT`
- `Colimata/Concorde_FXP/EGNER/INS2_main_OFF`
- `Colimata/Concorde_FXP/EGNER/INS2_main_PREV`
- `Colimata/Concorde_FXP/EGNER/INS2_main_STBY`
- `Colimata/Concorde_FXP/EGNER/INS2_quickalign`
- `Colimata/Concorde_FXP/EGNER/INS3_main_ALGN`
- `Colimata/Concorde_FXP/EGNER/INS3_main_ATT`
- `Colimata/Concorde_FXP/EGNER/INS3_main_NAV`
- `Colimata/Concorde_FXP/EGNER/INS3_main_NEXT`
- `Colimata/Concorde_FXP/EGNER/INS3_main_OFF`
- `Colimata/Concorde_FXP/EGNER/INS3_main_PREV`
- `Colimata/Concorde_FXP/EGNER/INS3_main_STBY`
- `Colimata/Concorde_FXP/EGNER/INS3_quickalign`
- `Colimata/Concorde_FXP/EGNER/MAIN_BATTERY1_OFF`
- `Colimata/Concorde_FXP/EGNER/MAIN_BATTERY1_ON`
- `Colimata/Concorde_FXP/EGNER/MAIN_BATTERY2_OFF`
- `Colimata/Concorde_FXP/EGNER/MAIN_BATTERY2_ON`

### `ENG` — 18 commands

- `Colimata/Concorde_FXP/ENG/Eng_1_CTY_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_1_HP_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_1_relight_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_1_starter_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_2_CTY_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_2_HP_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_2_starter_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_3_CTY_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_3_HP_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_3_starter_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_4_CTY_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_4_HP_TOGGLE`
- `Colimata/Concorde_FXP/ENG/Eng_4_starter_TOGGLE`
- `Colimata/Concorde_FXP/ENG/reheat_toggle`
- `Colimata/Concorde_FXP/ENG/reverser_close`
- `Colimata/Concorde_FXP/ENG/reverser_open`
- `Colimata/Concorde_FXP/ENG/reverser_toggle`
- `Colimata/Concorde_FXP/ENG/to_monitor_TOGGLE`

### `EXT_LIGHTS` — 3 commands

- `Colimata/Concorde_FXP/EXT_LIGHTS/Landing_TOGGLE`
- `Colimata/Concorde_FXP/EXT_LIGHTS/Taxi_TOGGLE`
- `Colimata/Concorde_FXP/EXT_LIGHTS/Turn_TOGGLE`

### `FIRE` — 12 commands

- `Colimata/Concorde_FXP/FIRE/Ext_1_shot_A_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Ext_1_shot_B_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Ext_2_shot_A_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Ext_2_shot_B_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Ext_3_shot_A_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Ext_3_shot_B_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Ext_4_shot_A_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Ext_4_shot_B_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Fire_handle_1_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Fire_handle_2_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Fire_handle_3_TOGGLE`
- `Colimata/Concorde_FXP/FIRE/Fire_handle_4_TOGGLE`

### `FLTCTL` — 9 commands

- `Colimata/Concorde_FXP/FLTCTL/antistall_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/artfeel_1_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/artfeel_2_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/autostab_1_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/autostab_2_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/electrim_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/elevons_om_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/inverters_TOGGLE`
- `Colimata/Concorde_FXP/FLTCTL/rudders_TOGGLE`

### `GUI_basic` — 9 commands

- `Colimata/Concorde_FXP/GUI_basic/View_Cen_CONsole`
- `Colimata/Concorde_FXP/GUI_basic/View_CoPilot`
- `Colimata/Concorde_FXP/GUI_basic/View_ENG_instr`
- `Colimata/Concorde_FXP/GUI_basic/View_Engineering`
- `Colimata/Concorde_FXP/GUI_basic/View_Pilot`
- `Colimata/Concorde_FXP/GUI_basic/View_roof_bottom`
- `Colimata/Concorde_FXP/GUI_basic/View_roof_top`
- `Colimata/Concorde_FXP/GUI_basic/window_GUI_MAIN_toggle`
- `Colimata/Concorde_FXP/GUI_basic/window_checklist_toggle`

### `INSTRUMENTS` — 4 commands

- `Colimata/Concorde_FXP/INSTRUMENTS/pitch_index_dwn`
- `Colimata/Concorde_FXP/INSTRUMENTS/pitch_index_up`
- `Colimata/Concorde_FXP/INSTRUMENTS/vs_fpm_dwn`
- `Colimata/Concorde_FXP/INSTRUMENTS/vs_fpm_up`

### `INT_LIGHTS` — 4 commands

- `Colimata/Concorde_FXP/INT_LIGHTS/ENG_flood_TOGGLE`
- `Colimata/Concorde_FXP/INT_LIGHTS/L_flood_TOGGLE`
- `Colimata/Concorde_FXP/INT_LIGHTS/R_flood_TOGGLE`
- `Colimata/Concorde_FXP/INT_LIGHTS/storm_TOGGLE`

### `NAV` — 18 commands

- `Colimata/Concorde_FXP/NAV/AviTab_TOGGLE`
- `Colimata/Concorde_FXP/NAV/CIVA_1_mode_next`
- `Colimata/Concorde_FXP/NAV/CIVA_1_mode_prev`
- `Colimata/Concorde_FXP/NAV/CIVA_2_mode_next`
- `Colimata/Concorde_FXP/NAV/CIVA_2_mode_prev`
- `Colimata/Concorde_FXP/NAV/GPS_TOGGLE`
- `Colimata/Concorde_FXP/NAV/HSI_source_1_2`
- `Colimata/Concorde_FXP/NAV/NAV1_source_TOGGLE`
- `Colimata/Concorde_FXP/NAV/NAV1_source_to_INS`
- `Colimata/Concorde_FXP/NAV/NAV1_source_to_RAD`
- `Colimata/Concorde_FXP/NAV/NAV2_source_TOGGLE`
- `Colimata/Concorde_FXP/NAV/NAV2_source_to_INS`
- `Colimata/Concorde_FXP/NAV/NAV2_source_to_RAD`
- `Colimata/Concorde_FXP/NAV/transponder_squawk`
- `Colimata/Concorde_FXP/NAV/xCIVAv2_1_popup_to`
- `Colimata/Concorde_FXP/NAV/xCIVAv2_2_popup_to`
- `Colimata/Concorde_FXP/NAV/xCIVAv2_3_popup_to`
- `Colimata/Concorde_FXP/NAV/xCIVAv2_source12_to`

### `Reload_plugin` — 1 commands

- `Colimata/Concorde_FXP/Reload_plugin`

### `SW` — 36 commands

- `Colimata/Concorde_FXP/SW/ASI_bugs_update`
- `Colimata/Concorde_FXP/SW/Landing_gear_TOGGLE`
- `Colimata/Concorde_FXP/SW/Landing_gear_down`
- `Colimata/Concorde_FXP/SW/Landing_gear_up`
- `Colimata/Concorde_FXP/SW/Pitch_trim_neutral`
- `Colimata/Concorde_FXP/SW/Roll_trim_neutral`
- `Colimata/Concorde_FXP/SW/WXR_L_mode_nxt`
- `Colimata/Concorde_FXP/SW/WXR_L_mode_prev`
- `Colimata/Concorde_FXP/SW/WXR_L_range_dwn`
- `Colimata/Concorde_FXP/SW/WXR_L_range_up`
- `Colimata/Concorde_FXP/SW/WXR_R_mode_nxt`
- `Colimata/Concorde_FXP/SW/WXR_R_mode_prev`
- `Colimata/Concorde_FXP/SW/WXR_R_range_dwn`
- `Colimata/Concorde_FXP/SW/WXR_R_range_up`
- `Colimata/Concorde_FXP/SW/WXR_gain_dwn`
- `Colimata/Concorde_FXP/SW/WXR_gain_up`
- `Colimata/Concorde_FXP/SW/WXR_on_off_to`
- `Colimata/Concorde_FXP/SW/WXR_tilt_dwn`
- `Colimata/Concorde_FXP/SW/WXR_tilt_up`
- `Colimata/Concorde_FXP/SW/Wheelbrakes_FULL`
- `Colimata/Concorde_FXP/SW/Wheelbrakes_HALF`
- `Colimata/Concorde_FXP/SW/Wheelbrakes_OPEN`
- `Colimata/Concorde_FXP/SW/Yaw_trim_neutral`
- `Colimata/Concorde_FXP/SW/clock_chron_to`
- `Colimata/Concorde_FXP/SW/clock_elaps_to`
- `Colimata/Concorde_FXP/SW/nose_visor_1_DOWN`
- `Colimata/Concorde_FXP/SW/nose_visor_1_UP`
- `Colimata/Concorde_FXP/SW/nose_visor_TOGGLE`
- `Colimata/Concorde_FXP/SW/wiper_L_TOGGLE`
- `Colimata/Concorde_FXP/SW/wiper_L_fast`
- `Colimata/Concorde_FXP/SW/wiper_L_off`
- `Colimata/Concorde_FXP/SW/wiper_L_slow`
- `Colimata/Concorde_FXP/SW/wiper_R_TOGGLE`
- `Colimata/Concorde_FXP/SW/wiper_R_fast`
- `Colimata/Concorde_FXP/SW/wiper_R_off`
- `Colimata/Concorde_FXP/SW/wiper_R_slow`

### `VFE` — 10 commands

- `Colimata/Concorde_FXP/VFE/ACF_shutdown`
- `Colimata/Concorde_FXP/VFE/ACF_startup`
- `Colimata/Concorde_FXP/VFE/Trim_to_DESCENT`
- `Colimata/Concorde_FXP/VFE/Trim_to_FLIGHT`
- `Colimata/Concorde_FXP/VFE/Trim_to_GROUND`
- `Colimata/Concorde_FXP/VFE/Trim_to_LANDING`
- `Colimata/Concorde_FXP/VFE/Trim_to_MANUAL`
- `Colimata/Concorde_FXP/VFE/Trim_to_TAKEOFF`
- `Colimata/Concorde_FXP/VFE/Trim_to_next_mode`
- `Colimata/Concorde_FXP/VFE/Trim_to_previous_mode`


## Dataref surface, by subsystem family

`sw_` entries are switch positions (mostly writable ints); `lgt_`/`lamp`
are lamp and flag states; counters/quantities are floats. Index-bearing
entries are collapsed to `<N>` patterns where they repeat per engine or
per unit. This is the complete family catalogue of the 2,269 datarefs.

### `AP` — 66 patterns
- `Colimata/CON_AP_button_alt_acq_ACQ_lgt_i`
- `Colimata/CON_AP_button_alt_acq_i`
- `Colimata/CON_AP_button_alt_acq_lgt_i`
- `Colimata/CON_AP_button_alt_hold_i`
- `Colimata/CON_AP_button_alt_hold_lgt_i`
- `Colimata/CON_AP_button_autoland_i`
- `Colimata/CON_AP_button_autoland_lgt_i`
- `Colimata/CON_AP_button_back_beam_i`
- `Colimata/CON_AP_button_back_beam_lgt_i`
- `Colimata/CON_AP_button_glide_ACQ_lgt_i`
- `Colimata/CON_AP_button_glide_i`
- `Colimata/CON_AP_button_glide_lgt_i`
- `Colimata/CON_AP_button_go_around_i`
- `Colimata/CON_AP_button_go_around_lgt_i`
- `Colimata/CON_AP_button_hdg_hold_i`
- `Colimata/CON_AP_button_hdg_hold_lgt_i`
- `Colimata/CON_AP_button_ias_acq_i`
- `Colimata/CON_AP_button_ias_acq_lgt_i`
- `Colimata/CON_AP_button_ias_hold_byap_i`
- `Colimata/CON_AP_button_ias_hold_byap_lgt_i`
- `Colimata/CON_AP_button_ias_hold_i`
- `Colimata/CON_AP_button_ias_hold_lgt_i`
- `Colimata/CON_AP_button_ins_i`
- `Colimata/CON_AP_button_ins_lgt_i`
- `Colimata/CON_AP_button_land_ACQ_lgt_i`
- `Colimata/CON_AP_button_land_i`
- `Colimata/CON_AP_button_land_lgt_i`
- `Colimata/CON_AP_button_mach_hold_byap_i`
- `Colimata/CON_AP_button_mach_hold_byap_lgt_i`
- `Colimata/CON_AP_button_mach_hold_i`
- `Colimata/CON_AP_button_mach_hold_lgt_i`
- `Colimata/CON_AP_button_max_climb_i`
- `Colimata/CON_AP_button_max_climb_lgt_i`
- `Colimata/CON_AP_button_max_cruise_i`
- `Colimata/CON_AP_button_max_cruise_lgt_i`
- `Colimata/CON_AP_button_pitch_hold_i`
- `Colimata/CON_AP_button_pitch_hold_lgt_i`
- `Colimata/CON_AP_button_trk_hdg_i`
- `Colimata/CON_AP_button_trk_hdg_lgt_i`
- `Colimata/CON_AP_button_turbulence_i`
- `Colimata/CON_AP_button_turbulence_lgt_i`
- `Colimata/CON_AP_button_vert_speed_i`
- `Colimata/CON_AP_button_vert_speed_lgt_i`
- `Colimata/CON_AP_button_vor_loc_ACQ_lgt_i`
- `Colimata/CON_AP_button_vor_loc_i`
- `Colimata/CON_AP_button_vor_loc_lgt_i`
- `Colimata/CON_AP_lgt_AP1_i`
- `Colimata/CON_AP_lgt_AP2_i`
- `Colimata/CON_AP_lgt_AT1_i`
- `Colimata/CON_AP_lgt_AT2_i`
- `Colimata/CON_AP_lgt_FD1_i`
- `Colimata/CON_AP_lgt_FD2_i`
- `Colimata/CON_AP_sw_ALT_select_ft_i`
- `Colimata/CON_AP_sw_AP1_i`
- `Colimata/CON_AP_sw_AP2_i`
- `Colimata/CON_AP_sw_AT1_i`
- `Colimata/CON_AP_sw_AT2_i`
- `Colimata/CON_AP_sw_AT_knots_i`
- `Colimata/CON_AP_sw_FD1_i`
- `Colimata/CON_AP_sw_FD2_i`
- `Colimata/CON_AP_sw_ap1_hdg_trk_DISPLAY_i`
- `Colimata/CON_AP_sw_ap1_hdg_trk_to_i`
- `Colimata/CON_AP_sw_ap1_vor_loc_deg_i`
- `Colimata/CON_AP_sw_ap2_hdg_trk_DISPLAY_i`
- `Colimata/CON_AP_sw_ap2_hdg_trk_to_i`
- `Colimata/CON_AP_sw_ap2_vor_loc_deg_i`

### `A_DOORS` — 14 patterns
- `Colimata/CON_A_DOORS_RAT_f`
- `Colimata/CON_A_DOORS_cargo_vf`
- `Colimata/CON_A_DOORS_elec_panel_f`
- `Colimata/CON_A_DOORS_fuel_panel_L_f`
- `Colimata/CON_A_DOORS_fuel_panel_R_f`
- `Colimata/CON_A_DOORS_main_gear_L_f`
- `Colimata/CON_A_DOORS_main_gear_R_f`
- `Colimata/CON_A_DOORS_nose_gear_f`
- `Colimata/CON_A_DOORS_passenger_vf`
- `Colimata/CON_A_DOORS_tail_gear_f`
- `Colimata/CON_A_DOORS_toilet_door_anim_f`
- `Colimata/CON_A_DOORS_toilet_door_sw_i`
- `Colimata/CON_A_DOORS_toilet_panel_f`
- `Colimata/CON_A_DOORS_toilet_squash_sw_i`

### `A_ENG` — 10 patterns
- `Colimata/CON_A_ENG_access_doors_deg_vf`
- `Colimata/CON_A_ENG_fan_deg_vf`
- `Colimata/CON_A_ENG_firedoors_deg_vf`
- `Colimata/CON_A_ENG_intake_ramp_front_deg_vf`
- `Colimata/CON_A_ENG_intake_ramp_rear_deg_vf`
- `Colimata/CON_A_ENG_nozzle_primary_pct_vf`
- `Colimata/CON_A_ENG_nozzle_secondary_deg_vf`
- `Colimata/CON_A_ENG_spdoor_inlet_deg_vf`
- `Colimata/CON_A_ENG_spill_door_deg_vf`
- `Colimata/CON_A_ENG_turbine_deg_vf`

### `A_FCTRL` — 8 patterns
- `Colimata/CON_A_FCTRL_elevon_L_inner_f`
- `Colimata/CON_A_FCTRL_elevon_L_middle_f`
- `Colimata/CON_A_FCTRL_elevon_L_outer_f`
- `Colimata/CON_A_FCTRL_elevon_R_inner_f`
- `Colimata/CON_A_FCTRL_elevon_R_middle_f`
- `Colimata/CON_A_FCTRL_elevon_R_outer_f`
- `Colimata/CON_A_FCTRL_rudder_lower_f`
- `Colimata/CON_A_FCTRL_rudder_upper_f`

### `A_LGEAR` — 21 patterns
- `Colimata/CON_A_LGEAR_main_brakes_hot_L_f`
- `Colimata/CON_A_LGEAR_main_brakes_hot_R_f`
- `Colimata/CON_A_LGEAR_main_damping_L_f`
- `Colimata/CON_A_LGEAR_main_damping_R_f`
- `Colimata/CON_A_LGEAR_main_eagle_claw_L_f`
- `Colimata/CON_A_LGEAR_main_eagle_claw_R_f`
- `Colimata/CON_A_LGEAR_main_roll_deg_L_f`
- `Colimata/CON_A_LGEAR_main_roll_deg_R_f`
- `Colimata/CON_A_LGEAR_main_strut_L_f`
- `Colimata/CON_A_LGEAR_main_strut_R_f`
- `Colimata/CON_A_LGEAR_main_tire_blowup_L_vi`
- `Colimata/CON_A_LGEAR_main_tire_blowup_R_vi`
- `Colimata/CON_A_LGEAR_nose_damping_f`
- `Colimata/CON_A_LGEAR_nose_roll_deg_f`
- `Colimata/CON_A_LGEAR_nose_strut_f`
- `Colimata/CON_A_LGEAR_nose_tire_blowup_i`
- `Colimata/CON_A_LGEAR_nose_w_steer_deg_f`
- `Colimata/CON_A_LGEAR_tail_damping_f`
- `Colimata/CON_A_LGEAR_tail_roll_deg_f`
- `Colimata/CON_A_LGEAR_tail_strut_f`
- `Colimata/CON_A_LGEAR_tail_tire_blowup_i`

### `A_MORE` — 26 patterns
- `Colimata/CON_A_MORE_KILL_cabin_f`
- `Colimata/CON_A_MORE_KILL_eng_L05_f`
- `Colimata/CON_A_MORE_KILL_eng_inside_f`
- `Colimata/CON_A_MORE_KILL_engin_panel_f`
- `Colimata/CON_A_MORE_KILL_gear_bays_f`
- `Colimata/CON_A_MORE_KILL_lg_f`
- `Colimata/CON_A_MORE_KILL_screws_f`
- `Colimata/CON_A_MORE_LOAD_cabin_f`
- `Colimata/CON_A_MORE_LOAD_eng_inside_f`
- `Colimata/CON_A_MORE_LOAD_gear_bays_f`
- `Colimata/CON_A_MORE_LOAD_lg_f`
- `Colimata/CON_A_MORE_RAT_prop_anim_f`
- `Colimata/CON_A_MORE_RAT_strut_anim_f`
- `Colimata/CON_A_MORE_land_light_L_anim_f`
- `Colimata/CON_A_MORE_land_light_L_vf`
- `Colimata/CON_A_MORE_land_light_R_anim_f`
- `Colimata/CON_A_MORE_land_light_R_vf`
- `Colimata/CON_A_MORE_nose_deg_f`
- `Colimata/CON_A_MORE_nose_visor_anim_f`
- `Colimata/CON_A_MORE_rudder_light_vf`
- `Colimata/CON_A_MORE_taxi_light_L_anim_f`
- `Colimata/CON_A_MORE_taxi_light_L_vf`
- `Colimata/CON_A_MORE_taxi_light_R_anim_f`
- `Colimata/CON_A_MORE_taxi_light_R_vf`
- `Colimata/CON_A_MORE_taxi_turn_L_vf`
- `Colimata/CON_A_MORE_taxi_turn_R_vf`

### `CC_ADC` — 6 patterns
- `Colimata/CON_CC_ADC_lights_i`
- `Colimata/CON_CC_ADC_test_L_mode_i`
- `Colimata/CON_CC_ADC_test_L_on_off_i`
- `Colimata/CON_CC_ADC_test_R_mode_i`
- `Colimata/CON_CC_ADC_test_R_on_off_i`
- `Colimata/CON_CC_ADC_test_grnd_horn_i`

### `CC_ADF` — 8 patterns
- `Colimata/CON_CC_ADF_adf1_sw_10kHz_i`
- `Colimata/CON_CC_ADF_adf1_sw_1kHz_i`
- `Colimata/CON_CC_ADF_adf2_sw_10kHz_i`
- `Colimata/CON_CC_ADF_adf2_sw_1kHz_i`
- `Colimata/CON_CC_ADF_sw_adf1_test_i`
- `Colimata/CON_CC_ADF_sw_adf2_test_i`
- `Colimata/CON_CC_ADF_sw_bfo1_i`
- `Colimata/CON_CC_ADF_sw_bfo2_i`

### `CC_APCTRL` — 3 patterns
- `Colimata/CON_CC_APCTRL_autothrottle_up_dwn_f`
- `Colimata/CON_CC_APCTRL_nose_up_dwn_f`
- `Colimata/CON_CC_APCTRL_turn_f`

### `CC_AUDIO` — 16 patterns
- `Colimata/CON_CC_AUDIO_lgt_hf_<N>_i`
- `Colimata/CON_CC_AUDIO_lgt_pa_i`
- `Colimata/CON_CC_AUDIO_lgt_vhf_<N>_i`
- `Colimata/CON_CC_AUDIO_lgt_voice_i`
- `Colimata/CON_CC_AUDIO_sw_boom_i`
- `Colimata/CON_CC_AUDIO_sw_hf_<N>_i`
- `Colimata/CON_CC_AUDIO_sw_pa_i`
- `Colimata/CON_CC_AUDIO_sw_rot_adf_<N>_f`
- `Colimata/CON_CC_AUDIO_sw_rot_hf_<N>_f`
- `Colimata/CON_CC_AUDIO_sw_rot_int_f`
- `Colimata/CON_CC_AUDIO_sw_rot_mkr_f`
- `Colimata/CON_CC_AUDIO_sw_rot_nav_<N>_f`
- `Colimata/CON_CC_AUDIO_sw_rot_vhf_<N>_f`
- `Colimata/CON_CC_AUDIO_sw_rt_int_i`
- `Colimata/CON_CC_AUDIO_sw_vhf_<N>_i`
- `Colimata/CON_CC_AUDIO_sw_voice_i`

### `CC_AUDIO2` — 16 patterns
- `Colimata/CON_CC_AUDIO2_lgt_hf_<N>_i`
- `Colimata/CON_CC_AUDIO2_lgt_pa_i`
- `Colimata/CON_CC_AUDIO2_lgt_vhf_<N>_i`
- `Colimata/CON_CC_AUDIO2_lgt_voice_i`
- `Colimata/CON_CC_AUDIO2_sw_boom_i`
- `Colimata/CON_CC_AUDIO2_sw_hf_<N>_i`
- `Colimata/CON_CC_AUDIO2_sw_pa_i`
- `Colimata/CON_CC_AUDIO2_sw_rot_adf_<N>_f`
- `Colimata/CON_CC_AUDIO2_sw_rot_hf_<N>_f`
- `Colimata/CON_CC_AUDIO2_sw_rot_int_f`
- `Colimata/CON_CC_AUDIO2_sw_rot_mkr_f`
- `Colimata/CON_CC_AUDIO2_sw_rot_nav_<N>_f`
- `Colimata/CON_CC_AUDIO2_sw_rot_vhf_<N>_f`
- `Colimata/CON_CC_AUDIO2_sw_rt_int_i`
- `Colimata/CON_CC_AUDIO2_sw_vhf_<N>_i`
- `Colimata/CON_CC_AUDIO2_sw_voice_i`

### `CC_BRAKES` — 2 patterns
- `Colimata/CON_CC_BRAKES_lever_animation_f`
- `Colimata/CON_CC_BRAKES_lever_i`

### `CC_CDSPL` — 4 patterns
- `Colimata/CON_CC_CDSPL_disp_set_i`
- `Colimata/CON_CC_CDSPL_mode_i`
- `Colimata/CON_CC_CDSPL_on_off_i`
- `Colimata/CON_CC_CDSPL_set_i`

### `CC_COM` — 18 patterns
- `Colimata/CON_CC_COM_hf1_sw_00005kHz_i`
- `Colimata/CON_CC_COM_hf1_sw_100kHz_i`
- `Colimata/CON_CC_COM_hf1_sw_on_off_i`
- `Colimata/CON_CC_COM_hf1_sw_rf_sens_f`
- `Colimata/CON_CC_COM_hf2_sw_00005kHz_i`
- `Colimata/CON_CC_COM_hf2_sw_100kHz_i`
- `Colimata/CON_CC_COM_hf2_sw_on_off_i`
- `Colimata/CON_CC_COM_hf2_sw_rf_sens_f`
- `Colimata/CON_CC_COM_lgt_com1_L_i`
- `Colimata/CON_CC_COM_lgt_com1_R_i`
- `Colimata/CON_CC_COM_lgt_com2_L_i`
- `Colimata/CON_CC_COM_lgt_com2_R_i`
- `Colimata/CON_CC_COM_vhf1_sw_00005MHz_i`
- `Colimata/CON_CC_COM_vhf1_sw_x100MHz_i`
- `Colimata/CON_CC_COM_vhf2_sw_00005MHz_i`
- `Colimata/CON_CC_COM_vhf2_sw_tfr_L_R_i`
- `Colimata/CON_CC_COM_vhf2_sw_x100MHz_i`
- `Colimata/CON_CC_COM_vhf_sw_tfr_L_R_i`

### `CC_COM2` — 6 patterns
- `Colimata/CON_CC_COM2_vhf3_sw_00005MHz_i`
- `Colimata/CON_CC_COM2_vhf3_sw_x100MHz_i`
- `Colimata/CON_CC_COM2_vhf4_sw_00005MHz_i`
- `Colimata/CON_CC_COM2_vhf4_sw_tfr_L_R_i`
- `Colimata/CON_CC_COM2_vhf4_sw_x100MHz_i`
- `Colimata/CON_CC_COM2_vhf_sw_tfr_L_R_i`

### `CC_EMERG` — 11 patterns
- `Colimata/CON_CC_EMERG_lg_cover_anim_f`
- `Colimata/CON_CC_EMERG_lg_lever_anim_f`
- `Colimata/CON_CC_EMERG_nose_visor_anim_f`
- `Colimata/CON_CC_EMERG_sw_lg_cover_i`
- `Colimata/CON_CC_EMERG_sw_lg_lever_i`
- `Colimata/CON_CC_EMERG_sw_nose_125_anim_f`
- `Colimata/CON_CC_EMERG_sw_nose_5_anim_f`
- `Colimata/CON_CC_EMERG_sw_nose_<N>_i`
- `Colimata/CON_CC_EMERG_sw_nose_visor_i`
- `Colimata/CON_CC_EMERG_sw_visor_anim_f`
- `Colimata/CON_CC_EMERG_sw_visor_i`

### `CC_ETRIM` — 3 patterns
- `Colimata/CON_CC_ETRIM_pitch_f`
- `Colimata/CON_CC_ETRIM_roll_f`
- `Colimata/CON_CC_ETRIM_yaw_f`

### `CC_INS1` — 50 patterns
- `Colimata/CON_CC_INS1_L_display_NS_i`
- `Colimata/CON_CC_INS1_L_display_marks_b`
- `Colimata/CON_CC_INS1_L_display_value_b`
- `Colimata/CON_CC_INS1_R_display_WE_i`
- `Colimata/CON_CC_INS1_R_display_marks_b`
- `Colimata/CON_CC_INS1_R_display_value_b`
- `Colimata/CON_CC_INS1_lgt_alert_i`
- `Colimata/CON_CC_INS1_lgt_b0_i`
- `Colimata/CON_CC_INS1_lgt_b1_i`
- `Colimata/CON_CC_INS1_lgt_b2_i`
- `Colimata/CON_CC_INS1_lgt_b3_i`
- `Colimata/CON_CC_INS1_lgt_b4_i`
- `Colimata/CON_CC_INS1_lgt_b5_i`
- `Colimata/CON_CC_INS1_lgt_b6_i`
- `Colimata/CON_CC_INS1_lgt_b7_i`
- `Colimata/CON_CC_INS1_lgt_b8_i`
- `Colimata/CON_CC_INS1_lgt_b9_i`
- `Colimata/CON_CC_INS1_lgt_bat_i`
- `Colimata/CON_CC_INS1_lgt_clear_i`
- `Colimata/CON_CC_INS1_lgt_hold_i`
- `Colimata/CON_CC_INS1_lgt_insert_i`
- `Colimata/CON_CC_INS1_lgt_remote_i`
- `Colimata/CON_CC_INS1_lgt_warn_i`
- `Colimata/CON_CC_INS1_lgt_wyptchg_i`
- `Colimata/CON_CC_INS1_sw_<N>_f`
- `Colimata/CON_CC_INS1_sw_MAIN_mode_i`
- `Colimata/CON_CC_INS1_sw_alert_i`
- `Colimata/CON_CC_INS1_sw_auto_man_i`
- `Colimata/CON_CC_INS1_sw_b0_i`
- `Colimata/CON_CC_INS1_sw_b1_i`
- `Colimata/CON_CC_INS1_sw_b2_i`
- `Colimata/CON_CC_INS1_sw_b3_i`
- `Colimata/CON_CC_INS1_sw_b4_i`
- `Colimata/CON_CC_INS1_sw_b5_i`
- `Colimata/CON_CC_INS1_sw_b6_i`
- `Colimata/CON_CC_INS1_sw_b7_i`
- `Colimata/CON_CC_INS1_sw_b8_i`
- `Colimata/CON_CC_INS1_sw_b9_i`
- `Colimata/CON_CC_INS1_sw_b_wypt_chg_i`
- `Colimata/CON_CC_INS1_sw_bat_i`
- `Colimata/CON_CC_INS1_sw_clear_i`
- `Colimata/CON_CC_INS1_sw_hold_i`
- `Colimata/CON_CC_INS1_sw_insert_i`
- `Colimata/CON_CC_INS1_sw_inst_lgt_i`
- `Colimata/CON_CC_INS1_sw_next_prev_wypt_i`
- `Colimata/CON_CC_INS1_sw_popup_f`
- `Colimata/CON_CC_INS1_sw_remote_i`
- `Colimata/CON_CC_INS1_sw_warn_i`
- `Colimata/CON_CC_INS1_sw_wayp_inc_dec_i`
- `Colimata/CON_CC_INS1_waypoints_b`

### `CC_INS2` — 49 patterns
- `Colimata/CON_CC_INS2_L_display_NS_i`
- `Colimata/CON_CC_INS2_L_display_marks_b`
- `Colimata/CON_CC_INS2_L_display_value_b`
- `Colimata/CON_CC_INS2_R_display_WE_i`
- `Colimata/CON_CC_INS2_R_display_marks_b`
- `Colimata/CON_CC_INS2_R_display_value_b`
- `Colimata/CON_CC_INS2_lgt_alert_i`
- `Colimata/CON_CC_INS2_lgt_b0_i`
- `Colimata/CON_CC_INS2_lgt_b1_i`
- `Colimata/CON_CC_INS2_lgt_b2_i`
- `Colimata/CON_CC_INS2_lgt_b3_i`
- `Colimata/CON_CC_INS2_lgt_b4_i`
- `Colimata/CON_CC_INS2_lgt_b5_i`
- `Colimata/CON_CC_INS2_lgt_b6_i`
- `Colimata/CON_CC_INS2_lgt_b7_i`
- `Colimata/CON_CC_INS2_lgt_b8_i`
- `Colimata/CON_CC_INS2_lgt_b9_i`
- `Colimata/CON_CC_INS2_lgt_bat_i`
- `Colimata/CON_CC_INS2_lgt_clear_i`
- `Colimata/CON_CC_INS2_lgt_hold_i`
- `Colimata/CON_CC_INS2_lgt_insert_i`
- `Colimata/CON_CC_INS2_lgt_remote_i`
- `Colimata/CON_CC_INS2_lgt_warn_i`
- `Colimata/CON_CC_INS2_lgt_wyptchg_i`
- `Colimata/CON_CC_INS2_sw_<N>_f`
- `Colimata/CON_CC_INS2_sw_MAIN_mode_i`
- `Colimata/CON_CC_INS2_sw_alert_i`
- `Colimata/CON_CC_INS2_sw_auto_man_i`
- `Colimata/CON_CC_INS2_sw_b0_i`
- `Colimata/CON_CC_INS2_sw_b1_i`
- `Colimata/CON_CC_INS2_sw_b2_i`
- `Colimata/CON_CC_INS2_sw_b3_i`
- `Colimata/CON_CC_INS2_sw_b4_i`
- `Colimata/CON_CC_INS2_sw_b5_i`
- `Colimata/CON_CC_INS2_sw_b6_i`
- `Colimata/CON_CC_INS2_sw_b7_i`
- `Colimata/CON_CC_INS2_sw_b8_i`
- `Colimata/CON_CC_INS2_sw_b9_i`
- `Colimata/CON_CC_INS2_sw_b_wypt_chg_i`
- `Colimata/CON_CC_INS2_sw_bat_i`
- `Colimata/CON_CC_INS2_sw_clear_i`
- `Colimata/CON_CC_INS2_sw_hold_i`
- `Colimata/CON_CC_INS2_sw_insert_i`
- `Colimata/CON_CC_INS2_sw_next_prev_wypt_i`
- `Colimata/CON_CC_INS2_sw_popup_f`
- `Colimata/CON_CC_INS2_sw_remote_i`
- `Colimata/CON_CC_INS2_sw_warn_i`
- `Colimata/CON_CC_INS2_sw_wayp_inc_dec_i`
- `Colimata/CON_CC_INS2_waypoints_b`

### `CC_INS3` — 49 patterns
- `Colimata/CON_CC_INS3_L_display_NS_i`
- `Colimata/CON_CC_INS3_L_display_marks_b`
- `Colimata/CON_CC_INS3_L_display_value_b`
- `Colimata/CON_CC_INS3_R_display_WE_i`
- `Colimata/CON_CC_INS3_R_display_marks_b`
- `Colimata/CON_CC_INS3_R_display_value_b`
- `Colimata/CON_CC_INS3_lgt_alert_i`
- `Colimata/CON_CC_INS3_lgt_b0_i`
- `Colimata/CON_CC_INS3_lgt_b1_i`
- `Colimata/CON_CC_INS3_lgt_b2_i`
- `Colimata/CON_CC_INS3_lgt_b3_i`
- `Colimata/CON_CC_INS3_lgt_b4_i`
- `Colimata/CON_CC_INS3_lgt_b5_i`
- `Colimata/CON_CC_INS3_lgt_b6_i`
- `Colimata/CON_CC_INS3_lgt_b7_i`
- `Colimata/CON_CC_INS3_lgt_b8_i`
- `Colimata/CON_CC_INS3_lgt_b9_i`
- `Colimata/CON_CC_INS3_lgt_bat_i`
- `Colimata/CON_CC_INS3_lgt_clear_i`
- `Colimata/CON_CC_INS3_lgt_hold_i`
- `Colimata/CON_CC_INS3_lgt_insert_i`
- `Colimata/CON_CC_INS3_lgt_remote_i`
- `Colimata/CON_CC_INS3_lgt_warn_i`
- `Colimata/CON_CC_INS3_lgt_wyptchg_i`
- `Colimata/CON_CC_INS3_sw_<N>_f`
- `Colimata/CON_CC_INS3_sw_MAIN_mode_i`
- `Colimata/CON_CC_INS3_sw_alert_i`
- `Colimata/CON_CC_INS3_sw_auto_man_i`
- `Colimata/CON_CC_INS3_sw_b0_i`
- `Colimata/CON_CC_INS3_sw_b1_i`
- `Colimata/CON_CC_INS3_sw_b2_i`
- `Colimata/CON_CC_INS3_sw_b3_i`
- `Colimata/CON_CC_INS3_sw_b4_i`
- `Colimata/CON_CC_INS3_sw_b5_i`
- `Colimata/CON_CC_INS3_sw_b6_i`
- `Colimata/CON_CC_INS3_sw_b7_i`
- `Colimata/CON_CC_INS3_sw_b8_i`
- `Colimata/CON_CC_INS3_sw_b9_i`
- `Colimata/CON_CC_INS3_sw_b_wypt_chg_i`
- `Colimata/CON_CC_INS3_sw_bat_i`
- `Colimata/CON_CC_INS3_sw_clear_i`
- `Colimata/CON_CC_INS3_sw_hold_i`
- `Colimata/CON_CC_INS3_sw_insert_i`
- `Colimata/CON_CC_INS3_sw_next_prev_wypt_i`
- `Colimata/CON_CC_INS3_sw_popup_f`
- `Colimata/CON_CC_INS3_sw_remote_i`
- `Colimata/CON_CC_INS3_sw_warn_i`
- `Colimata/CON_CC_INS3_sw_wayp_inc_dec_i`
- `Colimata/CON_CC_INS3_waypoints_b`

### `CC_SELCAL` — 3 patterns
- `Colimata/CON_CC_SELCAL_marker_i`
- `Colimata/CON_CC_SELCAL_source_L_i`
- `Colimata/CON_CC_SELCAL_source_R_i`

### `CC_STOW` — 2 patterns
- `Colimata/CON_CC_STOW_0_anim_f`
- `Colimata/CON_CC_STOW_<N>_i`

### `CC_TEMP` — 9 patterns
- `Colimata/CON_CC_TEMP_FLAG_isa_red_i`
- `Colimata/CON_CC_TEMP_FLAG_static_red_i`
- `Colimata/CON_CC_TEMP_FLAG_total_red_i`
- `Colimata/CON_CC_TEMP_isa_deg_i`
- `Colimata/CON_CC_TEMP_isa_plus_minus_i`
- `Colimata/CON_CC_TEMP_static_deg_i`
- `Colimata/CON_CC_TEMP_static_plus_minus_i`
- `Colimata/CON_CC_TEMP_total_deg_i`
- `Colimata/CON_CC_TEMP_total_plus_minus_i`

### `CC_THRO` — 20 patterns
- `Colimata/CON_CC_THRO_autothrottle_off_i`
- `Colimata/CON_CC_THRO_eng1_lever_idle_i`
- `Colimata/CON_CC_THRO_eng2_lever_idle_i`
- `Colimata/CON_CC_THRO_eng3_lever_idle_i`
- `Colimata/CON_CC_THRO_eng4_lever_idle_i`
- `Colimata/CON_CC_THRO_lever_index_f`
- `Colimata/CON_CC_THRO_position_eng1_pct_f`
- `Colimata/CON_CC_THRO_position_eng2_pct_f`
- `Colimata/CON_CC_THRO_position_eng3_pct_f`
- `Colimata/CON_CC_THRO_position_eng4_pct_f`
- `Colimata/CON_CC_THRO_position_pct_f`
- `Colimata/CON_CC_THRO_reverser_eng1_pct_f`
- `Colimata/CON_CC_THRO_reverser_eng2_pct_f`
- `Colimata/CON_CC_THRO_reverser_eng3_pct_f`
- `Colimata/CON_CC_THRO_reverser_eng4_pct_f`
- `Colimata/CON_CC_THRO_reverser_on_off_i`
- `Colimata/CON_CC_THRO_sw_CTY1_i`
- `Colimata/CON_CC_THRO_sw_CTY2_i`
- `Colimata/CON_CC_THRO_sw_CTY3_i`
- `Colimata/CON_CC_THRO_sw_CTY4_i`

### `CC_TRANS` — 5 patterns
- `Colimata/CON_CC_TRANS_code_<N>_i`
- `Colimata/CON_CC_TRANS_light_f`
- `Colimata/CON_CC_TRANS_sw_alt_on_off_i`
- `Colimata/CON_CC_TRANS_sw_on_stby_i`
- `Colimata/CON_CC_TRANS_sw_reply_i`

### `CC_WIPERS` — 5 patterns
- `Colimata/CON_CC_WIPERS_baulk_ovrrde_i`
- `Colimata/CON_CC_WIPERS_mode_L_i`
- `Colimata/CON_CC_WIPERS_mode_R_i`
- `Colimata/CON_CC_WIPERS_rain_repel_L_i`
- `Colimata/CON_CC_WIPERS_rain_repel_R_i`

### `CC_WXRAD` — 4 patterns
- `Colimata/CON_CC_WXRAD_antenna_i`
- `Colimata/CON_CC_WXRAD_gain_f`
- `Colimata/CON_CC_WXRAD_sys_1_<N>_i`
- `Colimata/CON_CC_WXRAD_tilt_f`

### `CON_reserve_10_f` — 1 patterns
- `Colimata/CON_reserve_<N>_f`

### `CON_reserve_11_f` — 1 patterns
- `Colimata/CON_reserve_<N>_f`

### `CON_reserve_12_f` — 1 patterns
- `Colimata/CON_reserve_<N>_f`

### `CON_reserve_1_i` — 1 patterns
- `Colimata/CON_reserve_<N>_i`

### `CON_reserve_2_i` — 1 patterns
- `Colimata/CON_reserve_<N>_i`

### `CON_reserve_3_i` — 1 patterns
- `Colimata/CON_reserve_<N>_i`

### `CON_reserve_4_i` — 1 patterns
- `Colimata/CON_reserve_<N>_i`

### `CON_reserve_5_i` — 1 patterns
- `Colimata/CON_reserve_<N>_i`

### `CON_reserve_6_i` — 1 patterns
- `Colimata/CON_reserve_<N>_i`

### `CON_reserve_7_f` — 1 patterns
- `Colimata/CON_reserve_<N>_f`

### `CON_reserve_8_f` — 1 patterns
- `Colimata/CON_reserve_<N>_f`

### `CON_reserve_9_f` — 1 patterns
- `Colimata/CON_reserve_<N>_f`

### `EG_BLEED` — 9 patterns
- `Colimata/CON_EG_BLEED_lgt_lamp_temp_f`
- `Colimata/CON_EG_BLEED_sw_bleed_valve_<N>_i`
- `Colimata/CON_EG_BLEED_sw_cond_valve_<N>_i`
- `Colimata/CON_EG_BLEED_sw_cross_bleed_<N>_i`
- `Colimata/CON_EG_BLEED_sw_fuel_v_1_cover_i`
- `Colimata/CON_EG_BLEED_sw_fuel_v_2_cover_i`
- `Colimata/CON_EG_BLEED_sw_fuel_v_3_cover_i`
- `Colimata/CON_EG_BLEED_sw_fuel_v_4_cover_i`
- `Colimata/CON_EG_BLEED_sw_fuel_valve_<N>_i`

### `EG_CPR` — 44 patterns
- `Colimata/CON_EG_CPR_sw_CLOCK_bright_f`
- `Colimata/CON_EG_CPR_sw_CLOCK_mode_i`
- `Colimata/CON_EG_CPR_sw_CLOCK_reset_i`
- `Colimata/CON_EG_CPR_sw_CLOCK_stop_i`
- `Colimata/CON_EG_CPR_sw_CLOCK_timer_i`
- `Colimata/CON_EG_CPR_sw_air_door_<N>_i`
- `Colimata/CON_EG_CPR_sw_brake_T_1_aft_i`
- `Colimata/CON_EG_CPR_sw_brake_T_1_fwd_i`
- `Colimata/CON_EG_CPR_sw_brake_T_2_aft_i`
- `Colimata/CON_EG_CPR_sw_brake_T_2_fwd_i`
- `Colimata/CON_EG_CPR_sw_brake_T_3_aft_i`
- `Colimata/CON_EG_CPR_sw_brake_T_3_fwd_i`
- `Colimata/CON_EG_CPR_sw_brake_T_4_aft_i`
- `Colimata/CON_EG_CPR_sw_brake_T_4_fwd_i`
- `Colimata/CON_EG_CPR_sw_brake_fans_i`
- `Colimata/CON_EG_CPR_sw_brake_test_reset_i`
- `Colimata/CON_EG_CPR_sw_disch_sys1_i`
- `Colimata/CON_EG_CPR_sw_disch_sys2_i`
- `Colimata/CON_EG_CPR_sw_dischsys_L_i`
- `Colimata/CON_EG_CPR_sw_dischsys_R_i`
- `Colimata/CON_EG_CPR_sw_dischsys_res_i`
- `Colimata/CON_EG_CPR_sw_discsys_all1_f`
- `Colimata/CON_EG_CPR_sw_discsys_all2_f`
- `Colimata/CON_EG_CPR_sw_ditch_1_cover_i`
- `Colimata/CON_EG_CPR_sw_ditch_2_cover_i`
- `Colimata/CON_EG_CPR_sw_ditch_<N>_i`
- `Colimata/CON_EG_CPR_sw_ditch_em_cov_i`
- `Colimata/CON_EG_CPR_sw_ditch_em_i`
- `Colimata/CON_EG_CPR_sw_ecs_hi_lo_i`
- `Colimata/CON_EG_CPR_sw_ecs_rot_i`
- `Colimata/CON_EG_CPR_sw_eng14_grd_i`
- `Colimata/CON_EG_CPR_sw_eng23_grd_i`
- `Colimata/CON_EG_CPR_sw_eng4_limit_i`
- `Colimata/CON_EG_CPR_sw_eng_cg_cover_i`
- `Colimata/CON_EG_CPR_sw_eng_cg_i`
- `Colimata/CON_EG_CPR_sw_eng_recirc_<N>_i`
- `Colimata/CON_EG_CPR_sw_flt_rev_arm_i`
- `Colimata/CON_EG_CPR_sw_fuel_heat_<N>_i`
- `Colimata/CON_EG_CPR_sw_grd_hyd_rot_i`
- `Colimata/CON_EG_CPR_sw_grnd_press_i`
- `Colimata/CON_EG_CPR_sw_lights_test_i`
- `Colimata/CON_EG_CPR_sw_nasu_test_i`
- `Colimata/CON_EG_CPR_sw_nozzle_ovrd_f`
- `Colimata/CON_EG_CPR_sw_pump_<N>_i`

### `EG_EBC` — 7 patterns
- `Colimata/CON_EG_EBC_sw_fans_fwd_extract_L_i`
- `Colimata/CON_EG_EBC_sw_fans_fwd_extract_R_i`
- `Colimata/CON_EG_EBC_sw_fans_fwd_supply_i`
- `Colimata/CON_EG_EBC_sw_fans_rear_extr_L_i`
- `Colimata/CON_EG_EBC_sw_fans_rear_extr_R_i`
- `Colimata/CON_EG_EBC_sw_fans_rear_extr_S_i`
- `Colimata/CON_EG_EBC_sw_fwd_emerg_relief_i`

### `EG_ELEC` — 21 patterns
- `Colimata/CON_EG_ELEC_lgt_gen_1_sync_f`
- `Colimata/CON_EG_ELEC_lgt_gen_2_sync_f`
- `Colimata/CON_EG_ELEC_lgt_gen_3_sync_f`
- `Colimata/CON_EG_ELEC_lgt_gen_4_sync_f`
- `Colimata/CON_EG_ELEC_lgt_lamp_elec_f`
- `Colimata/CON_EG_ELEC_sw_btb_<N>_i`
- `Colimata/CON_EG_ELEC_sw_btb_cover_<N>_i`
- `Colimata/CON_EG_ELEC_sw_csd_1_dis_cover_i`
- `Colimata/CON_EG_ELEC_sw_csd_1_disconn_i`
- `Colimata/CON_EG_ELEC_sw_csd_2_dis_cover_i`
- `Colimata/CON_EG_ELEC_sw_csd_2_disconn_i`
- `Colimata/CON_EG_ELEC_sw_csd_3_dis_cover_i`
- `Colimata/CON_EG_ELEC_sw_csd_3_disconn_i`
- `Colimata/CON_EG_ELEC_sw_csd_4_dis_cover_i`
- `Colimata/CON_EG_ELEC_sw_csd_4_disconn_i`
- `Colimata/CON_EG_ELEC_sw_gen_sel_<N>_i`
- `Colimata/CON_EG_ELEC_sw_ground_power_i`
- `Colimata/CON_EG_ELEC_sw_kvar_i`
- `Colimata/CON_EG_ELEC_sw_p_assist_<N>_i`
- `Colimata/CON_EG_ELEC_sw_pusharm_<N>_i`
- `Colimata/CON_EG_ELEC_sw_ssb_i`

### `EG_ELEC2` — 15 patterns
- `Colimata/CON_EG_ELEC2_lgt_lamp_elec_f`
- `Colimata/CON_EG_ELEC2_sw_BATTERY_<N>_i`
- `Colimata/CON_EG_ELEC2_sw_ac_bus_<N>_i`
- `Colimata/CON_EG_ELEC2_sw_ac_rotary_i`
- `Colimata/CON_EG_ELEC2_sw_dc_rotary_i`
- `Colimata/CON_EG_ELEC2_sw_em_gen_L_cover_i`
- `Colimata/CON_EG_ELEC2_sw_em_gen_R_cover_i`
- `Colimata/CON_EG_ELEC2_sw_emerg_gen_L_i`
- `Colimata/CON_EG_ELEC2_sw_emerg_gen_R_i`
- `Colimata/CON_EG_ELEC2_sw_galley_<N>_i`
- `Colimata/CON_EG_ELEC2_sw_lights_aft_i`
- `Colimata/CON_EG_ELEC2_sw_lights_ctr_i`
- `Colimata/CON_EG_ELEC2_sw_mws_i`
- `Colimata/CON_EG_ELEC2_sw_tru_<N>_i`
- `Colimata/CON_EG_ELEC2_sw_water_htrs_i`

### `EG_ENG` — 17 patterns
- `Colimata/CON_EG_ENG_sw_air_int_1_lane_i`
- `Colimata/CON_EG_ENG_sw_air_int_2_lane_i`
- `Colimata/CON_EG_ENG_sw_air_int_3_lane_i`
- `Colimata/CON_EG_ENG_sw_air_int_4_lane_i`
- `Colimata/CON_EG_ENG_sw_air_int_hyd_<N>_i`
- `Colimata/CON_EG_ENG_sw_psi_jetpipe_<N>_f`
- `Colimata/CON_EG_ENG_sw_ramp_man_<N>_i`
- `Colimata/CON_EG_ENG_sw_spill_d_1_cover_i`
- `Colimata/CON_EG_ENG_sw_spill_d_2_cover_i`
- `Colimata/CON_EG_ENG_sw_spill_d_3_cover_i`
- `Colimata/CON_EG_ENG_sw_spill_d_4_cover_i`
- `Colimata/CON_EG_ENG_sw_spill_door_<N>_i`
- `Colimata/CON_EG_ENG_sw_spill_man_<N>_i`
- `Colimata/CON_EG_ENG_sw_test_fuel_temp_i`
- `Colimata/CON_EG_ENG_sw_test_oil_cont_i`
- `Colimata/CON_EG_ENG_sw_test_oil_press_i`
- `Colimata/CON_EG_ENG_sw_test_oil_temp_i`

### `EG_ENGI` — 10 patterns
- `Colimata/CON_EG_ENGI_lgt_lamp_roof_main_f`
- `Colimata/CON_EG_ENGI_lgt_panel_bat_f`
- `Colimata/CON_EG_ENGI_lgt_panel_cabin_pres_f`
- `Colimata/CON_EG_ENGI_lgt_panel_eng_f`
- `Colimata/CON_EG_ENGI_lgt_panel_hyd_f`
- `Colimata/CON_EG_ENGI_lgt_panel_left_low_f`
- `Colimata/CON_EG_ENGI_lgt_panel_right_low_f`
- `Colimata/CON_EG_ENGI_lgt_panel_tanks_dwn_f`
- `Colimata/CON_EG_ENGI_lgt_panel_tanks_up_f`
- `Colimata/CON_EG_ENGI_sw_lamp_roof_main_f`

### `EG_HYD` — 17 patterns
- `Colimata/CON_EG_HYD_lgt_lamp_hyd_man_f`
- `Colimata/CON_EG_HYD_sw_air_comp_i`
- `Colimata/CON_EG_HYD_sw_pump_1_gre_prot_i`
- `Colimata/CON_EG_HYD_sw_pump_1_green_i`
- `Colimata/CON_EG_HYD_sw_pump_2_gre_prot_i`
- `Colimata/CON_EG_HYD_sw_pump_2_green_i`
- `Colimata/CON_EG_HYD_sw_pump_2_yell_prot_i`
- `Colimata/CON_EG_HYD_sw_pump_2_yellow_i`
- `Colimata/CON_EG_HYD_sw_pump_3_blu_prot_i`
- `Colimata/CON_EG_HYD_sw_pump_3_blue_i`
- `Colimata/CON_EG_HYD_sw_pump_4_blu_prot_i`
- `Colimata/CON_EG_HYD_sw_pump_4_blue_i`
- `Colimata/CON_EG_HYD_sw_pump_4_yell_prot_i`
- `Colimata/CON_EG_HYD_sw_pump_4_yellow_i`
- `Colimata/CON_EG_HYD_sw_temp_select_i`
- `Colimata/CON_EG_HYD_sw_yellow_p_cover_i`
- `Colimata/CON_EG_HYD_sw_yellow_pump_i`

### `EG_LL` — 50 patterns
- `Colimata/CON_EG_LL_sw_AUDIO_boom_i`
- `Colimata/CON_EG_LL_sw_AUDIO_hf_<N>_i`
- `Colimata/CON_EG_LL_sw_AUDIO_pa_i`
- `Colimata/CON_EG_LL_sw_AUDIO_rot_adf_<N>_f`
- `Colimata/CON_EG_LL_sw_AUDIO_rot_hf_<N>_f`
- `Colimata/CON_EG_LL_sw_AUDIO_rot_int_f`
- `Colimata/CON_EG_LL_sw_AUDIO_rot_mkr_f`
- `Colimata/CON_EG_LL_sw_AUDIO_rot_nav_<N>_f`
- `Colimata/CON_EG_LL_sw_AUDIO_rot_vhf_<N>_f`
- `Colimata/CON_EG_LL_sw_AUDIO_rt_int_i`
- `Colimata/CON_EG_LL_sw_AUDIO_vhf_<N>_i`
- `Colimata/CON_EG_LL_sw_AUDIO_voice_i`
- `Colimata/CON_EG_LL_sw_RAT_1_cover_i`
- `Colimata/CON_EG_LL_sw_RAT_2_cover_i`
- `Colimata/CON_EG_LL_sw_RAT_<N>_i`
- `Colimata/CON_EG_LL_sw_aics_1_cover_i`
- `Colimata/CON_EG_LL_sw_aics_2_cover_i`
- `Colimata/CON_EG_LL_sw_aics_3_cover_i`
- `Colimata/CON_EG_LL_sw_aics_4_cover_i`
- `Colimata/CON_EG_LL_sw_aics_<N>_i`
- `Colimata/CON_EG_LL_sw_air_cond_rot_i`
- `Colimata/CON_EG_LL_sw_air_cond_test_i`
- `Colimata/CON_EG_LL_sw_art_feel_test_i`
- `Colimata/CON_EG_LL_sw_doors_reset_i`
- `Colimata/CON_EG_LL_sw_eng1_debow_i`
- `Colimata/CON_EG_LL_sw_eng1_fire_sens_i`
- `Colimata/CON_EG_LL_sw_eng1_flame_sens_i`
- `Colimata/CON_EG_LL_sw_eng1_start_valve_i`
- `Colimata/CON_EG_LL_sw_eng2_debow_i`
- `Colimata/CON_EG_LL_sw_eng2_fire_sens_i`
- `Colimata/CON_EG_LL_sw_eng2_flame_sens_i`
- `Colimata/CON_EG_LL_sw_eng2_start_valve_i`
- `Colimata/CON_EG_LL_sw_eng3_debow_i`
- `Colimata/CON_EG_LL_sw_eng3_fire_sens_i`
- `Colimata/CON_EG_LL_sw_eng3_flame_sens_i`
- `Colimata/CON_EG_LL_sw_eng3_start_valve_i`
- `Colimata/CON_EG_LL_sw_eng4_debow_i`
- `Colimata/CON_EG_LL_sw_eng4_fire_sens_i`
- `Colimata/CON_EG_LL_sw_eng4_flame_sens_i`
- `Colimata/CON_EG_LL_sw_eng4_start_valve_i`
- `Colimata/CON_EG_LL_sw_fuel_vent_test_i`
- `Colimata/CON_EG_LL_sw_ins1_mode_i`
- `Colimata/CON_EG_LL_sw_ins2_mode_i`
- `Colimata/CON_EG_LL_sw_ins3_mode_i`
- `Colimata/CON_EG_LL_sw_intake_test_<N>_i`
- `Colimata/CON_EG_LL_sw_iphone_i`
- `Colimata/CON_EG_LL_sw_limit_reset_i`
- `Colimata/CON_EG_LL_sw_oxygen_i`
- `Colimata/CON_EG_LL_sw_relight_em_bus_i`
- `Colimata/CON_EG_LL_sw_relight_rotary_i`

### `EG_RL` — 25 patterns
- `Colimata/CON_EG_RL_sw_acf_ids_button_<N>_i`
- `Colimata/CON_EG_RL_sw_acf_ids_power_i`
- `Colimata/CON_EG_RL_sw_acf_ids_rotary_i`
- `Colimata/CON_EG_RL_sw_afcs_ifm_<N>_i`
- `Colimata/CON_EG_RL_sw_afcs_test_ifm_<N>_i`
- `Colimata/CON_EG_RL_sw_afcs_tu_<N>_i`
- `Colimata/CON_EG_RL_sw_afcs_tu_mode_i`
- `Colimata/CON_EG_RL_sw_airgen_rotary_i`
- `Colimata/CON_EG_RL_sw_compass_L_dec_i`
- `Colimata/CON_EG_RL_sw_compass_L_mag_i`
- `Colimata/CON_EG_RL_sw_compass_R_dec_i`
- `Colimata/CON_EG_RL_sw_compass_R_mag_i`
- `Colimata/CON_EG_RL_sw_cvr_erase_i`
- `Colimata/CON_EG_RL_sw_cvr_test_i`
- `Colimata/CON_EG_RL_sw_eng14_noz_test_i`
- `Colimata/CON_EG_RL_sw_eng23_noz_test_i`
- `Colimata/CON_EG_RL_sw_eng_oheat_test_f`
- `Colimata/CON_EG_RL_sw_fire_ext_rotary_i`
- `Colimata/CON_EG_RL_sw_fire_nac_test_i`
- `Colimata/CON_EG_RL_sw_oxy_em_pass_cover_i`
- `Colimata/CON_EG_RL_sw_oxy_em_pass_i`
- `Colimata/CON_EG_RL_sw_oxygen_crew_rot_f`
- `Colimata/CON_EG_RL_sw_smoke_rotary_i`
- `Colimata/CON_EG_RL_sw_ukn_i`
- `Colimata/CON_EG_RL_sw_ukn_rotary_<N>_i`

### `EG_TANK` — 71 patterns
- `Colimata/CON_EG_TANK_lgt_lamp_tank_f`
- `Colimata/CON_EG_TANK_sw_01_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_02_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_03_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_04_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_05A_pump_<N>_i`
- `Colimata/CON_EG_TANK_sw_05_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_06_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_07A_pump_<N>_i`
- `Colimata/CON_EG_TANK_sw_07_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_08_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_09_10_limit_kg_i`
- `Colimata/CON_EG_TANK_sw_09_inlet_v_L_ovrd_i`
- `Colimata/CON_EG_TANK_sw_09_inlet_v_R_ovrd_i`
- `Colimata/CON_EG_TANK_sw_09_inlet_valve_L_i`
- `Colimata/CON_EG_TANK_sw_09_inlet_valve_R_i`
- `Colimata/CON_EG_TANK_sw_09_pump_L_i`
- `Colimata/CON_EG_TANK_sw_09_pump_R_i`
- `Colimata/CON_EG_TANK_sw_10_deair_pump_i`
- `Colimata/CON_EG_TANK_sw_10_pump_L_i`
- `Colimata/CON_EG_TANK_sw_10_pump_R_i`
- `Colimata/CON_EG_TANK_sw_10_stby_inlet_i`
- `Colimata/CON_EG_TANK_sw_11_deair_i`
- `Colimata/CON_EG_TANK_sw_11_inlet_v_L_i`
- `Colimata/CON_EG_TANK_sw_11_inlet_v_L_ovr_i`
- `Colimata/CON_EG_TANK_sw_11_inlet_v_R_i`
- `Colimata/CON_EG_TANK_sw_11_inlet_v_R_ovr_i`
- `Colimata/CON_EG_TANK_sw_11_limit_rot_kg_i`
- `Colimata/CON_EG_TANK_sw_11_pump_L_i`
- `Colimata/CON_EG_TANK_sw_11_pump_R_i`
- `Colimata/CON_EG_TANK_sw_11_pump_blue_i`
- `Colimata/CON_EG_TANK_sw_11_pump_green_i`
- `Colimata/CON_EG_TANK_sw_TRIM_cover_i`
- `Colimata/CON_EG_TANK_sw_TRIM_fwd_aft_i`
- `Colimata/CON_EG_TANK_sw_ctr_01_04_sw_i`
- `Colimata/CON_EG_TANK_sw_eng1_crossfeed_f`
- `Colimata/CON_EG_TANK_sw_eng1_lp_v_cover_i`
- `Colimata/CON_EG_TANK_sw_eng1_lp_valve_i`
- `Colimata/CON_EG_TANK_sw_eng1_pump_<N>_i`
- `Colimata/CON_EG_TANK_sw_eng2_crossfeed_f`
- `Colimata/CON_EG_TANK_sw_eng2_lp_v_cover_i`
- `Colimata/CON_EG_TANK_sw_eng2_lp_valve_i`
- `Colimata/CON_EG_TANK_sw_eng2_pump_<N>_i`
- `Colimata/CON_EG_TANK_sw_eng3_crossfeed_f`
- `Colimata/CON_EG_TANK_sw_eng3_lp_v_cover_i`
- `Colimata/CON_EG_TANK_sw_eng3_lp_valve_i`
- `Colimata/CON_EG_TANK_sw_eng3_pump_<N>_i`
- `Colimata/CON_EG_TANK_sw_eng4_crossfeed_f`
- `Colimata/CON_EG_TANK_sw_eng4_lp_v_cover_i`
- `Colimata/CON_EG_TANK_sw_eng4_lp_valve_i`
- `Colimata/CON_EG_TANK_sw_eng4_pump_<N>_i`
- `Colimata/CON_EG_TANK_sw_fuel_lp_protect_i`
- `Colimata/CON_EG_TANK_sw_fuel_pipe_drain_i`
- `Colimata/CON_EG_TANK_sw_fuel_temp_rot_i`
- `Colimata/CON_EG_TANK_sw_inter_con_<N>_i`
- `Colimata/CON_EG_TANK_sw_iv_into0506_i`
- `Colimata/CON_EG_TANK_sw_iv_into0506_ovr_i`
- `Colimata/CON_EG_TANK_sw_iv_into0708_i`
- `Colimata/CON_EG_TANK_sw_iv_into0708_ovr_i`
- `Colimata/CON_EG_TANK_sw_jett_coll_tank_<N>_i`
- `Colimata/CON_EG_TANK_sw_jettison_valve_L_i`
- `Colimata/CON_EG_TANK_sw_jettison_valve_R_i`
- `Colimata/CON_EG_TANK_sw_tans_5A_<N>_i`
- `Colimata/CON_EG_TANK_sw_tans_7A_<N>_i`
- `Colimata/CON_EG_TANK_sw_trans_5_1_prot_i`
- `Colimata/CON_EG_TANK_sw_trans_5_<N>_i`
- `Colimata/CON_EG_TANK_sw_trans_6_<N>_i`
- `Colimata/CON_EG_TANK_sw_trans_7_3_prot_i`
- `Colimata/CON_EG_TANK_sw_trans_7_4_prot_i`
- `Colimata/CON_EG_TANK_sw_trans_7_<N>_i`
- `Colimata/CON_EG_TANK_sw_trans_8_<N>_i`

### `EG_TEMP` — 9 patterns
- `Colimata/CON_EG_TEMP_lgt_lamp_temp_f`
- `Colimata/CON_EG_TEMP_sw_eng1_<N>_i`
- `Colimata/CON_EG_TEMP_sw_eng2_<N>_i`
- `Colimata/CON_EG_TEMP_sw_group_1_cover_i`
- `Colimata/CON_EG_TEMP_sw_group_2_cover_i`
- `Colimata/CON_EG_TEMP_sw_group_34_cover_i`
- `Colimata/CON_EG_TEMP_sw_group_<N>_i`
- `Colimata/CON_EG_TEMP_sw_nozzle_over_vi`
- `Colimata/CON_EG_TEMP_sw_temp_rotary_<N>_f`

### `ENG` — 191 patterns
- `Colimata/CON_ENG_bleed_ch_<N>_f`
- `Colimata/CON_ENG_bleed_psi_<N>_f`
- `Colimata/CON_ENG_brakes_T_deg_C_f`
- `Colimata/CON_ENG_brakes_psi_f`
- `Colimata/CON_ENG_el_ac_v_f`
- `Colimata/CON_ENG_el_batt_<N>_f`
- `Colimata/CON_ENG_el_cdiff_<N>_f`
- `Colimata/CON_ENG_el_ckvar_<N>_f`
- `Colimata/CON_ENG_el_csd_<N>_f`
- `Colimata/CON_ENG_el_dc_v_f`
- `Colimata/CON_ENG_el_emerg_f`
- `Colimata/CON_ENG_el_frqcy_f`
- `Colimata/CON_ENG_el_tru_<N>_f`
- `Colimata/CON_ENG_eng_fuel_t_<N>_f`
- `Colimata/CON_ENG_eng_oil_cont1_f`
- `Colimata/CON_ENG_eng_oil_cont2_f`
- `Colimata/CON_ENG_eng_oil_cont3_f`
- `Colimata/CON_ENG_eng_oil_cont4_f`
- `Colimata/CON_ENG_eng_oil_psi_<N>_f`
- `Colimata/CON_ENG_eng_oil_t_<N>_f`
- `Colimata/CON_ENG_eng_psi_<N>_f`
- `Colimata/CON_ENG_eng_tank_psi_f`
- `Colimata/CON_ENG_eng_tca_temp_<N>_f`
- `Colimata/CON_ENG_equip_cool_f`
- `Colimata/CON_ENG_fuel_t_<N>_f`
- `Colimata/CON_ENG_hyd_b_gal_f`
- `Colimata/CON_ENG_hyd_b_psi_f`
- `Colimata/CON_ENG_hyd_deg_f`
- `Colimata/CON_ENG_hyd_g_gal_f`
- `Colimata/CON_ENG_hyd_g_psi_f`
- `Colimata/CON_ENG_hyd_y_gal_f`
- `Colimata/CON_ENG_hyd_y_psi_f`
- `Colimata/CON_ENG_int_p_error_<N>_f`
- `Colimata/CON_ENG_lgt_BA_duct_<N>_i`
- `Colimata/CON_ENG_lgt_BA_fuel_exch_<N>_i`
- `Colimata/CON_ENG_lgt_BA_over_press_<N>_i`
- `Colimata/CON_ENG_lgt_BA_prim_exch_<N>_i`
- `Colimata/CON_ENG_lgt_BA_sec_exch_<N>_i`
- `Colimata/CON_ENG_lgt_BRAKES_fwd_<N>_f`
- `Colimata/CON_ENG_lgt_BRAKES_overload_f`
- `Colimata/CON_ENG_lgt_BRAKES_rear_<N>_f`
- `Colimata/CON_ENG_lgt_DOORS_centre_L_f`
- `Colimata/CON_ENG_lgt_DOORS_centre_r_f`
- `Colimata/CON_ENG_lgt_DOORS_front_L_f`
- `Colimata/CON_ENG_lgt_DOORS_front_r_f`
- `Colimata/CON_ENG_lgt_DOORS_lower_cargo_f`
- `Colimata/CON_ENG_lgt_DOORS_misc_hatches_f`
- `Colimata/CON_ENG_lgt_DOORS_rear_L_f`
- `Colimata/CON_ENG_lgt_DOORS_rear_r_f`
- `Colimata/CON_ENG_lgt_DOORS_sw_fault_f`
- `Colimata/CON_ENG_lgt_DOORS_upper_cargo_f`
- `Colimata/CON_ENG_lgt_ELEC_AC_ESS_bus_<N>_i`
- `Colimata/CON_ENG_lgt_ELEC_AC_MAIN_bus_<N>_i`
- `Colimata/CON_ENG_lgt_ELEC_BAT_isol_L_i`
- `Colimata/CON_ENG_lgt_ELEC_BAT_isol_r_i`
- `Colimata/CON_ENG_lgt_ELEC_CSD_<N>_i`
- `Colimata/CON_ENG_lgt_ELEC_DC_bus_<N>_i`
- `Colimata/CON_ENG_lgt_ELEC_EGEN_fail_i`
- `Colimata/CON_ENG_lgt_ELEC_EGEN_oh_i`
- `Colimata/CON_ENG_lgt_ELEC_EGEN_sel_i`
- `Colimata/CON_ENG_lgt_ELEC_GEN_<N>_i`
- `Colimata/CON_ENG_lgt_ELEC_GRND_PWR_av_i`
- `Colimata/CON_ENG_lgt_ELEC_PASSIST_<N>_i`
- `Colimata/CON_ENG_lgt_ELEC_TRU_oh_<N>_i`
- `Colimata/CON_ENG_lgt_ENG_excess_alt_i`
- `Colimata/CON_ENG_lgt_ENG_fuel_filter_<N>_i`
- `Colimata/CON_ENG_lgt_ENG_nac_wing_oh_<N>_i`
- `Colimata/CON_ENG_lgt_ENG_nozzle_i`
- `Colimata/CON_ENG_lgt_ENG_oh_<N>_i`
- `Colimata/CON_ENG_lgt_ENG_open_noz_i`
- `Colimata/CON_ENG_lgt_ENG_over_press_i`
- `Colimata/CON_ENG_lgt_ENG_reheat_<N>_i`
- `Colimata/CON_ENG_lgt_ENG_sched_FO_<N>_f`
- `Colimata/CON_ENG_lgt_ENG_sched_HI_<N>_f`
- `Colimata/CON_ENG_lgt_ENG_sched_LO_<N>_f`
- `Colimata/CON_ENG_lgt_ENG_sched_MID_<N>_f`
- `Colimata/CON_ENG_lgt_ENG_start_pump_<N>_i`
- `Colimata/CON_ENG_lgt_ENG_tank_press_i`
- `Colimata/CON_ENG_lgt_ENG_wind_down_<N>_i`
- `Colimata/CON_ENG_lgt_FUEL_ACC_<N>_i`
- … +111 more

### `FE` — 8 patterns
- `Colimata/CON_FE_counter1_f`
- `Colimata/CON_FE_counter2_f`
- `Colimata/CON_FE_counter3_f`
- `Colimata/CON_FE_counter4_f`
- `Colimata/CON_FE_var1_i`
- `Colimata/CON_FE_var2_i`
- `Colimata/CON_FE_var3_i`
- `Colimata/CON_FE_var4_i`

### `FE_INS1` — 4 patterns
- `Colimata/CON_FE_INS1_MCU_bat_i`
- `Colimata/CON_FE_INS1_MCU_ready_i`
- `Colimata/CON_FE_INS1_quick_align_f`
- `Colimata/CON_FE_INS1_status_i`

### `FE_INS2` — 4 patterns
- `Colimata/CON_FE_INS2_MCU_bat_i`
- `Colimata/CON_FE_INS2_MCU_ready_i`
- `Colimata/CON_FE_INS2_quick_align_f`
- `Colimata/CON_FE_INS2_status_i`

### `FE_INS3` — 4 patterns
- `Colimata/CON_FE_INS3_MCU_bat_i`
- `Colimata/CON_FE_INS3_MCU_ready_i`
- `Colimata/CON_FE_INS3_quick_align_f`
- `Colimata/CON_FE_INS3_status_i`

### `GS_CBAIN` — 1 patterns
- `Colimata/CON_GS_CBAIN_show_click_i`

### `GS_CKPT` — 33 patterns
- `Colimata/CON_GS_CKPT_ainm_door_f`
- `Colimata/CON_GS_CKPT_anim_seat_f`
- `Colimata/CON_GS_CKPT_anim_seat_height_f`
- `Colimata/CON_GS_CKPT_anim_seatcop_f`
- `Colimata/CON_GS_CKPT_sw_cons_L_digits_f`
- `Colimata/CON_GS_CKPT_sw_cons_L_loudskr_i`
- `Colimata/CON_GS_CKPT_sw_cons_L_oxygen_i`
- `Colimata/CON_GS_CKPT_sw_cons_L_side_f`
- `Colimata/CON_GS_CKPT_sw_cons_R_digits_f`
- `Colimata/CON_GS_CKPT_sw_cons_R_loudskr_i`
- `Colimata/CON_GS_CKPT_sw_cons_R_oxygen_i`
- `Colimata/CON_GS_CKPT_sw_cons_R_side_f`
- `Colimata/CON_GS_CKPT_sw_door_i`
- `Colimata/CON_GS_CKPT_sw_engin_tablet_f`
- `Colimata/CON_GS_CKPT_sw_lights_cbreak_i`
- `Colimata/CON_GS_CKPT_sw_lights_digits_f`
- `Colimata/CON_GS_CKPT_sw_lights_floods_f`
- `Colimata/CON_GS_CKPT_sw_lights_panel_f`
- `Colimata/CON_GS_CKPT_sw_lights_spots_f`
- `Colimata/CON_GS_CKPT_sw_nws_left_f`
- `Colimata/CON_GS_CKPT_sw_nws_right_f`
- `Colimata/CON_GS_CKPT_sw_seat_back_i`
- `Colimata/CON_GS_CKPT_sw_seat_down_i`
- `Colimata/CON_GS_CKPT_sw_seat_fwd_i`
- `Colimata/CON_GS_CKPT_sw_seat_reset_i`
- `Colimata/CON_GS_CKPT_sw_seat_up_i`
- `Colimata/CON_GS_CKPT_sw_seatcop_back_i`
- `Colimata/CON_GS_CKPT_sw_seatcop_fwd_i`
- `Colimata/CON_GS_CKPT_sw_seatcop_reset_i`
- `Colimata/CON_GS_CKPT_sw_wxr_L_mode_i`
- `Colimata/CON_GS_CKPT_sw_wxr_L_range_i`
- `Colimata/CON_GS_CKPT_sw_wxr_R_mode_i`
- `Colimata/CON_GS_CKPT_sw_wxr_R_range_i`

### `GS_OUTSIDE` — 1 patterns
- `Colimata/CON_GS_OUTSIDE_show_click_i`

### `GS_ROOF` — 13 patterns
- `Colimata/CON_GS_ROOF_lgt_lamp_aft_f`
- `Colimata/CON_GS_ROOF_lgt_lamp_flood_L_f`
- `Colimata/CON_GS_ROOF_lgt_lamp_flood_R_f`
- `Colimata/CON_GS_ROOF_lgt_lamp_fwd_f`
- `Colimata/CON_GS_ROOF_lgt_lamp_main_f`
- `Colimata/CON_GS_ROOF_lgt_light_fwd_L_f`
- `Colimata/CON_GS_ROOF_lgt_light_fwd_R_f`
- `Colimata/CON_GS_ROOF_lgt_light_seat_L_f`
- `Colimata/CON_GS_ROOF_lgt_light_seat_R_f`
- `Colimata/CON_GS_ROOF_sw_airvent_L_f`
- `Colimata/CON_GS_ROOF_sw_airvent_R_f`
- `Colimata/CON_GS_ROOF_sw_lamp_aft_f`
- `Colimata/CON_GS_ROOF_sw_lamp_fwd_f`

### `GS_RUDDER` — 1 patterns
- `Colimata/CON_GS_RUDDER_PEDAL_f`

### `GS_YOKE` — 4 patterns
- `Colimata/CON_GS_YOKE_hide_part_cop_i`
- `Colimata/CON_GS_YOKE_hide_part_i`
- `Colimata/CON_GS_YOKE_pitch_f`
- `Colimata/CON_GS_YOKE_roll_f`

### `GUI` — 15 patterns
- `Colimata/CON_GUI_basic_GUI_window_i`
- `Colimata/CON_GUI_basic_View_Centerconsole_i`
- `Colimata/CON_GUI_basic_View_CoPilot_i`
- `Colimata/CON_GUI_basic_View_ENG_instr_i`
- `Colimata/CON_GUI_basic_View_Engineering_i`
- `Colimata/CON_GUI_basic_View_Pilot_i`
- `Colimata/CON_GUI_basic_View_roof_low_i`
- `Colimata/CON_GUI_basic_View_roof_top_i`
- `Colimata/CON_GUI_basic_checklist_window_i`
- `Colimata/CON_GUI_page_f`
- `Colimata/CON_GUI_testvalue1_i`
- `Colimata/CON_GUI_testvalue2_i`
- `Colimata/CON_GUI_testvalue3_f`
- `Colimata/CON_GUI_testvalue4_f`
- `Colimata/CON_GUI_trim_request_i`

### `GUI_ACF` — 93 patterns
- `Colimata/CON_GUI_ACF_CG_cp_pos_pct_f`
- `Colimata/CON_GUI_ACF_CG_cts_deg_f`
- `Colimata/CON_GUI_ACF_CG_elev_trim_deg_f`
- `Colimata/CON_GUI_ACF_CG_limit_aft_pct_f`
- `Colimata/CON_GUI_ACF_CG_limit_fwd_pct_f`
- `Colimata/CON_GUI_ACF_CG_pos_pct_f`
- `Colimata/CON_GUI_ACF_CG_pump_direction_i`
- `Colimata/CON_GUI_ACF_CG_pump_status_i`
- `Colimata/CON_GUI_ACF_CG_tank_aft_kg_f`
- `Colimata/CON_GUI_ACF_CG_tank_fwd_kg_f`
- `Colimata/CON_GUI_ACF_CG_trim_selected_i`
- `Colimata/CON_GUI_ACF_DG_PT_distan_ft_i`
- `Colimata/CON_GUI_ACF_DG_PT_distan_m_i`
- `Colimata/CON_GUI_ACF_DG_PT_toggle_dir_lr_i`
- `Colimata/CON_GUI_ACF_DG_PT_working_i`
- `Colimata/CON_GUI_ACF_DG_UT_air_cond_i`
- `Colimata/CON_GUI_ACF_DG_UT_cater_rgt_i`
- `Colimata/CON_GUI_ACF_DG_UT_cater_tail_i`
- `Colimata/CON_GUI_ACF_DG_UT_conveyors_i`
- `Colimata/CON_GUI_ACF_DG_UT_door_eng_vi`
- `Colimata/CON_GUI_ACF_DG_UT_fridge_i`
- `Colimata/CON_GUI_ACF_DG_UT_fuel_trk_lft_i`
- `Colimata/CON_GUI_ACF_DG_UT_fuel_trk_rgt_i`
- `Colimata/CON_GUI_ACF_DG_UT_gpu_i`
- `Colimata/CON_GUI_ACF_DG_UT_repl_eng_i`
- `Colimata/CON_GUI_ACF_DG_UT_serv_van_i`
- `Colimata/CON_GUI_ACF_DG_UT_stairs_i`
- `Colimata/CON_GUI_ACF_DG_door_cargo_vi`
- `Colimata/CON_GUI_ACF_DG_door_pass_vi`
- `Colimata/CON_GUI_ACF_DG_door_refuel_i`
- `Colimata/CON_GUI_ACF_DG_door_service_i`
- `Colimata/CON_GUI_ACF_EG_EGT_deg_vf`
- `Colimata/CON_GUI_ACF_EG_HP_compr_vf`
- `Colimata/CON_GUI_ACF_EG_LP_compr_vf`
- `Colimata/CON_GUI_ACF_EG_N1_perc_vf`
- `Colimata/CON_GUI_ACF_EG_burn_chamber_vi`
- `Colimata/CON_GUI_ACF_EG_door_vi`
- `Colimata/CON_GUI_ACF_EG_intake_vi`
- `Colimata/CON_GUI_ACF_EG_malfunc_vi`
- `Colimata/CON_GUI_ACF_EG_prim_nozz_deg_vi`
- `Colimata/CON_GUI_ACF_EG_ramp_in_deg_vf`
- `Colimata/CON_GUI_ACF_EG_ramp_out_deg_vf`
- `Colimata/CON_GUI_ACF_EG_reheat_vi`
- `Colimata/CON_GUI_ACF_EG_reverser_deg_vf`
- `Colimata/CON_GUI_ACF_EG_turbine_pct_vf`
- `Colimata/CON_GUI_ACF_FU_dump_i`
- `Colimata/CON_GUI_ACF_FU_tank_10_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_11_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_5A_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_5_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_6_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_7A_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_7_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_8_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_9_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_feed1_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_feed2_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_feed3_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_feed4_kg_f`
- `Colimata/CON_GUI_ACF_FU_tank_main_kg_f`
- `Colimata/CON_GUI_ACF_FU_total_fuel_kg_f`
- `Colimata/CON_GUI_ACF_STS_ENG_cty_vi`
- `Colimata/CON_GUI_ACF_STS_ENG_mal_fire_vi`
- `Colimata/CON_GUI_ACF_STS_ENG_mal_hyd_vi`
- `Colimata/CON_GUI_ACF_STS_ENG_mal_sur_vi`
- `Colimata/CON_GUI_ACF_STS_ENG_malf_vi`
- `Colimata/CON_GUI_ACF_STS_ENG_pct_vf`
- `Colimata/CON_GUI_ACF_STS_ENG_rev_vi`
- `Colimata/CON_GUI_ACF_STS_ENG_rh_vi`
- `Colimata/CON_GUI_ACF_STS_FU_range_nm_f`
- `Colimata/CON_GUI_ACF_STS_FU_total_t_f`
- `Colimata/CON_GUI_ACF_STS_LG_vi`
- `Colimata/CON_GUI_ACF_STS_V_1_kts_i`
- `Colimata/CON_GUI_ACF_STS_V_2_kts_i`
- `Colimata/CON_GUI_ACF_STS_V_Desce_kts_i`
- `Colimata/CON_GUI_ACF_STS_V_MC_M_f`
- `Colimata/CON_GUI_ACF_STS_V_MC_kts_i`
- `Colimata/CON_GUI_ACF_STS_V_MO_M_f`
- `Colimata/CON_GUI_ACF_STS_V_MO_kts_i`
- `Colimata/CON_GUI_ACF_STS_V_Noise_kts_i`
- … +13 more

### `GUI_CK` — 1 patterns
- `Colimata/CON_GUI_CK_active_checklist_i`

### `GUI_FE` — 1 patterns
- `Colimata/CON_GUI_FE_systems_i`

### `GUI_FP` — 50 patterns
- `Colimata/CON_GUI_FP_FU_apply_i`
- `Colimata/CON_GUI_FP_FU_f_usage_t_9_12_vf`
- `Colimata/CON_GUI_FP_FU_fl_p_add_t_9_13_vi`
- `Colimata/CON_GUI_FP_FU_fl_p_fuel_t_9_12_vf`
- `Colimata/CON_GUI_FP_FU_fl_p_min_9_12_t_vi`
- `Colimata/CON_GUI_FP_FU_fl_prof_nm_9_12_vf`
- `Colimata/CON_GUI_FP_FU_fl_prof_pct_9_12_vf`
- `Colimata/CON_GUI_FP_FU_fl_prof_w_9_12_vi`
- `Colimata/CON_GUI_FP_FU_fl_profile_add_t_vi`
- `Colimata/CON_GUI_FP_FU_fl_profile_fuel_pct_vf`
- `Colimata/CON_GUI_FP_FU_fl_profile_fuel_t_vf`
- `Colimata/CON_GUI_FP_FU_fl_profile_minus_t_vi`
- `Colimata/CON_GUI_FP_FU_fl_profile_nm_vf`
- `Colimata/CON_GUI_FP_FU_fl_profile_wind_vi`
- `Colimata/CON_GUI_FP_FU_fuel_usage_t_vf`
- `Colimata/CON_GUI_FP_FU_kg_nm_no_wind_vf`
- `Colimata/CON_GUI_FP_FU_kg_nm_nw_9_12_vf`
- `Colimata/CON_GUI_FP_FU_kg_nm_w_9_12_vf`
- `Colimata/CON_GUI_FP_FU_kg_nm_wind_vf`
- `Colimata/CON_GUI_FP_FU_manual_fuel_t_i`
- `Colimata/CON_GUI_FP_FU_manual_fuel_used_i`
- `Colimata/CON_GUI_FP_FU_range_estimated_i`
- `Colimata/CON_GUI_FP_FU_range_load_r_warn_i`
- `Colimata/CON_GUI_FP_FU_range_std_r_warn_vi`
- `Colimata/CON_GUI_FP_FU_weight_OEW_kg_i`
- `Colimata/CON_GUI_FP_FU_weight_OEW_lb_i`
- `Colimata/CON_GUI_FP_FU_weight_ZFW_kg_i`
- `Colimata/CON_GUI_FP_FU_weight_ZFW_lb_i`
- `Colimata/CON_GUI_FP_FU_weight_acf_grs_kg_i`
- `Colimata/CON_GUI_FP_FU_weight_acf_grs_lb_i`
- `Colimata/CON_GUI_FP_FU_weight_acf_too_h_i`
- `Colimata/CON_GUI_FP_FU_weight_fuel_kg_i`
- `Colimata/CON_GUI_FP_FU_weight_fuel_lb_i`
- `Colimata/CON_GUI_FP_PM_apply_i`
- `Colimata/CON_GUI_FP_PM_freight_anim_aft_f`
- `Colimata/CON_GUI_FP_PM_freight_anim_fwd_f`
- `Colimata/CON_GUI_FP_PM_passengers_i`
- `Colimata/CON_GUI_FP_PM_range_estimated_i`
- `Colimata/CON_GUI_FP_PM_range_load_r_warn_i`
- `Colimata/CON_GUI_FP_PM_range_load_route_i`
- `Colimata/CON_GUI_FP_PM_range_std_r_warn_vi`
- `Colimata/CON_GUI_FP_PM_seats_i`
- `Colimata/CON_GUI_FP_PM_weight_acf_grs_kg_i`
- `Colimata/CON_GUI_FP_PM_weight_acf_grs_lb_i`
- `Colimata/CON_GUI_FP_PM_weight_freight_kg_i`
- `Colimata/CON_GUI_FP_PM_weight_freight_lb_i`
- `Colimata/CON_GUI_FP_PM_weight_fuel_kg_i`
- `Colimata/CON_GUI_FP_PM_weight_fuel_lb_i`
- `Colimata/CON_GUI_FP_PM_weight_pass_kg_i`
- `Colimata/CON_GUI_FP_PM_weight_pass_lb_i`

### `GUI_INTRO` — 11 patterns
- `Colimata/CON_GUI_INTRO_cockpit_p0_i`
- `Colimata/CON_GUI_INTRO_cockpit_p1_i`
- `Colimata/CON_GUI_INTRO_cockpit_p2_i`
- `Colimata/CON_GUI_INTRO_cockpit_p3_i`
- `Colimata/CON_GUI_INTRO_engines_i`
- `Colimata/CON_GUI_INTRO_external_i`
- `Colimata/CON_GUI_INTRO_intakes_i`
- `Colimata/CON_GUI_INTRO_landing_gear_i`
- `Colimata/CON_GUI_INTRO_overview_i`
- `Colimata/CON_GUI_INTRO_pause_stop_i`
- `Colimata/CON_GUI_INTRO_user_interface_i`

### `GUI_ST` — 19 patterns
- `Colimata/CON_GUI_ST_ap_dis_dev_i`
- `Colimata/CON_GUI_ST_ext_CIVA_enable_i`
- `Colimata/CON_GUI_ST_more_vr_controls_i`
- `Colimata/CON_GUI_ST_night_lighting_i`
- `Colimata/CON_GUI_ST_pro_i`
- `Colimata/CON_GUI_ST_rs_eng_panel_i`
- `Colimata/CON_GUI_ST_rs_lg_i`
- `Colimata/CON_GUI_ST_rs_pass_cabin_i`
- `Colimata/CON_GUI_ST_rs_ut_vehicles_i`
- `Colimata/CON_GUI_ST_rs_whole_engines_i`
- `Colimata/CON_GUI_ST_rs_whole_lg_bays_i`
- `Colimata/CON_GUI_ST_rs_whole_lg_i`
- `Colimata/CON_GUI_ST_sound_ckpt_alerts_i`
- `Colimata/CON_GUI_ST_sound_ckpt_copilot_i`
- `Colimata/CON_GUI_ST_sound_ckpt_eng_i`
- `Colimata/CON_GUI_ST_sound_ckpt_fans_i`
- `Colimata/CON_GUI_ST_sound_out_eng_i`
- `Colimata/CON_GUI_ST_sound_trimbell_i`
- `Colimata/CON_GUI_ST_ui_q_a_GUI_i`

### `IP` — 100 patterns
- `Colimata/CON_IP_lgt_ABS_L_i`
- `Colimata/CON_IP_lgt_ABS_R_i`
- `Colimata/CON_IP_lgt_ABS_nose_i`
- `Colimata/CON_IP_lgt_ADI_check_att_i`
- `Colimata/CON_IP_lgt_ADI_dh_i`
- `Colimata/CON_IP_lgt_ALT_main_i`
- `Colimata/CON_IP_lgt_AP1_main_i`
- `Colimata/CON_IP_lgt_AP2_main_i`
- `Colimata/CON_IP_lgt_ASI_main_i`
- `Colimata/CON_IP_lgt_CG_red_lgt_i`
- `Colimata/CON_IP_lgt_CLB_warn_lgt_i`
- `Colimata/CON_IP_lgt_COMPASS_vf`
- `Colimata/CON_IP_lgt_CONSOLE_CE_vf`
- `Colimata/CON_IP_lgt_CONSOLE_L_vf`
- `Colimata/CON_IP_lgt_CONSOLE_R_vf`
- `Colimata/CON_IP_lgt_COP_ADI_check_att_i`
- `Colimata/CON_IP_lgt_COP_ADI_dh_i`
- `Colimata/CON_IP_lgt_CRS_warn_lgt_i`
- `Colimata/CON_IP_lgt_CTY_warn_lgt_i`
- `Colimata/CON_IP_lgt_Cockpit_f`
- `Colimata/CON_IP_lgt_ENG_background_vf`
- `Colimata/CON_IP_lgt_FE_1_vf`
- `Colimata/CON_IP_lgt_FE_MAIN_BKGD_f`
- `Colimata/CON_IP_lgt_FE_MAIN_vf`
- `Colimata/CON_IP_lgt_FE_inst_backgr_vf`
- `Colimata/CON_IP_lgt_FE_tablet_BKGD_f`
- `Colimata/CON_IP_lgt_FE_tablet_vf`
- `Colimata/CON_IP_lgt_FLOOD_L_BKGD_f`
- `Colimata/CON_IP_lgt_FLOOD_L_vf`
- `Colimata/CON_IP_lgt_FLOOD_R_BKGD_f`
- `Colimata/CON_IP_lgt_FLOOD_R_vf`
- `Colimata/CON_IP_lgt_GANG_AFT_BKGD_f`
- `Colimata/CON_IP_lgt_GANG_AFT_vf`
- `Colimata/CON_IP_lgt_GANG_FWD_BKGD_f`
- `Colimata/CON_IP_lgt_GANG_FWD_vf`
- `Colimata/CON_IP_lgt_HSI_hdg_lgt_i`
- `Colimata/CON_IP_lgt_ICOVOL_in_elev_i`
- `Colimata/CON_IP_lgt_ICOVOL_vi`
- `Colimata/CON_IP_lgt_INS1_red_lgt_i`
- `Colimata/CON_IP_lgt_INS2_red_lgt_i`
- `Colimata/CON_IP_lgt_INS3_red_lgt_i`
- `Colimata/CON_IP_lgt_INS_comp_lgt_i`
- `Colimata/CON_IP_lgt_LG_green_lgt_vi`
- `Colimata/CON_IP_lgt_LG_red_lgt_vi`
- `Colimata/CON_IP_lgt_LG_yellow_lgt_vi`
- `Colimata/CON_IP_lgt_PANEL_AFCS_num_vf`
- `Colimata/CON_IP_lgt_PANEL_AFCS_vf`
- `Colimata/CON_IP_lgt_PANEL_NEON_CE_vf`
- `Colimata/CON_IP_lgt_PANEL_NEON_L_vf`
- `Colimata/CON_IP_lgt_PANEL_NEON_R_vf`
- `Colimata/CON_IP_lgt_PANEL_left_vf`
- `Colimata/CON_IP_lgt_PANEL_right_vf`
- `Colimata/CON_IP_lgt_PBACKGR_cons_CE_f`
- `Colimata/CON_IP_lgt_PBACKGR_cons_L_f`
- `Colimata/CON_IP_lgt_PBACKGR_cons_R_f`
- `Colimata/CON_IP_lgt_PBACKGR_engineer_f`
- `Colimata/CON_IP_lgt_PBACKGR_panel_L_f`
- `Colimata/CON_IP_lgt_PBACKGR_panel_ce_f`
- `Colimata/CON_IP_lgt_PBACKGR_panel_r_f`
- `Colimata/CON_IP_lgt_PBACKGR_roof_f`
- `Colimata/CON_IP_lgt_ROOF_AFT_L_BKGD_f`
- `Colimata/CON_IP_lgt_ROOF_AFT_L_vf`
- `Colimata/CON_IP_lgt_ROOF_AFT_R_BKGD_f`
- `Colimata/CON_IP_lgt_ROOF_AFT_R_vf`
- `Colimata/CON_IP_lgt_ROOF_FWD_L_BKGD_f`
- `Colimata/CON_IP_lgt_ROOF_FWD_L_vf`
- `Colimata/CON_IP_lgt_ROOF_FWD_R_BKGD_f`
- `Colimata/CON_IP_lgt_ROOF_FWD_R_vf`
- `Colimata/CON_IP_lgt_ROOF_bright_vf`
- `Colimata/CON_IP_lgt_TD_warn_lgt_i`
- `Colimata/CON_IP_lgt_TOP_AL_acf_r_f`
- `Colimata/CON_IP_lgt_TOP_AL_dh_r_f`
- `Colimata/CON_IP_lgt_TOP_AL_gls_B_f`
- `Colimata/CON_IP_lgt_TOP_AL_gls_T_f`
- `Colimata/CON_IP_lgt_TOP_AL_lnd_<N>_f`
- `Colimata/CON_IP_lgt_TOP_AL_lnd_w_f`
- `Colimata/CON_IP_lgt_TOP_AL_loc_L_f`
- `Colimata/CON_IP_lgt_TOP_AL_loc_R_f`
- `Colimata/CON_IP_lgt_TOP_acf_warn_i`
- `Colimata/CON_IP_lgt_TOP_ap_i`
- … +20 more

### `IP_ADF` — 4 patterns
- `Colimata/CON_IP_ADF_FLAG_on_off_i`
- `Colimata/CON_IP_ADF_heading_deg_f`
- `Colimata/CON_IP_ADF_needle_adf1_deg_f`
- `Colimata/CON_IP_ADF_needle_adf2_deg_f`

### `IP_ADI` — 19 patterns
- `Colimata/CON_IP_ADI_FLAG_alt_i`
- `Colimata/CON_IP_ADI_FLAG_fd_i`
- `Colimata/CON_IP_ADI_FLAG_g_i`
- `Colimata/CON_IP_ADI_FLAG_gs_i`
- `Colimata/CON_IP_ADI_FLAG_loc_i`
- `Colimata/CON_IP_ADI_fd_gs_f`
- `Colimata/CON_IP_ADI_fd_loc_f`
- `Colimata/CON_IP_ADI_fd_to_f`
- `Colimata/CON_IP_ADI_ground_steer_pct_f`
- `Colimata/CON_IP_ADI_ground_steer_to_i`
- `Colimata/CON_IP_ADI_ils_gs_f`
- `Colimata/CON_IP_ADI_ils_loc_f`
- `Colimata/CON_IP_ADI_pitch_command_deg_f`
- `Colimata/CON_IP_ADI_pitch_command_to_f`
- `Colimata/CON_IP_ADI_runway_f`
- `Colimata/CON_IP_ADI_sideslip_deg_f`
- `Colimata/CON_IP_ADI_sw_test_i`
- `Colimata/CON_IP_ADI_value_pitch_deg_f`
- `Colimata/CON_IP_ADI_value_roll_deg_f`

### `IP_AIRSPEED` — 13 patterns
- `Colimata/CON_IP_AIRSPEED_BUG_green_kts_f`
- `Colimata/CON_IP_AIRSPEED_BUG_red_kts_f`
- `Colimata/CON_IP_AIRSPEED_BUG_white_kts_f`
- `Colimata/CON_IP_AIRSPEED_BUG_yellow_kts_f`
- `Colimata/CON_IP_AIRSPEED_FLAG_OFF_i`
- `Colimata/CON_IP_AIRSPEED_FLAG_Vmo_i`
- `Colimata/CON_IP_AIRSPEED_FLAG_stby_i`
- `Colimata/CON_IP_AIRSPEED_LI_orange_i`
- `Colimata/CON_IP_AIRSPEED_SW_STBY_to_i`
- `Colimata/CON_IP_AIRSPEED_SW_bug_kts_f`
- `Colimata/CON_IP_AIRSPEED_SW_update_bugs_i`
- `Colimata/CON_IP_AIRSPEED_air_v_LIMIT_kts_f`
- `Colimata/CON_IP_AIRSPEED_airspeed_kts_f`

### `IP_ALPHA` — 3 patterns
- `Colimata/CON_IP_ALPHA_G_FLAG_off_i`
- `Colimata/CON_IP_ALPHA_G_value_alpha_f`
- `Colimata/CON_IP_ALPHA_G_value_g_f`

### `IP_ALT` — 12 patterns
- `Colimata/CON_IP_ALT_BUG_green_f`
- `Colimata/CON_IP_ALT_BUG_red_f`
- `Colimata/CON_IP_ALT_BUG_white_f`
- `Colimata/CON_IP_ALT_BUG_yellow_f`
- `Colimata/CON_IP_ALT_FLAG_off_i`
- `Colimata/CON_IP_ALT_FLAG_stby_i`
- `Colimata/CON_IP_ALT_LI_yellow_i`
- `Colimata/CON_IP_ALT_SW_QNH_inHg_f`
- `Colimata/CON_IP_ALT_SW_stby_to_i`
- `Colimata/CON_IP_ALT_value_ft_f`
- `Colimata/CON_IP_ALT_value_inHg_f`
- `Colimata/CON_IP_ALT_value_mbar_f`

### `IP_ASKID` — 3 patterns
- `Colimata/CON_IP_ASKID_sw_main_test_i`
- `Colimata/CON_IP_ASKID_sw_nose_test_i`
- `Colimata/CON_IP_ASKID_sw_reset_i`

### `IP_BRAKES` — 3 patterns
- `Colimata/CON_IP_BRAKES_FLAG_malf_i`
- `Colimata/CON_IP_BRAKES_psi_x100_L_f`
- `Colimata/CON_IP_BRAKES_psi_x100_R_f`

### `IP_CABIN` — 1 patterns
- `Colimata/CON_IP_CABIN_alt_ft_f`

### `IP_CE` — 11 patterns
- `Colimata/CON_IP_CE_3_4_eng_latch_i`
- `Colimata/CON_IP_CE_lg_anim_sw_f`
- `Colimata/CON_IP_CE_lg_sw_i`
- `Colimata/CON_IP_CE_marker_sw_test_i`
- `Colimata/CON_IP_CE_nose_anim_sw_f`
- `Colimata/CON_IP_CE_nose_sw_i`
- `Colimata/CON_IP_CE_sw_afcs_brightness_f`
- `Colimata/CON_IP_CE_sw_lg_override_button_i`
- `Colimata/CON_IP_CE_sw_lg_override_latch_i`
- `Colimata/CON_IP_CE_sw_t_o_monitor_i`
- `Colimata/CON_IP_CE_sw_top_wipers_i`

### `IP_CG` — 4 patterns
- `Colimata/CON_IP_CG_FLAG_off_i`
- `Colimata/CON_IP_CG_value_aft_percent_f`
- `Colimata/CON_IP_CG_value_fwd_percent_f`
- `Colimata/CON_IP_CG_value_percent_f`

### `IP_CLOCK` — 5 patterns
- `Colimata/CON_IP_CLOCK_sw_brightness_f`
- `Colimata/CON_IP_CLOCK_sw_fast_slow_mode_i`
- `Colimata/CON_IP_CLOCK_sw_run_stop_reset_i`
- `Colimata/CON_IP_CLOCK_sw_start_stop_res_i`
- `Colimata/CON_IP_CLOCK_sw_timer_chrono_to_i`

### `IP_COP` — 87 patterns
- `Colimata/CON_IP_COP_ADF_FLAG_on_off_i`
- `Colimata/CON_IP_COP_ADF_heading_deg_f`
- `Colimata/CON_IP_COP_ADF_needle_adf1_deg_f`
- `Colimata/CON_IP_COP_ADF_needle_adf2_deg_f`
- `Colimata/CON_IP_COP_ADI_FLAG_alt_i`
- `Colimata/CON_IP_COP_ADI_FLAG_fd_i`
- `Colimata/CON_IP_COP_ADI_FLAG_g_i`
- `Colimata/CON_IP_COP_ADI_FLAG_gs_i`
- `Colimata/CON_IP_COP_ADI_FLAG_loc_i`
- `Colimata/CON_IP_COP_ADI_ils_gs_f`
- `Colimata/CON_IP_COP_ADI_ils_loc_f`
- `Colimata/CON_IP_COP_ADI_sideslip_deg_f`
- `Colimata/CON_IP_COP_ADI_sw_test_i`
- `Colimata/CON_IP_COP_ADI_value_pitch_deg_f`
- `Colimata/CON_IP_COP_ADI_value_roll_deg_f`
- `Colimata/CON_IP_COP_AIRSPEED_FLAG_OFF_i`
- `Colimata/CON_IP_COP_AIRSPEED_FLAG_Vmo_i`
- `Colimata/CON_IP_COP_AIRSPEED_FLAG_stby_i`
- `Colimata/CON_IP_COP_AIRSPEED_SW_STBY_to_i`
- `Colimata/CON_IP_COP_AIRSPEED_SW_bug_kts_f`
- `Colimata/CON_IP_COP_AIRSPEED_air_v_LIMIT_f`
- `Colimata/CON_IP_COP_AIRSPEED_airspeed_kts_f`
- `Colimata/CON_IP_COP_ALPHA_G_FLAG_off_i`
- `Colimata/CON_IP_COP_ALPHA_G_value_alpha_f`
- `Colimata/CON_IP_COP_ALPHA_G_value_g_f`
- `Colimata/CON_IP_COP_ALT_FLAG_off_i`
- `Colimata/CON_IP_COP_ALT_SW_QNH_inHg_f`
- `Colimata/CON_IP_COP_ALT_SW_stby_to_i`
- `Colimata/CON_IP_COP_ALT_value_ft_f`
- `Colimata/CON_IP_COP_ALT_value_inHg_f`
- `Colimata/CON_IP_COP_ALT_value_mbar_f`
- `Colimata/CON_IP_COP_CLOCK_sw_brightness_f`
- `Colimata/CON_IP_COP_CLOCK_sw_fast_sl_mode_i`
- `Colimata/CON_IP_COP_CLOCK_sw_run_stop_res_i`
- `Colimata/CON_IP_COP_CLOCK_sw_start_stop_res_i`
- `Colimata/CON_IP_COP_CLOCK_sw_timer_chr_to_i`
- `Colimata/CON_IP_COP_HSI_FLAG_gs_i`
- `Colimata/CON_IP_COP_HSI_FLAG_hdg_f`
- `Colimata/CON_IP_COP_HSI_card_heading_deg_f`
- `Colimata/CON_IP_COP_HSI_disp_ang_lin_i`
- `Colimata/CON_IP_COP_HSI_display_hdg_trk_f`
- `Colimata/CON_IP_COP_HSI_display_mag_true_f`
- `Colimata/CON_IP_COP_HSI_display_rad_ins_f`
- `Colimata/CON_IP_COP_HSI_display_rad_ins_no_f`
- `Colimata/CON_IP_COP_HSI_display_to_from_i`
- `Colimata/CON_IP_COP_HSI_nee_vor_gls_deviat_f`
- `Colimata/CON_IP_COP_HSI_nee_vor_loc_deviat_f`
- `Colimata/CON_IP_COP_HSI_needle_drift_index_f`
- `Colimata/CON_IP_COP_HSI_needle_hdg_trk_deg_f`
- `Colimata/CON_IP_COP_HSI_needle_vor_course_f`
- `Colimata/CON_IP_COP_HSI_source_rad_ins_i`
- `Colimata/CON_IP_COP_HSI_sw_test_i`
- `Colimata/CON_IP_COP_MACH_CG_aft_mach_f`
- `Colimata/CON_IP_COP_MACH_CG_fwd_mach_f`
- `Colimata/CON_IP_COP_MACH_FLAG_CG_i`
- `Colimata/CON_IP_COP_MACH_FLAG_off_i`
- `Colimata/CON_IP_COP_MACH_Mach_Limit_f`
- `Colimata/CON_IP_COP_MACH_Mach_f`
- `Colimata/CON_IP_COP_NAV_dme_mode_i`
- `Colimata/CON_IP_COP_NAV_frqcy_05_MHz_i`
- `Colimata/CON_IP_COP_NAV_frqcy_100_MHz_i`
- `Colimata/CON_IP_COP_NAV_vor_test_i`
- `Colimata/CON_IP_COP_RADAR_ALT_BUG_ft_f`
- `Colimata/CON_IP_COP_RADAR_ALT_FLAG_off_i`
- `Colimata/CON_IP_COP_RADAR_ALT_SW_test_i`
- `Colimata/CON_IP_COP_RADAR_ALT_value_ft_f`
- `Colimata/CON_IP_COP_RI_light_warn_test_i`
- `Colimata/CON_IP_COP_RMI_FLAG_on_off_i`
- `Colimata/CON_IP_COP_RMI_FLAG_vor1_i`
- `Colimata/CON_IP_COP_RMI_FLAG_vor2_i`
- `Colimata/CON_IP_COP_RMI_heading_deg_f`
- `Colimata/CON_IP_COP_RMI_needle_vor1_deg_f`
- `Colimata/CON_IP_COP_RMI_needle_vor2_deg_f`
- `Colimata/CON_IP_COP_SIDE_FLAG_on_off_i`
- `Colimata/CON_IP_COP_SIDE_slip_deg_f`
- `Colimata/CON_IP_COP_TCAS_sw_decrease_i`
- `Colimata/CON_IP_COP_TCAS_sw_increase_i`
- `Colimata/CON_IP_COP_VSI_BUG_1kft_p_min_f`
- `Colimata/CON_IP_COP_VSI_FLAG_off_i`
- `Colimata/CON_IP_COP_VSI_value_1kft_p_min_f`
- … +7 more

### `IP_ENG` — 25 patterns
- `Colimata/CON_IP_ENG_EGT_FLAG_off_vi`
- `Colimata/CON_IP_ENG_EGT_degC_vf`
- `Colimata/CON_IP_ENG_EGT_lgt_vi`
- `Colimata/CON_IP_ENG_EGT_overlimit_degC_vf`
- `Colimata/CON_IP_ENG_EGT_trend_vf`
- `Colimata/CON_IP_ENG_FF_FLAG_off_vi`
- `Colimata/CON_IP_ENG_FF_FLAG_rh_vi`
- `Colimata/CON_IP_ENG_FF_trend_vf`
- `Colimata/CON_IP_ENG_FUEL_flow_BUG_kg_vf`
- `Colimata/CON_IP_ENG_FUEL_flow_kg_vf`
- `Colimata/CON_IP_ENG_N1_FLAG_vi`
- `Colimata/CON_IP_ENG_N1_lgt_vi`
- `Colimata/CON_IP_ENG_N1_overlimit_pct_vf`
- `Colimata/CON_IP_ENG_N1_rpm_pct_vf`
- `Colimata/CON_IP_ENG_N1_trend_vf`
- `Colimata/CON_IP_ENG_N2_FLAG_vi`
- `Colimata/CON_IP_ENG_N2_overlimit_pct_vf`
- `Colimata/CON_IP_ENG_N2_rpm_pct_vf`
- `Colimata/CON_IP_ENG_N2_trend_vf`
- `Colimata/CON_IP_ENG_NOZ_FLAG_off_vi`
- `Colimata/CON_IP_ENG_NOZ_area_pct_vf`
- `Colimata/CON_IP_ENG_NOZ_lgt_rh_vi`
- `Colimata/CON_IP_ENG_con_lgt_vi`
- `Colimata/CON_IP_ENG_green_lgt_vi`
- `Colimata/CON_IP_ENG_rev_lgt_vi`

### `IP_HSI` — 16 patterns
- `Colimata/CON_IP_HSI_FLAG_gs_i`
- `Colimata/CON_IP_HSI_FLAG_hdg_f`
- `Colimata/CON_IP_HSI_card_heading_deg_f`
- `Colimata/CON_IP_HSI_display_displ_ang_lin_i`
- `Colimata/CON_IP_HSI_display_hdg_trk_f`
- `Colimata/CON_IP_HSI_display_mag_true_f`
- `Colimata/CON_IP_HSI_display_rad_ins_f`
- `Colimata/CON_IP_HSI_display_rad_ins_no_f`
- `Colimata/CON_IP_HSI_display_to_from_i`
- `Colimata/CON_IP_HSI_needle_drift_index_f`
- `Colimata/CON_IP_HSI_needle_hdg_trk_deg_f`
- `Colimata/CON_IP_HSI_needle_vor_course_f`
- `Colimata/CON_IP_HSI_needle_vor_gls_deviat_f`
- `Colimata/CON_IP_HSI_needle_vor_loc_deviat_f`
- `Colimata/CON_IP_HSI_source_rad_ins_i`
- `Colimata/CON_IP_HSI_sw_test_i`

### `IP_ICOVOL` — 18 patterns
- `Colimata/CON_IP_ICOVOL_L_inner_chan_i`
- `Colimata/CON_IP_ICOVOL_L_inner_deg_f`
- `Colimata/CON_IP_ICOVOL_L_middle_chan_i`
- `Colimata/CON_IP_ICOVOL_L_middle_deg_f`
- `Colimata/CON_IP_ICOVOL_L_outer_chan_i`
- `Colimata/CON_IP_ICOVOL_L_outer_deg_f`
- `Colimata/CON_IP_ICOVOL_R_inner_chan_i`
- `Colimata/CON_IP_ICOVOL_R_inner_deg_f`
- `Colimata/CON_IP_ICOVOL_R_middle_chan_i`
- `Colimata/CON_IP_ICOVOL_R_middle_deg_f`
- `Colimata/CON_IP_ICOVOL_R_outer_chan_i`
- `Colimata/CON_IP_ICOVOL_R_outer_deg_f`
- `Colimata/CON_IP_ICOVOL_alarm_reset_i`
- `Colimata/CON_IP_ICOVOL_alarm_test_i`
- `Colimata/CON_IP_ICOVOL_rudder_dw_chan_i`
- `Colimata/CON_IP_ICOVOL_rudder_dw_deg_f`
- `Colimata/CON_IP_ICOVOL_rudder_up_chan_i`
- `Colimata/CON_IP_ICOVOL_rudder_up_deg_f`

### `IP_L03` — 20 patterns
- `Colimata/CON_IP_L03_anim_compass_f`
- `Colimata/CON_IP_L03_anim_cop_window_f`
- `Colimata/CON_IP_L03_anim_window_f`
- `Colimata/CON_IP_L03_anim_wiper_L_f`
- `Colimata/CON_IP_L03_anim_wiper_R_f`
- `Colimata/CON_IP_L03_sw_compass_correct_f`
- `Colimata/CON_IP_L03_sw_light_L_chart_i`
- `Colimata/CON_IP_L03_sw_light_R_chart_i`
- `Colimata/CON_IP_L03_sw_light_compass_i`
- `Colimata/CON_IP_L03_sw_light_flood_stowL_i`
- `Colimata/CON_IP_L03_sw_light_flood_stowR_i`
- `Colimata/CON_IP_L03_sw_light_left_chart_f`
- `Colimata/CON_IP_L03_sw_light_left_dash_f`
- `Colimata/CON_IP_L03_sw_light_left_flood_f`
- `Colimata/CON_IP_L03_sw_light_right_chart_f`
- `Colimata/CON_IP_L03_sw_light_right_dash_f`
- `Colimata/CON_IP_L03_sw_light_right_flood_f`
- `Colimata/CON_IP_L03_sw_light_test_db_i`
- `Colimata/CON_IP_L03_sw_light_test_db_r_i`
- `Colimata/CON_IP_L03_sw_radar_alert_i`

### `IP_LE` — 8 patterns
- `Colimata/CON_IP_LE_fd_left_i`
- `Colimata/CON_IP_LE_light_warn_test_i`
- `Colimata/CON_IP_LE_pedal_adj_sw_i`
- `Colimata/CON_IP_LE_source_att_i`
- `Colimata/CON_IP_LE_source_comp_i`
- `Colimata/CON_IP_LE_source_dev_i`
- `Colimata/CON_IP_LE_source_nav_i`
- `Colimata/CON_IP_LE_window_sw_i`

### `IP_MACHMETER` — 6 patterns
- `Colimata/CON_IP_MACHMETER_CG_aft_mach_f`
- `Colimata/CON_IP_MACHMETER_CG_fwd_mach_f`
- `Colimata/CON_IP_MACHMETER_FLAG_CG_i`
- `Colimata/CON_IP_MACHMETER_FLAG_off_i`
- `Colimata/CON_IP_MACHMETER_Mach_Limit_f`
- `Colimata/CON_IP_MACHMETER_Mach_f`

### `IP_NAV` — 4 patterns
- `Colimata/CON_IP_NAV_dme_mode_i`
- `Colimata/CON_IP_NAV_frqcy_05_MHz_i`
- `Colimata/CON_IP_NAV_frqcy_100_MHz_i`
- `Colimata/CON_IP_NAV_vor_test_i`

### `IP_RADAR` — 4 patterns
- `Colimata/CON_IP_RADAR_ALT_BUG_ft_f`
- `Colimata/CON_IP_RADAR_ALT_FLAG_off_i`
- `Colimata/CON_IP_RADAR_ALT_SW_test_i`
- `Colimata/CON_IP_RADAR_ALT_value_ft_f`

### `IP_RMI` — 6 patterns
- `Colimata/CON_IP_RMI_FLAG_on_off_i`
- `Colimata/CON_IP_RMI_FLAG_vor1_i`
- `Colimata/CON_IP_RMI_FLAG_vor2_i`
- `Colimata/CON_IP_RMI_heading_deg_f`
- `Colimata/CON_IP_RMI_needle_vor1_deg_f`
- `Colimata/CON_IP_RMI_needle_vor2_deg_f`

### `IP_SIDE` — 2 patterns
- `Colimata/CON_IP_SIDE_FLAG_on_off_i`
- `Colimata/CON_IP_SIDE_slip_deg_f`

### `IP_STBY` — 9 patterns
- `Colimata/CON_IP_STBY_ADI_FLAG_on_off_i`
- `Colimata/CON_IP_STBY_ADI_pitch_deg_f`
- `Colimata/CON_IP_STBY_ADI_roll_deg_f`
- `Colimata/CON_IP_STBY_ADI_sw_set_roll_f`
- `Colimata/CON_IP_STBY_AIRSPEED_Mach_LIMIT_f`
- `Colimata/CON_IP_STBY_AIRSPEED_Mach_f`
- `Colimata/CON_IP_STBY_AIRSPEED_SW_bug_kts_f`
- `Colimata/CON_IP_STBY_AIRSPEED_v_LIMIT_f`
- `Colimata/CON_IP_STBY_AIRSPEED_v_kts_f`

### `IP_TCAS` — 2 patterns
- `Colimata/CON_IP_TCAS_sw_decrease_i`
- `Colimata/CON_IP_TCAS_sw_increase_i`

### `IP_TOTAL` — 2 patterns
- `Colimata/CON_IP_TOTAL_CONTENTS_FLAG_i`
- `Colimata/CON_IP_TOTAL_CONTENTS_kg_f`

### `IP_VSI` — 5 patterns
- `Colimata/CON_IP_VSI_BUG_1kft_p_min_f`
- `Colimata/CON_IP_VSI_FLAG_minus_7k_ftpm_i`
- `Colimata/CON_IP_VSI_FLAG_off_i`
- `Colimata/CON_IP_VSI_FLAG_plus_7k_ftpm_i`
- `Colimata/CON_IP_VSI_value_1kft_p_min_f`

### `PLM` — 5 patterns
- `Colimata/CON_PLM_passinfo_altx100_b`
- `Colimata/CON_PLM_passinfo_dtg_b`
- `Colimata/CON_PLM_passinfo_gsx10_b`
- `Colimata/CON_PLM_passinfo_mach_b`
- `Colimata/CON_PLM_passinfo_temp_b`

### `PLM_CLOCK` — 3 patterns
- `Colimata/CON_PLM_CLOCK_chrono_b`
- `Colimata/CON_PLM_CLOCK_elapsed_b`
- `Colimata/CON_PLM_CLOCK_gmt_b`

### `PLM_DME1` — 2 patterns
- `Colimata/CON_PLM_DME1_marks_b`
- `Colimata/CON_PLM_DME1_nm_b`

### `PLM_DME2` — 2 patterns
- `Colimata/CON_PLM_DME2_marks_b`
- `Colimata/CON_PLM_DME2_nm_b`

### `PLM_HSI` — 3 patterns
- `Colimata/CON_PLM_HSI_dme_b`
- `Colimata/CON_PLM_HSI_gs_b`
- `Colimata/CON_PLM_HSI_marks_b`

### `PLM_HSI2` — 3 patterns
- `Colimata/CON_PLM_HSI2_dme_b`
- `Colimata/CON_PLM_HSI2_gs_b`
- `Colimata/CON_PLM_HSI2_marks_b`

### `RF` — 87 patterns
- `Colimata/CON_RF_lgt_ADS_mast_<N>_i`
- `Colimata/CON_RF_lgt_EMERG_evac_i`
- `Colimata/CON_RF_lgt_EP_P_L_i`
- `Colimata/CON_RF_lgt_EP_P_R_i`
- `Colimata/CON_RF_lgt_EP_S_L_i`
- `Colimata/CON_RF_lgt_EP_S_R_i`
- `Colimata/CON_RF_lgt_EP_Ti_<N>_i`
- `Colimata/CON_RF_lgt_EP_Tt_L_i`
- `Colimata/CON_RF_lgt_EP_Tt_R_i`
- `Colimata/CON_RF_lgt_EP_alpha_L_i`
- `Colimata/CON_RF_lgt_EP_alpha_R_i`
- `Colimata/CON_RF_lgt_EP_beta_L_i`
- `Colimata/CON_RF_lgt_EP_beta_R_i`
- `Colimata/CON_RF_lgt_EP_empty_<N>_i`
- `Colimata/CON_RF_lgt_GRND_CALL_i`
- `Colimata/CON_RF_lgt_HP_<N>_i`
- `Colimata/CON_RF_lgt_HYD_blue_only_i`
- `Colimata/CON_RF_lgt_HYD_green_only_i`
- `Colimata/CON_RF_lgt_HYD_gy_only_i`
- `Colimata/CON_RF_lgt_HYD_jam_blue_i`
- `Colimata/CON_RF_lgt_HYD_jam_green_i`
- `Colimata/CON_RF_lgt_HYD_press_blue_i`
- `Colimata/CON_RF_lgt_HYD_press_green_i`
- `Colimata/CON_RF_lgt_HYD_yb_only_i`
- `Colimata/CON_RF_lgt_ICE_CE_i`
- `Colimata/CON_RF_lgt_ICE_L_i`
- `Colimata/CON_RF_lgt_ICE_R_i`
- `Colimata/CON_RF_lgt_ICE_int12_cyclic_i`
- `Colimata/CON_RF_lgt_ICE_int12_i`
- `Colimata/CON_RF_lgt_ICE_int34_cyclic_i`
- `Colimata/CON_RF_lgt_ICE_int34_i`
- `Colimata/CON_RF_lgt_IGV_press_<N>_i`
- `Colimata/CON_RF_lgt_MASTER_ADC_i`
- `Colimata/CON_RF_lgt_MASTER_ADS_i`
- `Colimata/CON_RF_lgt_MASTER_AIR_i`
- `Colimata/CON_RF_lgt_MASTER_CG_i`
- `Colimata/CON_RF_lgt_MASTER_DOORS_i`
- `Colimata/CON_RF_lgt_MASTER_ELEC_A_i`
- `Colimata/CON_RF_lgt_MASTER_ELEC_B_i`
- `Colimata/CON_RF_lgt_MASTER_ENG1_A_i`
- `Colimata/CON_RF_lgt_MASTER_ENG1_B_i`
- `Colimata/CON_RF_lgt_MASTER_ENG2_A_i`
- `Colimata/CON_RF_lgt_MASTER_ENG2_B_i`
- `Colimata/CON_RF_lgt_MASTER_ENG3_A_i`
- `Colimata/CON_RF_lgt_MASTER_ENG3_B_i`
- `Colimata/CON_RF_lgt_MASTER_ENG4_A_i`
- `Colimata/CON_RF_lgt_MASTER_ENG4_B_i`
- `Colimata/CON_RF_lgt_MASTER_FEEL_i`
- `Colimata/CON_RF_lgt_MASTER_FUEL_i`
- `Colimata/CON_RF_lgt_MASTER_HYD_i`
- `Colimata/CON_RF_lgt_MASTER_ICE_i`
- `Colimata/CON_RF_lgt_MASTER_INS_i`
- `Colimata/CON_RF_lgt_MASTER_INT1_A_i`
- `Colimata/CON_RF_lgt_MASTER_INT1_B_i`
- `Colimata/CON_RF_lgt_MASTER_INT2_A_i`
- `Colimata/CON_RF_lgt_MASTER_INT2_B_i`
- `Colimata/CON_RF_lgt_MASTER_INT3_A_i`
- `Colimata/CON_RF_lgt_MASTER_INT3_B_i`
- `Colimata/CON_RF_lgt_MASTER_INT4_A_i`
- `Colimata/CON_RF_lgt_MASTER_INT4_B_i`
- `Colimata/CON_RF_lgt_MASTER_MCG_i`
- `Colimata/CON_RF_lgt_MASTER_NAV_i`
- `Colimata/CON_RF_lgt_MASTER_PFC_i`
- `Colimata/CON_RF_lgt_MASTER_PRESS_i`
- `Colimata/CON_RF_lgt_MASTER_RADN_i`
- `Colimata/CON_RF_lgt_MASTER_SMOKE_i`
- `Colimata/CON_RF_lgt_MASTER_STAB_i`
- `Colimata/CON_RF_lgt_MASTER_THROT_i`
- `Colimata/CON_RF_lgt_MASTER_TRIM_i`
- `Colimata/CON_RF_lgt_MASTER_inhibit_i`
- `Colimata/CON_RF_lgt_MASTER_orange_<N>_i`
- `Colimata/CON_RF_lgt_MASTER_red_<N>_i`
- `Colimata/CON_RF_lgt_RELAY_blue_jam_i`
- `Colimata/CON_RF_lgt_RELAY_green_jam_i`
- `Colimata/CON_RF_lgt_STEWARD_i`
- `Colimata/CON_RF_lgt_throt_master_<N>_i`
- `Colimata/CON_RF_low_lgt_anti_stall_<N>_i`
- `Colimata/CON_RF_low_lgt_audio_L_i`
- `Colimata/CON_RF_low_lgt_audio_R_i`
- `Colimata/CON_RF_low_lgt_extended_L_i`
- … +7 more

### `RF_AUTOSTAB` — 13 patterns
- `Colimata/CON_RF_AUTOSTAB_elec_trim_<N>_i`
- `Colimata/CON_RF_AUTOSTAB_feel1_pitch_i`
- `Colimata/CON_RF_AUTOSTAB_feel1_roll_i`
- `Colimata/CON_RF_AUTOSTAB_feel1_yaw_i`
- `Colimata/CON_RF_AUTOSTAB_feel2_pitch_i`
- `Colimata/CON_RF_AUTOSTAB_feel2_roll_i`
- `Colimata/CON_RF_AUTOSTAB_feel2_yaw_i`
- `Colimata/CON_RF_AUTOSTAB_no1_pitch_i`
- `Colimata/CON_RF_AUTOSTAB_no1_roll_i`
- `Colimata/CON_RF_AUTOSTAB_no1_yaw_i`
- `Colimata/CON_RF_AUTOSTAB_no2_pitch_i`
- `Colimata/CON_RF_AUTOSTAB_no2_roll_i`
- `Colimata/CON_RF_AUTOSTAB_no2_yaw_i`

### `RF_ELEC` — 11 patterns
- `Colimata/CON_RF_ELEC_sw_anti_stall_<N>_i`
- `Colimata/CON_RF_ELEC_sw_elev_in_i`
- `Colimata/CON_RF_ELEC_sw_elev_in_reset_i`
- `Colimata/CON_RF_ELEC_sw_elev_om_i`
- `Colimata/CON_RF_ELEC_sw_elev_om_reset_i`
- `Colimata/CON_RF_ELEC_sw_inv1_cover_i`
- `Colimata/CON_RF_ELEC_sw_inv1_i`
- `Colimata/CON_RF_ELEC_sw_inv2_cover_i`
- `Colimata/CON_RF_ELEC_sw_inv2_i`
- `Colimata/CON_RF_ELEC_sw_rudder_i`
- `Colimata/CON_RF_ELEC_sw_rudder_reset_i`

### `RF_FIRE` — 7 patterns
- `Colimata/CON_RF_FIRE_audio_cancel_L_i`
- `Colimata/CON_RF_FIRE_audio_cancel_R_i`
- `Colimata/CON_RF_FIRE_handle_1_shot_<N>_i`
- `Colimata/CON_RF_FIRE_handle_2_shot_<N>_i`
- `Colimata/CON_RF_FIRE_handle_3_shot_<N>_i`
- `Colimata/CON_RF_FIRE_handle_4_shot_<N>_i`
- `Colimata/CON_RF_FIRE_handle_<N>_i`

### `RF_LIGHTS` — 25 patterns
- `Colimata/CON_RF_LIGHTS_anim_land_all_off_f`
- `Colimata/CON_RF_LIGHTS_anim_land_all_on_f`
- `Colimata/CON_RF_LIGHTS_anim_taxi_all_off_f`
- `Colimata/CON_RF_LIGHTS_anim_taxi_all_on_f`
- `Colimata/CON_RF_LIGHTS_ind_wshielddeice_L_i`
- `Colimata/CON_RF_LIGHTS_ind_wshielddeice_R_i`
- `Colimata/CON_RF_LIGHTS_sw_demist_L_i`
- `Colimata/CON_RF_LIGHTS_sw_demist_R_i`
- `Colimata/CON_RF_LIGHTS_sw_land_taxi_1_ext_i`
- `Colimata/CON_RF_LIGHTS_sw_land_taxi_1_on_i`
- `Colimata/CON_RF_LIGHTS_sw_land_taxi_2_ext_i`
- `Colimata/CON_RF_LIGHTS_sw_land_taxi_2_on_i`
- `Colimata/CON_RF_LIGHTS_sw_main_land_1_ext_i`
- `Colimata/CON_RF_LIGHTS_sw_main_land_1_on_i`
- `Colimata/CON_RF_LIGHTS_sw_main_land_2_ext_i`
- `Colimata/CON_RF_LIGHTS_sw_main_land_2_on_i`
- `Colimata/CON_RF_LIGHTS_sw_main_land_all_off_i`
- `Colimata/CON_RF_LIGHTS_sw_main_land_all_on_i`
- `Colimata/CON_RF_LIGHTS_sw_taxi_all_off_i`
- `Colimata/CON_RF_LIGHTS_sw_taxi_all_on_i`
- `Colimata/CON_RF_LIGHTS_sw_taxi_turn_<N>_i`
- `Colimata/CON_RF_LIGHTS_sw_visor_deice_L_i`
- `Colimata/CON_RF_LIGHTS_sw_visor_deice_R_i`
- `Colimata/CON_RF_LIGHTS_sw_wshield_deice_L_i`
- `Colimata/CON_RF_LIGHTS_sw_wshield_deice_R_i`

### `RF_MASTERW` — 6 patterns
- `Colimata/CON_RF_MASTERW_sw_cancel_L_i`
- `Colimata/CON_RF_MASTERW_sw_cancel_R_i`
- `Colimata/CON_RF_MASTERW_sw_inhibit_L_i`
- `Colimata/CON_RF_MASTERW_sw_inhibit_R_i`
- `Colimata/CON_RF_MASTERW_sw_lgts_test_L_i`
- `Colimata/CON_RF_MASTERW_sw_lgts_test_R_i`

### `RP_ENG` — 21 patterns
- `Colimata/CON_RP_ENG_anim_autoign_all_off_f`
- `Colimata/CON_RP_ENG_anim_autoign_all_on_f`
- `Colimata/CON_RP_ENG_anim_flightrat_all_CL_f`
- `Colimata/CON_RP_ENG_anim_flightrat_all_CRS_f`
- `Colimata/CON_RP_ENG_anim_rating_all_FL_f`
- `Colimata/CON_RP_ENG_anim_rating_all_TO_f`
- `Colimata/CON_RP_ENG_sw_autoign_all_off_i`
- `Colimata/CON_RP_ENG_sw_autoign_all_on_i`
- `Colimata/CON_RP_ENG_sw_autoign_eng_<N>_i`
- `Colimata/CON_RP_ENG_sw_autothr_eng1_i`
- `Colimata/CON_RP_ENG_sw_autothr_eng2_i`
- `Colimata/CON_RP_ENG_sw_autothr_eng3_i`
- `Colimata/CON_RP_ENG_sw_autothr_eng4_i`
- `Colimata/CON_RP_ENG_sw_flightrat_all_CL_i`
- `Colimata/CON_RP_ENG_sw_flightrat_all_CRS_i`
- `Colimata/CON_RP_ENG_sw_flightrat_eng_<N>_i`
- `Colimata/CON_RP_ENG_sw_hp_eng_<N>_i`
- `Colimata/CON_RP_ENG_sw_rating_all_FL_i`
- `Colimata/CON_RP_ENG_sw_rating_all_TO_i`
- `Colimata/CON_RP_ENG_sw_rating_eng_<N>_i`
- `Colimata/CON_RP_ENG_sw_thr_master_<N>_i`

### `RP_HYD` — 11 patterns
- `Colimata/CON_RP_HYD_sw_black_i`
- `Colimata/CON_RP_HYD_sw_relay_j_test_blue_i`
- `Colimata/CON_RP_HYD_sw_relay_j_test_green_i`
- `Colimata/CON_RP_HYD_sw_relay_jack_i`
- `Colimata/CON_RP_HYD_sw_test_blue_only_i`
- `Colimata/CON_RP_HYD_sw_test_green_only_i`
- `Colimata/CON_RP_HYD_sw_test_y_level_cover_i`
- `Colimata/CON_RP_HYD_sw_test_y_level_i`
- `Colimata/CON_RP_HYD_sw_test_yell_blue_i`
- `Colimata/CON_RP_HYD_sw_test_yell_green_i`
- `Colimata/CON_RP_HYD_sw_yellow_i`

### `RP_ICE` — 8 patterns
- `Colimata/CON_RP_ICE_sw_eng1_IGV_i`
- `Colimata/CON_RP_ICE_sw_eng2_IGV_i`
- `Colimata/CON_RP_ICE_sw_eng3_IGV_i`
- `Colimata/CON_RP_ICE_sw_eng4_IGV_i`
- `Colimata/CON_RP_ICE_sw_sec_altern_i`
- `Colimata/CON_RP_ICE_sw_sec_main_i`
- `Colimata/CON_RP_ICE_sw_temp_oride_i`
- `Colimata/CON_RP_ICE_sw_test_i`

### `RP_LIGHT` — 13 patterns
- `Colimata/CON_RP_LIGHT_sw_ROOF_f`
- `Colimata/CON_RP_LIGHT_sw_acf_anti_collis_i`
- `Colimata/CON_RP_LIGHT_sw_acf_emerg_i`
- `Colimata/CON_RP_LIGHT_sw_acf_lo_hi_test_i`
- `Colimata/CON_RP_LIGHT_sw_acf_nav_i`
- `Colimata/CON_RP_LIGHT_sw_acf_roof_i`
- `Colimata/CON_RP_LIGHT_sw_center_console_f`
- `Colimata/CON_RP_LIGHT_sw_center_dash_f`
- `Colimata/CON_RP_LIGHT_sw_center_flood_f`
- `Colimata/CON_RP_LIGHT_sw_fasten_seatblts_i`
- `Colimata/CON_RP_LIGHT_sw_glareshield_f`
- `Colimata/CON_RP_LIGHT_sw_no_smoking_i`
- `Colimata/CON_RP_LIGHT_sw_storm_i`

### `RP_ROOF` — 17 patterns
- `Colimata/CON_RP_ROOF_sw_ads_1_on_i`
- `Colimata/CON_RP_ROOF_sw_ads_2_on_i`
- `Colimata/CON_RP_ROOF_sw_ads_stby_on_i`
- `Colimata/CON_RP_ROOF_sw_adsep_test_i`
- `Colimata/CON_RP_ROOF_sw_drain_i`
- `Colimata/CON_RP_ROOF_sw_emerg_fddoor_i`
- `Colimata/CON_RP_ROOF_sw_emergev_but_i`
- `Colimata/CON_RP_ROOF_sw_emergev_canc_i`
- `Colimata/CON_RP_ROOF_sw_emergevac_sw_i`
- `Colimata/CON_RP_ROOF_sw_fuel_fwd_trans_i`
- `Colimata/CON_RP_ROOF_sw_fuel_trans_cover_i`
- `Colimata/CON_RP_ROOF_sw_grnd_call_i`
- `Colimata/CON_RP_ROOF_sw_htrs_i`
- `Colimata/CON_RP_ROOF_sw_iphone_i`
- `Colimata/CON_RP_ROOF_sw_mast_i`
- `Colimata/CON_RP_ROOF_sw_press_heat_<N>_i`
- `Colimata/CON_RP_ROOF_sw_steward_i`

### `RP_ROOFWD` — 1 patterns
- `Colimata/CON_RP_ROOFWD_lgt_brightness_f_f`

### `SE_SEATS` — 2 patterns
- `Colimata/CON_SE_SEATS_pilot_armrest_anim_f`
- `Colimata/CON_SE_SEATS_pilot_armrest_to_i`

### `SND` — 2 patterns
- `Colimata/CON_SND_Trim_bell_on_f`
- `Colimata/CON_SND_toilet_squash_i`

### `SND_ALERT` — 1 patterns
- `Colimata/CON_SND_ALERT_i`

### `SND_COPILOT` — 1 patterns
- `Colimata/CON_SND_COPILOT_i`

### `SND_ENGINE` — 1 patterns
- `Colimata/CON_SND_ENGINE_<N>_i`

### `SND_FE` — 1 patterns
- `Colimata/CON_SND_FE_i`

### `SND_INIT` — 1 patterns
- `Colimata/CON_SND_INIT_i`

### `SND_PILOT` — 1 patterns
- `Colimata/CON_SND_PILOT_i`

### `SW` — 1 patterns
- `Colimata/CON_SW_load_replace_ENG_i`

### `SW_TO` — 9 patterns
- `Colimata/CON_SW_TO_DOORS_cargo_vi`
- `Colimata/CON_SW_TO_DOORS_passenger_vi`
- `Colimata/CON_SW_TO_ENG_access_door_vi`
- `Colimata/CON_SW_TO_PANEL_elec_i`
- `Colimata/CON_SW_TO_PANEL_fuel_L_i`
- `Colimata/CON_SW_TO_PANEL_fuel_R_i`
- `Colimata/CON_SW_TO_PANEL_toilet_i`
- `Colimata/CON_SW_TO_RAT_i`
- `Colimata/CON_SW_TO_land_light_i`

### `SYS_BP` — 1 patterns
- `Colimata/CON_SYS_BP_connected_i`

### `SYS_CG` — 6 patterns
- `Colimata/CON_SYS_CG_aft_limit_pct_f`
- `Colimata/CON_SYS_CG_cp_pos_current_pct_f`
- `Colimata/CON_SYS_CG_fwd_limit_pct_f`
- `Colimata/CON_SYS_CG_mach_aft_limit_f`
- `Colimata/CON_SYS_CG_mach_fwd_limit_f`
- `Colimata/CON_SYS_CG_pos_current_pct_f`

### `SYS_ENG` — 4 patterns
- `Colimata/CON_SYS_ENG_HP_valve_vi`
- `Colimata/CON_SYS_ENG_N1_own_pct_vf`
- `Colimata/CON_SYS_ENG_N2_own_pct_vf`
- `Colimata/CON_SYS_ENG_NOZ_own_pct_vf`

### `SYS_FUEL` — 14 patterns
- `Colimata/CON_SYS_FUEL_tank_10_trim_fwd_kg_f`
- `Colimata/CON_SYS_FUEL_tank_11_trim_aft_kg_f`
- `Colimata/CON_SYS_FUEL_tank_1_feed_kg_f`
- `Colimata/CON_SYS_FUEL_tank_2_feed_kg_f`
- `Colimata/CON_SYS_FUEL_tank_3_feed_kg_f`
- `Colimata/CON_SYS_FUEL_tank_4_feed_kg_f`
- `Colimata/CON_SYS_FUEL_tank_5A_blue_lft_kg_f`
- `Colimata/CON_SYS_FUEL_tank_5_blue_lft_kg_f`
- `Colimata/CON_SYS_FUEL_tank_6_blue_lft_kg_f`
- `Colimata/CON_SYS_FUEL_tank_7A_blue_rgt_kg_f`
- `Colimata/CON_SYS_FUEL_tank_7_blue_rgt_kg_f`
- `Colimata/CON_SYS_FUEL_tank_8_blue_rgt_kg_f`
- `Colimata/CON_SYS_FUEL_tank_9_trim_fwd_kg_f`
- `Colimata/CON_SYS_FUEL_total_kg_f`

### `SYS_INIT` — 1 patterns
- `Colimata/CON_SYS_INIT_DONE_i`

### `SYS_L04` — 2 patterns
- `Colimata/CON_SYS_L04_ICE_windshield_L_i`
- `Colimata/CON_SYS_L04_ICE_windshield_R_i`

### `SYS_MAINMODE` — 1 patterns
- `Colimata/CON_SYS_MAINMODE_i`

### `SYS_NAV` — 2 patterns
- `Colimata/CON_SYS_NAV_gotonew_wayp_i`
- `Colimata/CON_SYS_NAV_proCIVA_on_i`

### `SYS_SET` — 20 patterns
- `Colimata/CON_SYS_SET_ap180ft_disc_i`
- `Colimata/CON_SYS_SET_ap_dis_dev_i`
- `Colimata/CON_SYS_SET_autoland_ext_i`
- `Colimata/CON_SYS_SET_option_A_i`
- `Colimata/CON_SYS_SET_option_B_i`
- `Colimata/CON_SYS_SET_rs_eng_panel_i`
- `Colimata/CON_SYS_SET_rs_engines_i`
- `Colimata/CON_SYS_SET_rs_lg_bays_i`
- `Colimata/CON_SYS_SET_rs_lg_i`
- `Colimata/CON_SYS_SET_rs_lg_object_i`
- `Colimata/CON_SYS_SET_rs_pass_cabin_i`
- `Colimata/CON_SYS_SET_rs_ut_vehicles_i`
- `Colimata/CON_SYS_SET_sound_ckpt_alerts_f`
- `Colimata/CON_SYS_SET_sound_ckpt_copilot_f`
- `Colimata/CON_SYS_SET_sound_ckpt_eng_f`
- `Colimata/CON_SYS_SET_sound_ckpt_fans_f`
- `Colimata/CON_SYS_SET_sound_out_eng_f`
- `Colimata/CON_SYS_SET_sound_trimbell_f`
- `Colimata/CON_SYS_SET_ui_q_a_GUI_i`
- `Colimata/CON_SYS_SET_xCIVA_ext_i`

### `SYS_SND` — 6 patterns
- `Colimata/CON_SYS_SND_copilot_i`
- `Colimata/CON_SYS_SND_copilot_int_f`
- `Colimata/CON_SYS_SND_engineer_i`
- `Colimata/CON_SYS_SND_engineer_int_f`
- `Colimata/CON_SYS_SND_pilot_i`
- `Colimata/CON_SYS_SND_pilot_int_f`

### `SYS_SOURCE` — 1 patterns
- `Colimata/CON_SYS_SOURCE_ADC_off_i`

### `SYS_SPEED` — 2 patterns
- `Colimata/CON_SYS_SPEED_limit_current_Mach_f`
- `Colimata/CON_SYS_SPEED_limit_current_kts_f`

### `SYS_TRIM` — 4 patterns
- `Colimata/CON_SYS_TRIM_elevon_f`
- `Colimata/CON_SYS_TRIM_fuel_current_i`
- `Colimata/CON_SYS_TRIM_fuel_request_i`
- `Colimata/CON_SYS_TRIM_fuel_trimming_i`

### `TA` — 3 patterns
- `Colimata/CON_TA_tablet_engines_i`
- `Colimata/CON_TA_tablet_stowage_i`
- `Colimata/CON_TA_tablet_window_i`

### `TESTVALUE_1` — 1 patterns
- `Colimata/CON_TESTVALUE_<N>_f`

### `TESTVALUE_2` — 1 patterns
- `Colimata/CON_TESTVALUE_<N>_f`

### `TESTVALUE_3` — 1 patterns
- `Colimata/CON_TESTVALUE_<N>_f`

### `VEH` — 27 patterns
- `Colimata/CON_VEH_anim_cater_AFT_off_i`
- `Colimata/CON_VEH_anim_cater_FWD_off_i`
- `Colimata/CON_VEH_anim_convey_AFT_off_i`
- `Colimata/CON_VEH_anim_convey_FWD_off_i`
- `Colimata/CON_VEH_anim_fueltruck_L_off_i`
- `Colimata/CON_VEH_anim_fueltruck_R_off_i`
- `Colimata/CON_VEH_anim_loading_i`
- `Colimata/CON_VEH_anim_pushb_doors_deg_f`
- `Colimata/CON_VEH_anim_pushb_lightrot_deg_f`
- `Colimata/CON_VEH_anim_pushb_lights_on_i`
- `Colimata/CON_VEH_anim_pushb_pos_fb_m_f`
- `Colimata/CON_VEH_anim_pushb_pos_lr_m_f`
- `Colimata/CON_VEH_anim_pushb_pos_rot_f`
- `Colimata/CON_VEH_anim_pushb_vertical_cm_f`
- `Colimata/CON_VEH_anim_pushb_wheel_aft_f`
- `Colimata/CON_VEH_anim_pushb_wheel_fwd_f`
- `Colimata/CON_VEH_anim_pushb_wturn_deg_f`
- `Colimata/CON_VEH_night_light_f`
- `Colimata/CON_VEH_sw_load_aircon_i`
- `Colimata/CON_VEH_sw_load_catering_i`
- `Colimata/CON_VEH_sw_load_conveyors_i`
- `Colimata/CON_VEH_sw_load_fridge_i`
- `Colimata/CON_VEH_sw_load_fueltruck_i`
- `Colimata/CON_VEH_sw_load_gpu_i`
- `Colimata/CON_VEH_sw_load_pushback_i`
- `Colimata/CON_VEH_sw_load_stairs_i`
- `Colimata/CON_VEH_sw_load_van_i`


## Runtime surface registry

`meridianatc/atc/colimata_surface.py` is the machine-readable catalogue of
this complete 2,269-dataref surface. It stores only stable paths and derived
metadata — never X-Plane Web API numeric ids, which are session-local.
Entries are classified as cockpit controls, indicators, animations, GUI,
presentation, state or internal datarefs. The catalogue currently exposes
more than 800 scalar operable controls/settings.

Only continuously monitored operational state belongs in
`XP_READ_ALIASES`; subscribing all lamps, gauges and animations at the
normal control rate would flood the UDP interface. For the remaining panel
controls, `colimata.panel_control(director, selector, position)` resolves a
full path or stable generated key and writes scalar controls idempotently.
`FlightDirector.colimata_control()` exposes the same capability to FO
automation. Ambiguous rotary/test/emergency controls deliberately require an
explicit numeric detent rather than guessed boolean semantics.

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
