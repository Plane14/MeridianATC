# Navigation data: simulator first, bundled data as backup

What each kind of navigation data is read from, in order. The bundled
`nav.sqlite` (OurAirports + hand-kept CSVs) answers only where the running
simulator has nothing.

| Data | MSFS (primary) | X-Plane (primary) | Backup |
|---|---|---|---|
| Runways | SimConnect facility data (`integrations/runways.py`) | the owning scenery pack's `apt.dat` (`xpground.py`) | runway cache of an earlier sim session, then `nav.sqlite` |
| Frequencies | facility data (`facilities.py`) | `apt.dat` 50-56 / 1050-1056 (`xpground.py`) | published rows, set aside in `frequencies_published` (restore: `freq <ICAO> --restore`) |
| Taxiways, stands | facility data (`taxiways.py`) | `apt.dat` 1201/1202/1300 | invented route |
| SIDs, STARs, approaches | facility data (`terminal_procedures.py`, `approaches.py`) | `CIFP/<ICAO>.dat`, Custom Data before default (`cifp.py`) | none (approach defaults to "the ILS") |
| Fixes (routes) | facility data (`fixes.py`) | `earth_fix.dat` (`XPlaneFixes`) | none: `nav.sqlite` has no intersections |
| VOR/NDB | facility data, per ident (`navaids.py`) | `earth_nav.dat` for ident and area lookups (`xpnavaids.py`, via `NavDB.use_sim_navaids`) | `nav.sqlite` navaids |
| Localizers | facility data | `earth_nav.dat` rows 4/5 | none |
| Airspace | panel feed of facility boundaries (`simspace.feed_msfs`) | `Custom Data`/default airspace files (`simspace.py`) | FAA NASR + hand-kept CSVs, merged |
| Airports list, names, spoken names, FIRs, sectors | — | — | `nav.sqlite`, VATSpy, NASR (no simulator source used) |

## Still bundled-first, and why

- **Airport search (`nearest_airport`, `airports_in_box`)**: 34 call sites,
  many per scan. The simulator equivalents are a facility list request
  (MSFS, `SimConnect_RequestFacilitiesList_EX1`, asynchronous, radius-limited)
  and a scan of every `apt.dat` (X-Plane, the global file is ~12 M lines).
  The next step is an indexed per-session overlay fed in the background,
  the same as the runway overlay. A full read on every lookup is too slow.
- **MSFS area navaid lookups**: one SimConnect round trip per ident takes
  up to 6 s. That is acceptable for the resolvers, but not for
  `NavDB.nearest_navaids`, which the readback matcher calls per
  transmission. The fix is the same facility-list subscription
  (VOR/NDB, `SimConnect_SubscribeToFacilities_EX1`), kept in memory.
- **Names, spoken callsigns, FIR/sector geometry**: the simulators do not
  publish them in a usable form. These stay bundled.

## Layering rules

- X-Plane reads `Custom Data` *instead of* `Resources/default data` when a
  subscription is installed. The readers rank Custom Data first and keep
  the default tree only to fill gaps. A fix's ICAO region is matched
  before the data tree.
- Sim answers are range-checked against where they will be used. A
  runway's navaid more than 60 NM from the field is ignored, because idents
  repeat worldwide.
- Live overlays are rebound when the X-Plane plugin reports its install
  root (`_xp_navaids`, `_cifp_source`). An overlay built from the
  install-list guess may belong to a different install.
