# ATC/user/traffic interaction audit — 2026-12-16

Method: live transcripts (logs-xplane-matrix/radio.jsonl, ~7,700 exchanges today) plus
line-by-line reads of the controller/watch/traffic interaction logic against ICAO 4444,
CAP 413 and JO 7110.65 references. The audit suites (test_atc_audit, phraseology,
controller regressions, tower conflict watch, runway deadlock) all pass — so the
oddities below are things no test currently pins down.

## Confirmed oddities (transcript-evidenced)

### 1. False runway-incursion accusations — widespread (HIGH)
39 accusations today, most of them false. The user's own aircraft is accused
repeatedly while lawfully on the runway under a line-up or takeoff clearance:

- 20:48:55 tower: "Baron two Xray Papa ... cleared for takeoff runway zero six at
  taxiway Bravo four" — 20:50:06 tower: "Baron two Xray Papa, hold position, you
  have entered runway zero six without a clearance." Same runway, valid clearance,
  accusation during the roll. Then at 20:51:08 the same tower cheerily hands the
  "incursion" aircraft to departure.
- Repeats within seconds (00:31:52 and 00:31:57) prove `advise_once` does not stick —
  either the key varies or the session memory resets.

Analysis: `watch.py`'s `_allowed()` depends solely on `session.cleared_runway`.
Anything that clears that field while the aircraft is still on the pavement
(crossing spend/abort paths, session rebuilds, clearance spending at rotation) makes
the same controller that issued the clearance accuse the aircraft of violating it.
No real-world analog — a tower never forgets its own clearance.

### 2. Traffic instruction sequencing inversion (HIGH)
Luxair niner eight Echo Delta, 20:44:28–20:44:54:

- 20:44:28 "cleared for takeoff runway zero six" (before any line-up!)
- 20:44:50 "line up and wait runway zero six" (AFTER the takeoff clearance)
- 20:44:51 "cleared for takeoff" again
- 20:44:53 "taxi via Alpha, Bravo, Echo" — a taxi clearance AFTER the takeoff clearance
- 20:44:54 "line up and wait ... at taxiway Echo"

Cargolux 522 similar: "line up and wait" 20:46:49, then "taxi via Foxtrot" 20:47:40.

Real-world sequence is strictly taxi then line up then takeoff clearance. The state
machine issues instructions in scrambled order, sometimes within seconds of each
other, and re-issues duplicates ("cleared for takeoff" twice in one second).
Frequency discipline: no real tower machine-guns four contradictory instructions
in 25 seconds.

### 3. Intersection/takeoff clearance before the aircraft is at the holding point (MED)
The traffic aircraft above were being cleared while still taxiing. Real towers clear
a departure when it is visibly at or approaching the holding point (or reported ready).
Clearing aircraft still taxiing toward the runway corrupts the sequence invariants the
rest of the logic depends on.

### 4. Runway-in-use flip while departures are being worked (LOW-MED)
20:50:41 "All stations, runway two fower in use. Information Victor now current" —
while several departures were mid-sequence on 06, and the tower continued issuing
runway-06 taxi and takeoff instructions afterwards. Defensible for already-cleared
traffic, but the configuration change with aircraft in the pipeline deserves a
tighter cut-off (no new 06 sequences once the change is decided).

## Cleared as NOT oddities (verified correct)

- Digit pronunciation ("tree", "fower", "niner") correct per ICAO.
- Night VFR-to-IFR re-filing: deliberate and documented (SERA.5010 — night VFR outside
  the US is its own qualification). The Baron's "request IFR clearance" at night is
  correct filing behavior, not a bug.
- Conditional land-after/anticipated-separation logic faithfully implements CAP 413
  and JO 7110.65 3-10-6 with the correct exclusions.
- CTAF self-announcement at Bitburg ("sixteen miles southwest...") correct in form.

## Gray areas worth a product decision

- VFR flight receiving radar vectors and an RNAV approach clearance into an
  uncontrolled field. Once re-filed IFR (night) this is legal — but if the flight
  had stayed VFR it would be wrong. Worth a test pinning the transition.

## Fixes landed (evening of 2026-12-16)

- `3694bce` — the straight-in stabilization gate no longer judges circuit
  positioning: the rejoin descends through the gate height miles out on the
  downwind by design, and calling that an unstable final put the Baron into
  a perpetual go-around loop. (Flight-execution oddity found during the audit.)
- `a280d1a` — incursion advisories no longer re-arm on a detection flicker at
  speed (the within-seconds repeats); when an accusation does fire, the log now
  captures cleared_runway/cleared_takeoff/crossing state so the remaining
  false-positive root cause is pinned on its next occurrence instead of guessed.
- `a280d1a` — the second half of a cut taxi is never spoken once the departure
  sequence has moved past taxiing: the Luxair inversion (takeoff clearance,
  then a taxi clearance half a minute later) is closed. Regressions in
  test_live_managed.py.

## Still open

- Incursion false-positive root cause: diagnostic capture armed, awaiting the
  next occurrence in the live matrix.
- Premature "ready for departure" while still taxiing: the phase timer advances
  taxi->ready without positional proof the aircraft is at the holding point;
  when the taxi object completes short of the hold (cut taxi, stopped taxi)
  the sequence runs ahead of the aeroplane. Not yet fixed.
- The machine-gun re-issue (duplicate "cleared for takeoff" within seconds):
  the takeoff command does not advance the phase until physically executed,
  so the work loop re-issues. Mitigated indirectly by the positional work but
  worth its own guard.

