/* Canonical quick-reply phrases shared across Web UI, MSFS Panel, and EFB. */
(function (global) {
  "use strict";

  const FALLBACK_IFR = {
    preflight: ["request clearance", "request pushback", "radio check"],
    cleared: ["ready to taxi", "request pushback"],
    pushback: ["ready to taxi"],
    taxi_out: ["holding short, ready for departure", "say again"],
    holding_short: ["holding short, ready for departure"],
    lined_up: ["ready for departure"],
    takeoff: ["with you, climbing", "request climb"],
    departure: ["with you, climbing", "request climb", "request direct"],
    enroute: ["request climb", "request descent", "request direct"],
    descent: ["request descent", "request approach", "field in sight"],
    approach: ["request approach", "field in sight", "going around"],
    landing: ["going around", "request taxi to parking"],
    landed: ["request taxi to parking"],
    taxi_in: ["request taxi to parking"],
  };

  const FALLBACK_VFR_CIRCUIT = [
    "downwind", "final", "touch and go", "full stop", "runway vacated",
    "leaving the zone",
  ];

  const FALLBACK_VFR = {
    preflight: ["request taxi", "radio check"],
    cleared: ["request taxi"],
    taxi_out: ["ready for departure", "say again"],
    holding_short: ["ready for departure"],
    lined_up: ["lined up"],
    takeoff: ["leaving the zone", "downwind"],
    departure: ["leaving the zone", "request frequency change"],
    enroute: ["inbound for landing", "request frequency change"],
    descent: ["inbound for landing", "downwind"],
    approach: ["downwind", "final", "full stop"],
    landing: ["full stop", "runway vacated"],
    landed: ["runway vacated", "request taxi to parking"],
    taxi_in: ["request taxi to parking"],
  };

  const AIRBORNE = new Set([
    "takeoff", "departure", "enroute", "descent", "approach", "landing",
  ]);

  let currentIfr = Object.assign({}, FALLBACK_IFR);
  let currentVfr = Object.assign({}, FALLBACK_VFR);
  let currentVfrCircuit = FALLBACK_VFR_CIRCUIT.slice();

  async function load() {
    try {
      const response = await fetch("/api/phrases", { cache: "no-store" });
      if (!response.ok) return null;
      const data = await response.json();
      if (data && data.phrases) currentIfr = Object.assign({}, currentIfr, data.phrases);
      if (data && data.vfr_phrases) currentVfr = Object.assign({}, currentVfr, data.vfr_phrases);
      if (data && Array.isArray(data.vfr_circuit)) currentVfrCircuit = data.vfr_circuit.slice();
      return data;
    } catch (_err) {
      return null;
    }
  }

  function forFlight(flight) {
    const f = flight || {};
    const phase = f.phase || "preflight";
    if ((f.rules || "IFR") !== "VFR") {
      return [phase, currentIfr[phase] || ["say again", "radio check"]];
    }
    if (f.pattern_work && AIRBORNE.has(phase)) {
      return ["vfr-circuit", currentVfrCircuit];
    }
    return [`vfr-${phase}`, currentVfr[phase] || ["say again", "radio check"]];
  }

  global.MeridianPhrases = {
    load,
    forFlight,
    all: () => ({ ifr: currentIfr, vfr: currentVfr, vfrCircuit: currentVfrCircuit }),
  };
})(window);
