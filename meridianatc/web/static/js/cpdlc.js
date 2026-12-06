/* CPDLC uplink/downlink helpers shared across screens. */
(function (global) {
  "use strict";

  async function respond(choice) {
    return global.MeridianApi.postJson("/api/cpdlc", { response: String(choice || "") });
  }

  async function request(body) {
    return global.MeridianApi.postJson("/api/cpdlc/request", body || {});
  }

  global.MeridianCpdlc = { respond, request };
})(window);
