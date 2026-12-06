/* Browser-native API & WebSocket URL helpers (zero bundler/Node required). */
(function (global) {
  "use strict";

  async function getJson(path) {
    const response = await fetch(path, { cache: "no-store" });
    if (!response.ok) return null;
    return response.json();
  }

  async function postJson(path, body) {
    const response = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body || {}),
    });
    return response.json();
  }

  function wsUrl(path) {
    const proto = global.location.protocol === "https:" ? "wss:" : "ws:";
    return `${proto}//${global.location.host}${path || "/ws"}`;
  }

  global.MeridianApi = { getJson, postJson, wsUrl };
})(window);
