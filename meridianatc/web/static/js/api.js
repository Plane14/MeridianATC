/* Browser-native API & WebSocket URL helpers (zero bundler/Node required). */
(function (global) {
  "use strict";

  async function getJson(path) {
    try {
      const response = await fetch(path, { cache: "no-store" });
      if (!response.ok) return null;
      return await response.json();
    } catch (_error) {
      return null;
    }
  }

  async function postJson(path, body) {
    try {
      const response = await fetch(path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body || {}),
      });
      if (!response.ok) return null;
      return await response.json();
    } catch (_error) {
      return null;
    }
  }

  function wsUrl(path) {
    const proto = global.location.protocol === "https:" ? "wss:" : "ws:";
    return `${proto}//${global.location.host}${path || "/ws"}`;
  }

  global.MeridianApi = { getJson, postJson, wsUrl };
})(window);
