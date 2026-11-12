// TrashTalk web controller (Phase 1.5A, revised: toggle semantics).
// Pairing token comes from the QR URL (?pair=...); a claimed session id stays
// in memory only. Direction buttons are toggles: first tap starts a direction,
// tapping it again / STOP / another direction stops it. While active, the
// command repeats every ~100 ms to feed the server motion lease. Connection is
// an explicit CONNECT/DISCONNECT toggle; after an explicit disconnect the page
// never re-claims by itself. Heartbeats go out every ~500 ms, /api/status is
// polled. The server watchdogs remain authoritative.
(() => {
  "use strict";

  const pairToken = new URLSearchParams(location.search).get("pair") || "";
  let sessionId = null;
  let seq = 0;
  let activeDir = null;      // latched direction command, or null
  let refreshTimer = null;
  let connected = false;     // explicit connect/disconnect toggle state

  const $ = (id) => document.getElementById(id);
  const badge = $("badge"), mode = $("mode"), msg = $("msg"), conn = $("conn");

  async function api(path, body) {
    const res = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    return { status: res.status, data: await res.json().catch(() => ({})) };
  }

  function setBadge(on) {
    badge.textContent = on ? "CONNECTED" : "OFFLINE";
    badge.className = "badge " + (on ? "online" : "offline");
  }

  function setConnButton() {
    conn.textContent = connected ? "DISCONNECT" : "CONNECT";
  }

  function markActiveBtn() {
    document.querySelectorAll("button[data-command]").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.command === activeDir);
    });
  }

  async function claim() {
    if (!pairToken) {
      msg.textContent = "No pair token; open the page from the QR URL.";
      return;
    }
    const { data } = await api("/api/session", { pair_token: pairToken });
    if (data.ok) {
      sessionId = data.session_id;
      setBadge(true);
      msg.textContent = "Connected";
    } else {
      connected = false;
      setConnButton();
      msg.textContent = "Rejected: " + (data.error || "unknown error");
    }
  }

  async function heartbeat() {
    if (!sessionId) return;
    const { data } = await api("/api/heartbeat", { session_id: sessionId });
    if (!data.ok) {
      // Lease expired server-side. Do NOT auto-reclaim; the user reconnects
      // explicitly with CONNECT.
      stopDir();
      sessionId = null;
      connected = false;
      setBadge(false);
      setConnButton();
      msg.textContent = "Session expired; tap CONNECT to reconnect.";
    }
  }

  async function pollStatus() {
    try {
      const res = await fetch("/api/status");
      const s = await res.json();
      mode.textContent = s.mode;
      if (sessionId && s.connected) setBadge(true);
      else if (!sessionId) setBadge(false);
      // No auto-claim here: silent reconnects are forbidden (P1.5-R16).
    } catch (e) {
      // Server unreachable: nothing to do here, watchdogs handle the robot.
    }
  }

  function send(command) {
    if (!sessionId) {
      msg.textContent = "Not connected; tap CONNECT first.";
      return;
    }
    seq += 1;
    msg.textContent = command === "STOP" ? "Robot stopped" : command;
    api("/api/control", { session_id: sessionId, seq, command })
      .then(({ data }) => {
        if (!data.ok) { msg.textContent = "Rejected: " + data.error; disconnect(); }
      });
  }

  // Toggle semantics: a latched direction keeps refreshing its command every
  // ~100 ms (motion lease); tapping it again or STOP clears it.
  function startDir(command) {
    if (activeDir === command) { stopDir(); return; }
    stopDir(true);
    activeDir = command;
    send(command);
    refreshTimer = setInterval(() => send(activeDir), 100);
    markActiveBtn();
  }

  function stopDir(silent) {
    if (refreshTimer) { clearInterval(refreshTimer); refreshTimer = null; }
    if (activeDir) {
      activeDir = null;
      if (!silent) send("STOP");
    }
    markActiveBtn();
  }

  async function disconnect() {
    stopDir(true);
    if (sessionId) {
      try {
        await api("/api/release", { session_id: sessionId });
      } catch (e) { /* best effort; server watchdog will clean up */ }
    }
    sessionId = null;
    connected = false;
    setBadge(false);
    setConnButton();
    msg.textContent = "Disconnected";
  }

  document.querySelectorAll("button[data-command]").forEach((btn) => {
    const command = btn.dataset.command;
    btn.addEventListener("pointerdown", (e) => {
      e.preventDefault();
      if (command === "STOP") { stopDir(); send("STOP"); }
      else startDir(command);
    });
  });

  conn.addEventListener("click", () => {
    if (connected) {
      disconnect();
    } else {
      connected = true;
      setConnButton();
      msg.textContent = "Connecting...";
      claim();
    }
  });

  // Safe shutdown attempts; the server watchdog is authoritative anyway.
  document.addEventListener("visibilitychange", () => {
    if (document.hidden && sessionId) {
      navigator.sendBeacon &&
        navigator.sendBeacon("/api/release",
          JSON.stringify({ session_id: sessionId }));
      sessionId = null;
      connected = false;
      setBadge(false);
      setConnButton();
      msg.textContent = "Page hidden; tap CONNECT to reconnect.";
    }
  });
  window.addEventListener("blur", () => sessionId && stopDir());

  // Keyboard fallback for laptop testing (toggle semantics, no auto-repeat).
  const keys = { ArrowUp: "FORWARD", ArrowDown: "BACKWARD", w: "FORWARD",
                 s: "BACKWARD", a: "LEFT", d: "RIGHT", " ": "STOP" };
  document.addEventListener("keydown", (e) => {
    if (e.repeat) return;               // toggle, not hold
    const command = keys[e.key];
    if (!command) return;
    e.preventDefault();
    if (command === "STOP") { stopDir(); send("STOP"); }
    else startDir(command);
  });

  setBadge(false);
  setConnButton();
  setInterval(heartbeat, 500); // session lease watchdog feed
  setInterval(pollStatus, 500);

  // Vision panel (P1.5-R17): raw stream + object_present status from the
  // Phase 2 detector on :8081; degrades to "Vision offline" when not running.
  const vision = $("vision"), vState = $("vision-state"),
        vImg = $("vision-stream"), vToggle = $("vision-toggle");
  const visionBase = `${location.protocol}//${location.hostname}:8081`;
  vToggle.addEventListener("click", () => {
    vision.hidden = !vision.hidden;
    vToggle.textContent = vision.hidden ? "VISION ▸" : "VISION ▾";
  });
  let visionUp = null; // null = never checked
  async function pollVision() {
    try {
      const res = await fetch(`${visionBase}/state`);
      const s = await res.json();
      if (!visionUp) {
        visionUp = true;
        vImg.src = `${visionBase}/raw`; // stream starts once reachable
      }
      vState.textContent =
        `object_present ${s.object_present} (raw ${s.raw ? 1 : 0}, ` +
        `+${s.positives} -${s.negatives})`;
      vState.className = "vonline";
    } catch (e) {
      if (visionUp !== false) {
        visionUp = false;
        vImg.removeAttribute("src");
        vState.textContent = "Vision offline";
        vState.className = "voffline";
      }
    }
  }
  setInterval(pollVision, 500);
})();
