// TrashTalk web controller (Phase 1.5A).
// Pairing token comes from the QR URL (?pair=...); a claimed session id stays
// in memory only. Press-and-hold repeats a direction every ~100 ms, a STOP is
// sent on release, heartbeats go out every ~500 ms, /api/status is polled.
(() => {
  "use strict";

  const pairToken = new URLSearchParams(location.search).get("pair") || "";
  let sessionId = null;
  let seq = 0;
  let holdTimer = null;
  let holdCommand = null;

  const $ = (id) => document.getElementById(id);
  const badge = $("badge"), mode = $("mode"), msg = $("msg");

  async function api(path, body) {
    const res = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    return { status: res.status, data: await res.json().catch(() => ({})) };
  }

  function setBadge(connected) {
    badge.textContent = connected ? "CONNECTED" : "OFFLINE";
    badge.className = "badge " + (connected ? "online" : "offline");
  }

  async function claim() {
    const { data } = await api("/api/session", { pair_token: pairToken });
    if (data.ok) {
      sessionId = data.session_id;
      setBadge(true);
      msg.textContent = "Connected";
    } else {
      msg.textContent = data.error || "claim rejected (" + data.error + ")";
    }
  }

  async function heartbeat() {
    if (!sessionId) return;
    const { data } = await api("/api/heartbeat", { session_id: sessionId });
    if (!data.ok) {
      // Lease expired server-side; try to re-claim a fresh session.
      sessionId = null;
      setBadge(false);
      msg.textContent = "Session expired, re-pairing...";
      claim();
    }
  }

  async function pollStatus() {
    try {
      const res = await fetch("/api/status");
      const s = await res.json();
      mode.textContent = s.mode;
      if (s.connected && sessionId) setBadge(true);
      // If we hold no session but the page shows one is active, try claiming.
      if (!sessionId && pairToken) claim();
    } catch (e) {
      // Server unreachable: nothing to do here, watchdogs handle the robot.
    }
  }

  function send(command) {
    if (!sessionId) {
      msg.textContent = "No session; tap the page URL from the QR first.";
      return;
    }
    seq += 1;
    msg.textContent = command === "STOP" ? "Robot stopped" : command;
    api("/api/control", { session_id: sessionId, seq, command })
      .then(({ data }) => {
        if (!data.ok) { msg.textContent = "Rejected: " + data.error; release(); }
      });
  }

  async function release() {
    stopHold();
    if (sessionId) {
      try {
        await api("/api/release", { session_id: sessionId });
      } catch (e) { /* best effort; server watchdog will clean up */ }
    }
    sessionId = null;
    setBadge(false);
    msg.textContent = "Released";
  }

  function startHold(command) {
    if (holdTimer) return;
    holdCommand = command;
    send(command);
    holdTimer = setInterval(() => send(holdCommand), 100);
  }
  function stopHold() {
    if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
    if (holdCommand) { send("STOP"); holdCommand = null; }
  }

  document.querySelectorAll("button[data-command]").forEach((btn) => {
    const command = btn.dataset.command;
    if (command === "STOP") {
      btn.addEventListener("pointerdown", () => send("STOP"));
      return;
    }
    btn.addEventListener("pointerdown", (e) => {
      e.preventDefault();
      btn.setPointerCapture(e.pointerId);
      startHold(command);
    });
    ["pointerup", "pointercancel"].forEach((ev) =>
      btn.addEventListener(ev, stopHold));
  });

  $("release").addEventListener("click", release);

  // Safe shutdown attempts; the server watchdog is authoritative anyway.
  ["visibilitychange"].forEach((ev) =>
    document.addEventListener(ev, () => {
      if (document.hidden && sessionId) {
        navigator.sendBeacon &&
          navigator.sendBeacon("/api/release",
            JSON.stringify({ session_id: sessionId }));
        sessionId = null;
      }
    }));
  window.addEventListener("blur", () => sessionId && stopHold());

  // Keyboard fallback for laptop testing.
  const keys = { ArrowUp: "FORWARD", ArrowDown: "BACKWARD", w: "FORWARD", s: "BACKWARD",
                 a: "LEFT", d: "RIGHT", " ": "STOP" };
  document.addEventListener("keydown", (e) => {
    const command = keys[e.key];
    if (command) { e.preventDefault(); command === "STOP" ? send("STOP") : startHold(command); }
  });
  document.addEventListener("keyup", (e) => { if (keys[e.key]) stopHold(); });

  claim();                     // page already carries ?pair=...
  setInterval(heartbeat, 500); // session lease watchdog feed
  setInterval(pollStatus, 500);
})();
