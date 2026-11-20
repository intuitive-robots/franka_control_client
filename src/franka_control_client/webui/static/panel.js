// Hold buttons, keyboard shortcuts (the app's own keys) and the connection badge.
// A hold sends a heartbeat every 100 ms; the server forgets it 300 ms after the last one, so a closed tab
// or a lost network stops it too. Buttons are re-rendered on every state change, so a hold is tracked by
// button id, not by element.
(function () {
  const HEARTBEAT_MS = 100;
  let holding = null;       // {id, timer, key}

  const post = (path) => fetch(path, { method: "POST" }).catch(() => {});

  function startHold(btn, key) {
    if (holding || btn.disabled) return;
    const id = btn.dataset.id;
    post("cmd/" + id);
    holding = { id, key, timer: setInterval(() => post("hold/" + id), HEARTBEAT_MS) };
    document.body.classList.add("holding");
  }

  function stopHold() {
    if (!holding) return;
    clearInterval(holding.timer);
    post("release/" + holding.id);
    holding = null;
    document.body.classList.remove("holding");
  }

  document.addEventListener("pointerdown", (e) => {
    const btn = e.target.closest("button[data-hold]");
    if (!btn) return;
    e.preventDefault();
    startHold(btn, null);
  });
  for (const ev of ["pointerup", "pointercancel"]) document.addEventListener(ev, stopHold);
  window.addEventListener("blur", stopHold);
  document.addEventListener("visibilitychange", () => { if (document.hidden) stopHold(); });
  document.addEventListener("contextmenu", (e) => { if (e.target.closest("button[data-hold]")) e.preventDefault(); });

  function keyOf(e) { return e.key === "Escape" ? "q" : e.key.length === 1 ? e.key.toLowerCase() : null; }

  document.addEventListener("keydown", (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey || e.target.closest("input, textarea")) return;
    const key = keyOf(e);
    if (key === null) return;
    const btn = [...document.querySelectorAll("#state button[data-key]")].find((b) => b.dataset.key === key);
    if (!btn) return;
    e.preventDefault();
    if (e.repeat) return;
    if (btn.hasAttribute("data-hold")) startHold(btn, key);
    else btn.click();
  });
  document.addEventListener("keyup", (e) => { if (holding && holding.key === keyOf(e)) stopHold(); });

  document.body.addEventListener("htmx:sseOpen", () => document.body.classList.remove("offline"));
  document.body.addEventListener("htmx:sseError", () => { document.body.classList.add("offline"); stopHold(); });
})();
