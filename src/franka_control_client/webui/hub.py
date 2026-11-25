"""ControlHub: what the web page shows (state, buttons, episodes, optional stats) and the presses it sends back, shared between
the robot loop thread and the web server thread, and the notes typed on the page. Presses come out of poll() as the app's own key strings, so
the app handles them like keyboard or Quest input."""
from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass
from typing import Optional, Sequence

HOLD_TIMEOUT_S = 0.3


@dataclass(frozen=True)
class Button:
    id: str                          # in the URL, only accepted while the button is shown
    key: str                         # sent to the app
    label: str
    hold: bool = False               # held: the page sends heartbeats while pressed, see held()
    confirm: Optional[str] = None
    style: str = ""                  # "primary", "danger" or "active"


@dataclass(frozen=True)
class Column:
    field: str
    label: str


@dataclass(frozen=True)
class Stat:
    label: str
    value: str
    note: str = ""                   # smaller text under the value
    style: str = ""                  # "ok", "warn" or "danger"


class ControlHub:
    def __init__(self, title: str) -> None:
        self.title = title
        self._lock = threading.Lock()
        self._presses: queue.SimpleQueue[str] = queue.SimpleQueue()
        self._held: dict[str, float] = {}               # key -> last heartbeat
        self._state: tuple = ("starting", "", ())
        self._episodes: tuple = ((), ())
        self._row_buttons: tuple[Button, ...] = ()
        self._stats: tuple = ("", ())
        self._notes: Optional[dict[str, str]] = None   # {"run", "episode"} after enable_notes()
        self.state_version = 0
        self.episodes_version = 0
        self.stats_version = 0
        self.notes_version = 0                          # bumped by the app only, so typing is not re-rendered

    # ------------------------------------------------------------------------------- app side
    def set_state(self, state: str, hint: str, buttons: Sequence[Button]) -> None:
        new = (state, hint, tuple(buttons))
        with self._lock:
            if new != self._state:
                self._state = new
                self.state_version += 1

    def set_episodes(self, columns: Sequence[Column], rows: Sequence[dict]) -> None:
        """rows: newest first, {column field: value}; a row's "action" (a Button) is shown at its end."""
        new = (tuple(columns), tuple(rows))
        with self._lock:
            if new != self._episodes:
                self._episodes = new
                self._row_buttons = tuple(r["action"] for r in rows if r.get("action") is not None)
                self.episodes_version += 1

    def set_stats(self, title: str, items: Sequence[Stat]) -> None:
        """A titled grid of values (e.g. a learner's state); no items hides it."""
        new = (title, tuple(items))
        with self._lock:
            if new != self._stats:
                self._stats = new
                self.stats_version += 1

    def enable_notes(self) -> None:
        """Show a run note and an episode note (the running / stopped episode's) on the page."""
        with self._lock:
            if self._notes is None:
                self._notes = {"run": "", "episode": ""}
                self.notes_version += 1

    def run_note(self) -> str:
        with self._lock:
            return self._notes["run"] if self._notes else ""

    def take_episode_note(self) -> str:
        """The episode note; clears the page's field for the next episode."""
        with self._lock:
            if not self._notes or not self._notes["episode"]:
                return ""
            note, self._notes["episode"] = self._notes["episode"], ""
            self.notes_version += 1
            return note

    def poll(self) -> list[str]:
        keys = []
        while True:
            try:
                keys.append(self._presses.get_nowait())
            except queue.Empty:
                return keys

    def held(self) -> set[str]:
        now = time.monotonic()
        with self._lock:
            return {k for k, t in self._held.items() if now - t < HOLD_TIMEOUT_S}

    # ---------------------------------------------------------------------------- server side
    def _button(self, button_id: str) -> Optional[Button]:
        with self._lock:
            return next((b for b in (*self._state[2], *self._row_buttons) if b.id == button_id), None)

    def press(self, button_id: str) -> bool:
        b = self._button(button_id)
        if b is None:
            return False
        if b.hold:
            with self._lock:
                self._held[b.key] = time.monotonic()
        self._presses.put(b.key)
        return True

    def hold(self, button_id: str) -> bool:
        """Heartbeat of a held button; accepted while any shown button has its key (the state may have changed
        under the finger, e.g. idle -> homing)."""
        b = self._button(button_id)
        with self._lock:
            key = b.key if b is not None and b.hold else None
            if key is None:
                return False
            self._held[key] = time.monotonic()
        return True

    def release(self, button_id: str) -> None:
        b = self._button(button_id)
        if b is not None:
            with self._lock:
                self._held.pop(b.key, None)

    def set_note(self, name: str, text: str) -> bool:
        with self._lock:
            if self._notes is None or name not in self._notes:
                return False
            self._notes[name] = text
            return True

    def notes(self) -> tuple[int, Optional[dict[str, str]]]:
        with self._lock:
            return self.notes_version, None if self._notes is None else dict(self._notes)

    def state(self) -> tuple[int, str, str, tuple[Button, ...]]:
        with self._lock:
            return (self.state_version, *self._state)

    def episodes(self) -> tuple[int, tuple[Column, ...], tuple[dict, ...]]:
        with self._lock:
            return (self.episodes_version, *self._episodes)

    def stats(self) -> tuple[int, str, tuple[Stat, ...]]:
        with self._lock:
            return (self.stats_version, *self._stats)
