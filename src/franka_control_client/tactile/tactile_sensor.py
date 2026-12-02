"""Base class of the tactile sensors: a background reader that keeps the newest frame.

A tactile sensor here is a 2-D taxel array (rows x cols, float32, raw counts unless the
subclass says otherwise), read on its own thread so that a control or recording loop only
ever copies the latest frame (``get_image``) and never waits on the device.
"""

from __future__ import annotations

import abc
import logging
import threading
import time
from collections import deque
from typing import Deque, Optional, Tuple, TypedDict

import numpy as np

LOG = logging.getLogger(__name__)


class TactileFrame(TypedDict):
    image: np.ndarray  # [rows, cols] float32
    t: float  # device / host wall clock of the frame (time.time())
    t_recv: float  # time.perf_counter() when this process got it (same clock as the recorders)
    seq: int  # frames received since start()


class TactileSensor(abc.ABC):
    """Background reader of one tactile array.

    Subclasses implement ``_open``, ``_frames`` (a blocking iterator of (image, t)) and
    ``_close``. ``start()`` opens the device and starts the reader; on an error the reader
    closes the device and reopens it every ``retry_s`` until ``stop()``.
    """

    def __init__(self, name: str, shape: Tuple[int, int], retry_s: float = 1.0) -> None:
        self.name = name
        self.shape: Tuple[int, int] = (int(shape[0]), int(shape[1]))
        self.retry_s = float(retry_s)
        self._lock = threading.Lock()
        self._latest: Optional[TactileFrame] = None
        self._baseline: Optional[np.ndarray] = None
        self._seq = 0
        self._recv_times: Deque[float] = deque(maxlen=200)
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.last_error: Optional[str] = None

    # ------------------------------------------------------------- subclass API
    @abc.abstractmethod
    def _open(self) -> None:
        """Open the device (may block); raise on failure."""

    @abc.abstractmethod
    def _frames(self):
        """Yield (image [rows, cols], t) for every frame, blocking between frames."""

    @abc.abstractmethod
    def _close(self) -> None:
        """Close the device; must make a blocked ``_frames`` raise or return."""

    # ---------------------------------------------------------------- lifecycle
    def start(self, wait_first_frame_s: float = 0.0) -> None:
        """Start the reader. With ``wait_first_frame_s`` > 0, wait for a first frame
        (raises TimeoutError if none arrives)."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=f"tactile-{self.name}", daemon=True)
        self._thread.start()
        if wait_first_frame_s > 0 and not self.wait_for_frame(wait_first_frame_s):
            self.stop()  # do not leave a reader retrying in the background
            raise TimeoutError(
                f"tactile sensor '{self.name}': no frame in {wait_first_frame_s:g} s"
                + (f" ({self.last_error})" if self.last_error else "")
            )

    def stop(self, timeout: float = 3.0) -> None:
        self._stop.set()
        try:
            self._close()  # unblocks a reader waiting on the device
        except Exception:
            LOG.debug("closing %s", self.name, exc_info=True)
        if self._thread is not None:
            self._thread.join(timeout)
            if self._thread.is_alive():
                LOG.warning("tactile sensor '%s': reader did not stop in %.1f s", self.name, timeout)
            self._thread = None

    close = stop

    def __enter__(self) -> "TactileSensor":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()

    @property
    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def wait_for_frame(self, timeout: float) -> bool:
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            if self._latest is not None:
                return True
            time.sleep(0.01)
        return self._latest is not None

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._open()
                self.last_error = None
                for image, t in self._frames():
                    if self._stop.is_set():
                        break
                    self._store(image, t)
            except Exception as exc:  # device unplugged, port busy, malformed stream, ...
                if self._stop.is_set():
                    break
                self.last_error = f"{type(exc).__name__}: {exc}"
                LOG.warning("tactile sensor '%s': %s; retrying in %.1f s", self.name, self.last_error, self.retry_s)
            try:
                self._close()
            except Exception:
                LOG.debug("closing %s", self.name, exc_info=True)
            if not self._stop.is_set():
                self._stop.wait(self.retry_s)

    def _store(self, image: np.ndarray, t: float) -> None:
        img = np.asarray(image, dtype=np.float32)
        if img.shape != self.shape:
            raise ValueError(f"tactile sensor '{self.name}': frame shape {img.shape}, expected {self.shape}")
        now = time.perf_counter()
        with self._lock:
            self._seq += 1
            self._latest = TactileFrame(image=img, t=float(t), t_recv=now, seq=self._seq)
            self._recv_times.append(now)

    # ------------------------------------------------------------------ reading
    def get_frame(self) -> Optional[TactileFrame]:
        """The newest frame (image copied), or None before the first one."""
        with self._lock:
            f = self._latest
            if f is None:
                return None
            return TactileFrame(image=f["image"].copy(), t=f["t"], t_recv=f["t_recv"], seq=f["seq"])

    def get_image(self, subtract_baseline: bool = False) -> np.ndarray:
        """The newest image [rows, cols] float32 (a copy). Raises before the first frame.

        Raw counts by default; ``subtract_baseline`` removes the ``tare()`` baseline."""
        frame = self.get_frame()
        if frame is None:
            raise ValueError(f"No tactile data received from '{self.name}'."
                             + (f" ({self.last_error})" if self.last_error else ""))
        img = frame["image"]
        if subtract_baseline and self._baseline is not None:
            img = img - self._baseline
        return img

    @property
    def rate_hz(self) -> float:
        """Frame rate over the last ~200 frames (0 before two frames)."""
        with self._lock:
            times = list(self._recv_times)
        if len(times) < 2 or times[-1] <= times[0]:
            return 0.0
        return (len(times) - 1) / (times[-1] - times[0])

    @property
    def age_s(self) -> Optional[float]:
        """Seconds since the newest frame arrived (None before the first)."""
        f = self._latest
        return None if f is None else time.perf_counter() - f["t_recv"]

    # ------------------------------------------------------------------ baseline
    def tare(self, duration_s: float = 1.0) -> np.ndarray:
        """Average the frames of ``duration_s`` (nothing may touch the skin) as the baseline
        that ``get_image(subtract_baseline=True)`` removes. Raw frames are unchanged."""
        frames = []
        last_seq = -1
        deadline = time.perf_counter() + duration_s
        while time.perf_counter() < deadline:
            f = self.get_frame()
            if f is not None and f["seq"] != last_seq:
                frames.append(f["image"])
                last_seq = f["seq"]
            time.sleep(0.002)
        if not frames:
            raise ValueError(f"tactile sensor '{self.name}': no frame to tare with")
        self._baseline = np.mean(frames, axis=0).astype(np.float32)
        return self._baseline.copy()

    @property
    def baseline(self) -> Optional[np.ndarray]:
        return None if self._baseline is None else self._baseline.copy()

    # ------------------------------------------------------------------ display
    @staticmethod
    def colorize(image: np.ndarray, vmax: float = 4095.0, scale: int = 16) -> np.ndarray:
        """Heatmap (BGR uint8, each taxel ``scale`` x ``scale`` pixels) for previews."""
        import cv2

        norm = np.clip(np.nan_to_num(image, nan=0.0) / float(vmax), 0.0, 1.0)
        img = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_INFERNO)
        return cv2.resize(img, (image.shape[1] * scale, image.shape[0] * scale), interpolation=cv2.INTER_NEAREST)
