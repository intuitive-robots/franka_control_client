"""OpenTac tactile finger (e.g. the UMI finger, 29 x 6 taxels) read over USB.

    from franka_control_client.tactile.opentac_sensor import OpenTacSensor

    left = OpenTacSensor("tactile_left", "/dev/serial/by-id/usb-...-if00",
                         manifest="StudydriveDownload-phawdk-chrome-2.0.4.zip")
    left.start(wait_first_frame_s=3.0)
    img = left.get_image()          # [29, 6] float32, raw counts 0..~4095 (normal pressure)
    left.stop()

One-time setup per board (the board then remembers its skin, and this computer caches the
manifest under ~/.opentac/manifests/):

    opentac setup <design .zip> --port /dev/serial/by-id/...
    opentac view --port /dev/serial/by-id/...      # check it, then close it: one program per port

Use the stable ``/dev/serial/by-id/...`` paths (not /dev/ttyACM*), and be in the ``dialout``
group. The values are stored raw (counts); zeroing, filtering, shear and total force can be
computed later (``tare()`` keeps a baseline without touching the raw frames).

Needs the ``opentac`` package (``pip install -e ../opentac --no-deps`` plus ``pyserial``,
or ``PYTHONPATH=../opentac``); it is imported only when a sensor is created.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Dict, Optional, Union

import numpy as np

from .tactile_sensor import TactileSensor

LOG = logging.getLogger(__name__)


def _opentac():
    try:
        import opentac  # noqa: F401
        import opentac.device  # noqa: F401
    except ImportError as exc:
        raise ImportError(
            "OpenTacSensor needs the opentac package: pip install -e ../opentac --no-deps && pip install pyserial"
        ) from exc
    return opentac


def load_manifest(source: Union[str, Path]):
    """A manifest.json, or a design .zip that contains one."""
    return _opentac().load_manifest(str(Path(source).expanduser()))


def manifest_shape(manifest) -> tuple:
    rows, cols = manifest.grid_index()
    return int(rows.max()) + 1, int(cols.max()) + 1


class OpenTacSensor(TactileSensor):
    """One OpenTac readout board on its own USB port.

    Args:
        name: sensor name, used as the data key (e.g. ``tactile_left``).
        port: serial port, preferably ``/dev/serial/by-id/...``; None = the only board on USB.
        manifest: manifest.json or design .zip used to lay the taxels out. None = the copy
            this computer cached for the skin the board holds (``opentac setup`` made it).
        setup_if_missing: if the board holds no skin, store ``manifest`` on it (``setup``).
        nan_value: value of taxels that were not read (NaN in the frame).
        sensor_kwargs: passed to ``opentac.Sensor`` (mux_settle_us, imu, settings, ...).
    """

    def __init__(
        self,
        name: str,
        port: Optional[str] = None,
        manifest: Union[str, Path, None] = None,
        setup_if_missing: bool = False,
        nan_value: float = 0.0,
        retry_s: float = 1.0,
        sensor_kwargs: Optional[Dict[str, Any]] = None,
    ) -> None:
        self.port = None if port is None else str(port)
        self.setup_if_missing = bool(setup_if_missing)
        self.nan_value = float(nan_value)
        self.sensor_kwargs = dict(sensor_kwargs or {})
        self._manifest_source = None if manifest is None else Path(manifest).expanduser()
        self._dev = None
        self.manifest = load_manifest(self._manifest_source) if self._manifest_source else None
        if self.manifest is None:
            self._open()  # the board's cached manifest gives the shape
        super().__init__(name, manifest_shape(self.manifest), retry_s=retry_s)

    # ------------------------------------------------------------------ device
    def _open(self) -> None:
        if self._dev is not None:
            return
        opentac = _opentac()
        dev = opentac.Sensor(self.port, **self.sensor_kwargs)
        try:
            if dev.stored is None:
                if not (self.setup_if_missing and self._manifest_source is not None):
                    raise RuntimeError(
                        f"board on {self.port or 'USB'} holds no skin: run "
                        f"`opentac setup <design .zip> --port {self.port or '<port>'}` once"
                    )
                LOG.info("Storing skin %s on %s", self._manifest_source, self.port)
                dev.setup(str(self._manifest_source))
            if self.manifest is None:
                if dev.manifest is None:
                    raise RuntimeError(
                        f"no cached manifest for the skin on {self.port or 'USB'} "
                        f"(config id {dev.stored['config_id']:08X}): pass manifest=<design .zip>"
                    )
                self.manifest = dev.manifest
            elif dev.manifest is not None and dev.manifest.config_id != self.manifest.config_id:
                LOG.warning(
                    "%s: the board holds skin %08X but manifest %s is %08X; decoding with the given manifest",
                    self.port, dev.manifest.config_id, self._manifest_source, self.manifest.config_id,
                )
        except Exception:
            dev.close()
            raise
        self._dev = dev

    def _frames(self):
        dev, manifest = self._dev, self.manifest
        if dev is None:
            raise RuntimeError("device not open")
        for frame in dev.frames():
            img = frame.image(manifest)
            if self.nan_value is not None:
                img = np.nan_to_num(img, nan=self.nan_value)
            yield img, frame.t

    def _close(self) -> None:
        dev, self._dev = self._dev, None
        if dev is not None:
            dev.close()

    @property
    def rebooted(self) -> bool:
        """The board reset since it was opened (its session settings were lost)."""
        dev = self._dev
        return bool(dev is not None and getattr(dev, "rebooted", False))

    def __repr__(self) -> str:
        return f"OpenTacSensor({self.name!r}, port={self.port!r}, shape={self.shape})"
