"""Open / stop the tactile sensors of a GUI configuration (shared by both GUIs).

A spec is anything with ``name`` and ``port`` (the GUIs' TactileConfig). Real sensors are
OpenTacSensor on that port, simulated ones SimTactileSensor; each is started and has
delivered its first frame when ``open_tactile`` returns.
"""

from __future__ import annotations

import logging
from typing import Any, Callable, Dict, Iterable, Optional

LOG = logging.getLogger(__name__)

FIRST_FRAME_S = 5.0


def tactile_key(name: str) -> str:
    """Observation / dataset key of a tactile sensor: tactile_left -> observation.tactile_left."""
    return f"observation.{name}" if name.startswith("tactile") else f"observation.tactile_{name}"


def stop_tactile(sensors: Dict[str, Any]) -> None:
    for sensor in sensors.values():
        try:
            sensor.stop()
        except Exception:
            LOG.exception("Failed to stop tactile sensor %s", getattr(sensor, "name", "?"))


def open_tactile(
    specs: Iterable[Any],
    manifest: Optional[str],
    sim: bool,
    log: Callable[[str], None] = LOG.info,
    first_frame_s: float = FIRST_FRAME_S,
) -> Dict[str, Any]:
    """name -> running TactileSensor; on any failure the ones already open are stopped."""
    sensors: Dict[str, Any] = {}
    try:
        for spec in specs:
            if sim:
                from .sim_tactile_sensor import SimTactileSensor

                sensor = SimTactileSensor(spec.name, seed=len(sensors))
            else:
                from .opentac_sensor import OpenTacSensor

                log(f"Opening tactile sensor '{spec.name}' ({spec.port})...")
                sensor = OpenTacSensor(spec.name, spec.port, manifest=(str(manifest).strip() or None) if manifest else None)
            sensor.start(wait_first_frame_s=first_frame_s)
            sensors[spec.name] = sensor
            log(f"Tactile '{spec.name}': {sensor.shape[0]}x{sensor.shape[1]} taxels.")
    except Exception:
        stop_tactile(sensors)
        raise
    return sensors
