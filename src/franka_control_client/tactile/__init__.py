"""Tactile sensors.

    TactileSensor       base class: background reader, newest frame, rate, tare, heatmap
    OpenTacSensor       an OpenTac readout board on USB (opentac_sensor.py, needs opentac)
    SimTactileSensor    simulated array, no hardware

OpenTacSensor is imported lazily so that ``import franka_control_client.tactile`` works
without the opentac package.
"""

from .sim_tactile_sensor import SimTactileSensor
from .tactile_sensor import TactileFrame, TactileSensor

__all__ = ["OpenTacSensor", "SimTactileSensor", "TactileFrame", "TactileSensor"]


def __getattr__(name):
    if name == "OpenTacSensor":
        from .opentac_sensor import OpenTacSensor

        return OpenTacSensor
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
