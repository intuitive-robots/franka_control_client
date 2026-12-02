"""GUI-set gripper speed / force for every gripper command.

The control pairs (VR, GELLO, keyboard, policy, ...) each pass their own speed / force
constants. ``install_gripper_override`` wraps the command method of one gripper
instance so every command uses the values in a shared ``GripperSettings`` instead;
changing that object takes effect on the next command (live, no reconnect).
While ``hold`` is set, commands are dropped (the gripper stays as it is).

Robotiq: ``speed`` / ``force`` are the 0..1 values of ``send_grasp_command`` (the gripper
server scales them to the 0..255 registers). Franka Hand: ``hand_speed`` m/s of
``send_gripper_command`` (a move; the hand takes no force there).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

DEFAULT_SPEED = 0.7
DEFAULT_FORCE = 0.3
DEFAULT_HAND_SPEED = 0.1  # m/s
HAND_SPEED_MAX = 0.2  # m/s


@dataclass
class GripperSettings:
    speed: float = DEFAULT_SPEED  # Robotiq, 0..1
    force: float = DEFAULT_FORCE  # Robotiq, 0..1
    hand_speed: float = DEFAULT_HAND_SPEED  # Franka Hand, m/s
    hold: bool = False  # True: drop every command, the gripper keeps its state (e.g. during a reset)

    def update_from(self, cfg: Any) -> None:
        self.speed = float(cfg.gripper_speed)
        self.force = float(cfg.gripper_force)
        self.hand_speed = float(cfg.hand_speed)

    @classmethod
    def from_config(cls, cfg: Any) -> "GripperSettings":
        s = cls()
        s.update_from(cfg)
        return s


def validate_gripper_settings(speed: float, force: float, hand_speed: float) -> None:
    if not 0.0 <= float(speed) <= 1.0:
        raise ValueError("gripper_speed must be within [0, 1]")
    if not 0.0 <= float(force) <= 1.0:
        raise ValueError("gripper_force must be within [0, 1]")
    if not 0.0 < float(hand_speed) <= HAND_SPEED_MAX:
        raise ValueError(f"hand_speed must be within (0, {HAND_SPEED_MAX}] m/s")


def install_gripper_override(gripper: Any, settings: GripperSettings) -> None:
    """Make every command of this gripper instance use ``settings`` (idempotent)."""
    if getattr(gripper, "_gripper_override", None) is not None:
        gripper._gripper_override = settings
        return
    gripper._gripper_override = settings
    if hasattr(gripper, "send_grasp_command"):  # Robotiq; open() / close() go through it
        grasp = gripper.send_grasp_command

        def send_grasp(position, speed=None, force=None, blocking=False):
            s = gripper._gripper_override
            if s.hold:
                return
            grasp(position=position, speed=s.speed, force=s.force, blocking=blocking)

        gripper.send_grasp_command = send_grasp
    elif hasattr(gripper, "send_gripper_command"):  # Franka Hand; send_closedness / open / close too
        move = gripper.send_gripper_command

        def send_move(width, speed=None):
            if gripper._gripper_override.hold:
                return
            move(width=width, speed=gripper._gripper_override.hand_speed)

        gripper.send_gripper_command = send_move
