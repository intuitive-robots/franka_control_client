from __future__ import annotations

from typing import TypedDict, Optional
import pyzlc

from ..core.remote_device import RemoteDevice
from ..core.latest_msg_subscriber import LatestMsgSubscriber

# Franka Hand stroke (m) used until the first state message reports max_width.
DEFAULT_MAX_WIDTH = 0.08


class GripperStateMsg(TypedDict, total=True):
    width: float
    max_width: float
    is_grasped: bool
    temperature: int
    time: int


class GraspCommand(TypedDict, total=True):
    width: float
    speed: float


class RemotePandaGripper(RemoteDevice):
    """Remote client for the Franka Hand.

    Besides the raw width interface (``send_gripper_command``), it offers the
    same convention as the Robotiq gripper: closedness 0 = open, 1 = closed
    (``send_closedness`` / ``closedness`` / ``open`` / ``close``).
    """

    def __init__(self, device_name: str) -> None:
        super().__init__(device_name)
        self.command_publisher = pyzlc.Publisher(
            f"{self._name}/franka_gripper_command",
        )
        self.state_subscriber = LatestMsgSubscriber(
            f"{self._name}/franka_gripper_state"
        )
        self._commanded_closedness: Optional[float] = None

    @property
    def current_state(self) -> Optional[GripperStateMsg]:
        """Return the latest gripper state."""
        msg = self.state_subscriber.last_message
        if msg is None:
            return None
        return GripperStateMsg(
            width=msg["width"],
            max_width=msg["max_width"],
            is_grasped=msg["is_grasped"],
            temperature=msg["temperature"],
            time=msg["time"],
        )

    # ------------------------------------------------------------ closedness
    @property
    def max_width(self) -> float:
        """Max opening (m) reported by the hand, DEFAULT_MAX_WIDTH before the first state."""
        state = self.current_state
        if isinstance(state, dict):
            max_width = float(state.get("max_width", 0.0) or 0.0)
            if max_width > 0.0:
                return max_width
        return DEFAULT_MAX_WIDTH

    @property
    def closedness(self) -> Optional[float]:
        """Measured closedness: 0 = open, 1 = closed (1 - width / max_width)."""
        state = self.current_state
        if not isinstance(state, dict):
            return None
        return width_to_closedness(float(state["width"]), self.max_width)

    @property
    def commanded_closedness(self) -> Optional[float]:
        """Last closedness sent with ``send_closedness`` / ``open`` / ``close``."""
        return getattr(self, "_commanded_closedness", None)

    def send_closedness(self, closedness: float, speed: float = 0.1) -> None:
        """Robotiq-style command: 0 = open, 1 = closed."""
        c = min(max(float(closedness), 0.0), 1.0)
        self._commanded_closedness = c
        self.send_gripper_command(width=(1.0 - c) * self.max_width, speed=speed)

    def open(self, speed: float = 0.1) -> None:
        """Open the gripper (closedness 0)."""
        self.send_closedness(0.0, speed=speed)

    def close(self, speed: float = 0.1) -> None:
        """Close the gripper (closedness 1)."""
        self.send_closedness(1.0, speed=speed)

    # ------------------------------------------------------------------ raw
    def send_gripper_command(self, width: float, speed: float = 0.01) -> None:
        """Send a raw width command (m)."""
        self.command_publisher.publish(GraspCommand(width=width, speed=speed))


def width_to_closedness(width: float, max_width: float) -> float:
    """Franka Hand width (m) -> closedness in [0, 1] (0 = open, 1 = closed)."""
    if max_width <= 0.0:
        max_width = DEFAULT_MAX_WIDTH
    return min(max(1.0 - width / max_width, 0.0), 1.0)
