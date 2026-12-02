"""Meta Quest 3 -> Panda (Cartesian impedance) + Franka Hand.

Same teleop as ``MQ3PandaControlPair`` (right grip held = arm follows the controller,
relative to where it was when the grip was pressed), but for the Franka Hand:

* The index trigger (0 released .. 1 pressed) becomes a binary closedness command
  with hysteresis: close above ``close_threshold``, open below ``open_threshold``.
  1 = closed, 0 = open, the same convention as Robotiq and the policy control pairs.
* A gripper command is published only when that binary command changes. Every
  Franka Hand width command is a full, slow hand motion, so streaming the analog
  trigger at the control rate would only queue motions on the robot side.
* The loop is paced to ``control_hz`` (the Robotiq VR pair spins without a sleep).

``gripper_command`` holds the binary command actually sent; the data collection GUI
records it as the leader's gripper state, so the recorded actions match what the
policy control pairs execute at evaluation time (threshold 0.5 on the same 0/1 scale).
"""

from __future__ import annotations

import time
import traceback
from typing import Optional, Sequence

import pyzlc

from ..franka_robot.franka_panda import FrankaPanda
from ..franka_robot.panda_arm import ControlMode
from ..vr.meta_quest3 import MQ3Controller
from .control_pair import ControlPair

CONTROL_HZ: float = 500.0
DEFAULT_POSITION = (0.0, 0.0, 0.0, -2.15, 0.0, 2.15, 0.0)
FRANKA_HAND_SPEED = 0.1  # m/s, Franka Hand finger speed
CLOSE_THRESHOLD = 0.6  # trigger value above which the hand closes
OPEN_THRESHOLD = 0.4  # trigger value below which the hand opens


class MQ3FrankaHandControlPair(ControlPair):
    def __init__(
        self,
        leader: MQ3Controller,
        follower: FrankaPanda,
        control_hz: float = CONTROL_HZ,
        home_position: Sequence[float] = DEFAULT_POSITION,
        gripper_speed: float = FRANKA_HAND_SPEED,
        close_threshold: float = CLOSE_THRESHOLD,
        open_threshold: float = OPEN_THRESHOLD,
    ) -> None:
        super().__init__()
        if not 0.0 <= open_threshold <= close_threshold <= 1.0:
            raise ValueError("need 0 <= open_threshold <= close_threshold <= 1")
        self.leader = leader
        self.follower = follower
        self.control_hz = float(control_hz)
        self.home_position = tuple(float(q) for q in home_position)
        self.gripper_speed = float(gripper_speed)
        self.close_threshold = float(close_threshold)
        self.open_threshold = float(open_threshold)
        self.gripper_command: float = 0.0  # binary closedness last sent (1 = closed)
        self._gripper_sent: Optional[float] = None
        self._t_next = 0.0

    # ----------------------------------------------------------------- gripper
    def _trigger_to_command(self, trigger: float) -> float:
        """Hysteresis on the analog trigger -> 0.0 (open) / 1.0 (closed)."""
        if trigger >= self.close_threshold:
            return 1.0
        if trigger <= self.open_threshold:
            return 0.0
        return self.gripper_command  # in the band: keep the current command

    def set_gripper(self, closedness: float, force: bool = False) -> None:
        """Send a binary closedness command if it differs from the last one sent."""
        cmd = 1.0 if closedness >= 0.5 else 0.0
        self.gripper_command = cmd
        if force or self._gripper_sent is None or cmd != self._gripper_sent:
            self.follower.panda_gripper.send_closedness(cmd, speed=self.gripper_speed)
            self._gripper_sent = cmd

    def assume_gripper(self, closedness: float) -> None:
        """Take the hand's actual state as the last command sent (nothing is sent)."""
        self.gripper_command = 1.0 if closedness >= 0.5 else 0.0
        self._gripper_sent = self.gripper_command

    def open_gripper(self) -> None:
        self.set_gripper(0.0, force=True)

    def close_gripper(self) -> None:
        self.set_gripper(1.0, force=True)

    # ------------------------------------------------------------- ControlPair
    def control_step(self) -> None:
        signal = self.leader.current_control_signal
        if signal is not None:
            self.follower.panda_arm.send_cartesian_pose_command(
                pos=signal["pos"], rot=signal["rot"]
            )
            self.set_gripper(self._trigger_to_command(float(signal["gripper_width"])))
        period = 1.0 / self.control_hz
        self._t_next = max(self._t_next + period, time.perf_counter() - period)
        delay = self._t_next - time.perf_counter()
        if delay > 0:
            time.sleep(delay)

    def control_reset(self) -> None:
        """Open the hand, go home, re-anchor the VR target at the new pose."""
        self.follower.panda_arm.set_franka_arm_control_mode(ControlMode.IDLE)
        self.open_gripper()
        self.follower.panda_arm.move_franka_arm_to_joint_position(self.home_position)
        self.leader.reset()

    def control_end(self) -> None:
        self.follower.panda_arm.set_franka_arm_control_mode(ControlMode.IDLE)
        self.open_gripper()

    def _control_task(self) -> None:
        try:
            self.follower.panda_arm.set_franka_arm_control_mode(ControlMode.CartesianImpedance)
            self._t_next = time.perf_counter()
            while self.is_running:
                self.control_step()
            self.control_end()
        except Exception as e:
            pyzlc.error(f"MQ3 Franka Hand control task encountered an error: {e}")
            traceback.print_exc()
            try:
                self.follower.panda_arm.set_franka_arm_control_mode(ControlMode.IDLE)
            except Exception:
                pass
