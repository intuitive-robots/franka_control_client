"""Session configuration for the inference GUI (robot PC side)."""

from __future__ import annotations

import dataclasses
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

from ..gripper_override import validate_gripper_settings

CONTROL_PAIRS = ("joint", "cartesian")
GRIPPER_TYPES = ("robotiq", "panda")
INFERENCE_MODES = ("sync", "async")
FIRST_STEP_JUMP_MODES = ("stop", "limit")

# Panda joint limits (rad) and the default home pose (same as the control pairs' DEFAULT_POSITION).
JOINT_LOWER = (-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973)
JOINT_UPPER = (2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973)
DEFAULT_HOME_Q = (0.0, 0.0, 0.0, -2.15, 0.0, 2.15, 0.0)
# A home pose must stay this far (rad) inside the joint limits.
HOME_LIMIT_MARGIN = 0.02

# Fields that may only change while no robot/policy connection exists, because
# they decide which devices / sockets / control pair get built.
CONNECTION_FIELDS = {
    "sim",
    "node_name",
    "node_ip",
    "group_name",
    "group_port",
    "robot_name",
    "robot_node_name",
    "gripper_type",
    "cameras",
    "tactile",
    "tactile_manifest",
}


@dataclass
class CameraConfig:
    # pyzlc camera device / topic name (e.g. "zed_right").
    name: str
    # Observation key sent to the policy. Empty -> "observation.images.<name>".
    obs_key: str = ""
    # False: only shown on the dashboard / recorded, never sent to the policy.
    send_to_policy: bool = True
    # The publisher sends BGR in rgb_data (OAK / camera_depthai): swap to RGB on read.
    bgr: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.bgr, bool):
            self.bgr = str(self.bgr).lower() in ("1", "true", "yes", "on")

    @property
    def policy_key(self) -> str:
        return self.obs_key or f"observation.images.{self.name}"


@dataclass
class TactileConfig:
    # Data / observation name, e.g. "tactile_left" (as in the data collection GUI).
    name: str
    # Serial port, preferably /dev/serial/by-id/... (ignored in simulation).
    port: str = ""
    # Observation key sent to the policy. Empty -> "observation.<name>" (the training key).
    obs_key: str = ""
    # False: only shown on the dashboard / recorded, never sent to the policy.
    send_to_policy: bool = True

    def __post_init__(self) -> None:
        self.name, self.port, self.obs_key = str(self.name).strip(), str(self.port).strip(), str(self.obs_key).strip()
        if not isinstance(self.send_to_policy, bool):
            self.send_to_policy = str(self.send_to_policy).lower() in ("1", "true", "yes", "on")

    @property
    def policy_key(self) -> str:
        from ..tactile.rig import tactile_key

        return self.obs_key or tactile_key(self.name)


@dataclass
class SessionConfig:
    # ---- hardware / network (robot PC) ------------------------------------
    sim: bool = False  # simulated arm/gripper/cameras, no pyzlc network needed
    node_name: str = "inference_gui"
    node_ip: str = "192.168.1.1"
    group_name: str = "DroidGroup"
    group_port: int = 7730
    robot_name: str = "FrankaPanda"  # topic / service prefix: <robot_name>/franka_arm_state
    robot_node_name: str = ""  # pyzlc node of the franka proxy; empty -> robot_name
    gripper_type: str = "robotiq"
    # every gripper command (policy, Home, manual) uses these; live-updated while connected
    gripper_speed: float = 0.7  # Robotiq, 0..1
    gripper_force: float = 0.3  # Robotiq, 0..1
    hand_speed: float = 0.1  # Franka Hand, m/s
    cameras: List[CameraConfig] = field(default_factory=list)
    # OpenTac tactile fingers: raw counts [rows, cols] float32 in every observation
    tactile: List[TactileConfig] = field(default_factory=list)
    tactile_manifest: str = ""  # manifest.json / design .zip; empty -> the board's cached manifest

    # ---- control pair ------------------------------------------------------
    control_pair: str = "joint"  # "joint" | "cartesian"
    control_hz: float = 15.0
    # Joint pose q0..q6 (rad) that "Home" moves to (the gripper is opened as well).
    home_q: List[float] = field(default_factory=lambda: list(DEFAULT_HOME_Q))

    # ---- policy server -----------------------------------------------------
    policy_host: str = "127.0.0.1"
    policy_port: int = 8767
    # Seconds to wait for one server reply; 0 waits forever (first call warms up).
    request_timeout_s: float = 0.0
    # Rate of the rows in an action chunk. The server's health() overrides it.
    policy_fps: float = 15.0
    # Rows executed per chunk; 0 -> use the server's exec_steps (or the full chunk).
    exec_steps: int = 0
    # sync : observe -> infer -> play exec_steps rows -> observe ...
    # async: request the next chunk while the current one is still playing and
    #        drop the rows that are already stale when it arrives.
    inference_mode: str = "sync"
    # Env frequency (Hz): during a rollout, stream every env frame to the policy
    # server at this rate ("observe" requests, for memory/history models trained
    # on every frame), independent of the action requests. 0 = off: the policy
    # only sees the observation sent with each action request.
    env_hz: float = 0.0
    # Extra proprioception added to every observation (always sent: observation.state,
    # task and the cameras marked "send to policy"). Servers that do not read a key ignore it.
    send_joint_velocities: bool = True  # observation.joint_velocities [7] rad/s (measured dq)
    send_ee_pose: bool = True  # observation.ee_pose [7] base frame: x, y, z, qw, qx, qy, qz
    task: str = ""

    # ---- safety ------------------------------------------------------------
    # Refuse (and stop on) a chunk whose first row jumps further than this from
    # the measured state: rad on any joint / metres of EE translation.
    max_first_step_jump_joint: float = 0.35
    max_first_step_jump_cartesian: float = 0.10
    # What to do with such a chunk: "stop" ends the rollout (above); "limit" keeps
    # going but speed-limits every chunk from the measured state, so the arm creeps
    # toward far targets instead of jumping (applies to all chunks in this mode).
    first_step_jump_mode: str = "stop"
    max_joint_speed: float = 1.0  # rad/s per joint, "limit" mode (demos: p99.9 ~1.1-1.3)
    max_ee_speed: float = 0.15  # m/s EE translation, "limit" mode (orientation unchanged)
    # Streaming (query_every_step) policies hold each target as the controller
    # setpoint and ramp it from the previous setpoint, like a teleop target. The
    # setpoint may lead the measured state by at most this much (m of EE
    # translation / rad on any joint); a farther target is pulled back.
    max_stream_lead_cartesian: float = 0.05
    max_stream_lead_joint: float = 0.3
    clip_joint_limits: bool = True
    max_episode_s: float = 120.0  # 0 disables the auto-stop

    # ---- evaluation / recording -------------------------------------------
    batch_name: str = "eval"
    batch_description: str = ""
    save_root: str = "eval_rollouts"
    state_record_hz: float = 50.0
    record_images: bool = True  # the frames sent to the policy, as mp4 per camera

    # ---- LeRobot dataset (one episode per rollout, in <rollout>/lerobot/) ---
    save_lerobot: bool = False
    dataset_fps: float = 0.0  # 0 -> the policy's chunk rate
    dataset_image_width: int = 0  # 0 -> camera resolution
    dataset_image_height: int = 0
    dataset_force_torque: bool = True  # observation.force_torque (14)
    dataset_tactile: bool = True  # observation.<tactile> [rows, cols] raw counts, under the policy key
    dataset_use_videos: bool = True  # False stores PNG frames
    robot_type: str = "franka_panda"

    # ------------------------------------------------------------------------
    def validate(self) -> None:
        if self.control_pair not in CONTROL_PAIRS:
            raise ValueError(f"control_pair must be one of {CONTROL_PAIRS}")
        if self.gripper_type not in GRIPPER_TYPES:
            raise ValueError(f"gripper_type must be one of {GRIPPER_TYPES}")
        validate_gripper_settings(self.gripper_speed, self.gripper_force, self.hand_speed)
        if self.inference_mode not in INFERENCE_MODES:
            raise ValueError(f"inference_mode must be one of {INFERENCE_MODES}")
        if not 1.0 <= float(self.control_hz) <= 1000.0:
            raise ValueError("control_hz must be within [1, 1000]")
        if not 0.5 <= float(self.policy_fps) <= 200.0:
            raise ValueError("policy_fps must be within [0.5, 200]")
        if not 1.0 <= float(self.state_record_hz) <= 500.0:
            raise ValueError("state_record_hz must be within [1, 500]")
        if self.first_step_jump_mode not in FIRST_STEP_JUMP_MODES:
            raise ValueError(f"first_step_jump_mode must be one of {FIRST_STEP_JUMP_MODES}")
        if float(self.max_joint_speed) <= 0.0 or float(self.max_ee_speed) <= 0.0:
            raise ValueError("max_joint_speed and max_ee_speed must be > 0")
        if float(self.max_stream_lead_cartesian) <= 0.0 or float(self.max_stream_lead_joint) <= 0.0:
            raise ValueError("max_stream_lead_cartesian and max_stream_lead_joint must be > 0")
        if not 0.0 <= float(self.env_hz) <= 100.0:
            raise ValueError("env_hz must be within [0, 100] (0 = off)")
        if int(self.exec_steps) < 0:
            raise ValueError("exec_steps must be >= 0")
        if not 0.0 <= float(self.dataset_fps) <= 100.0:
            raise ValueError("dataset_fps must be within [0, 100] (0 = policy rate)")
        if (int(self.dataset_image_width) > 0) != (int(self.dataset_image_height) > 0):
            raise ValueError("set both dataset image width and height, or neither")
        if not self.batch_name.strip():
            raise ValueError("batch_name must not be empty")
        if any(c in self.batch_name for c in '/\\:*?"<>|'):
            raise ValueError("batch_name must be a valid folder name")
        if len(self.home_q) != 7:
            raise ValueError(f"home_q needs 7 joint values, got {len(self.home_q)}")
        for i, (q, lo, hi) in enumerate(zip(self.home_q, JOINT_LOWER, JOINT_UPPER)):
            if not (math.isfinite(q) and lo + HOME_LIMIT_MARGIN <= q <= hi - HOME_LIMIT_MARGIN):
                raise ValueError(
                    f"home_q[{i}] = {q} is outside the joint limits "
                    f"[{lo + HOME_LIMIT_MARGIN:.4f}, {hi - HOME_LIMIT_MARGIN:.4f}]"
                )
        names = [c.name for c in self.cameras]
        if len(names) != len(set(names)):
            raise ValueError("camera names must be unique")
        tac = [t.name for t in self.tactile]
        if len(tac) != len(set(tac)) or any(not n.isidentifier() for n in tac):
            raise ValueError("tactile names must be unique identifiers (letters, digits, _), e.g. tactile_left")
        if not self.sim and any(not t.port for t in self.tactile):
            raise ValueError("every tactile sensor needs a serial port")
        keys = [c.policy_key for c in self.cameras] + [t.policy_key for t in self.tactile]
        if len(keys) != len(set(keys)):
            raise ValueError("camera / tactile observation keys must be unique")

    @property
    def dataset_image_size(self) -> Optional[tuple]:
        if int(self.dataset_image_width) > 0 and int(self.dataset_image_height) > 0:
            return (int(self.dataset_image_width), int(self.dataset_image_height))
        return None

    @property
    def timeout(self) -> Optional[float]:
        return None if float(self.request_timeout_s) <= 0 else float(self.request_timeout_s)

    def to_dict(self) -> Dict[str, Any]:
        return dataclasses.asdict(self)

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "SessionConfig":
        known = {f.name: f for f in dataclasses.fields(cls)}
        kwargs: Dict[str, Any] = {}
        for key, value in data.items():
            if key not in known:
                continue  # ignore unknown keys (older/newer config files)
            if key == "cameras":
                value = [c if isinstance(c, CameraConfig) else CameraConfig(**c) for c in value]
            elif key == "tactile":
                value = [t if isinstance(t, TactileConfig) else TactileConfig(
                    **{k: v for k, v in t.items() if k in ("name", "port", "obs_key", "send_to_policy")})
                    for t in value]
            kwargs[key] = value
        cfg = cls(**kwargs)
        cfg._coerce_types()
        cfg.validate()
        return cfg

    def merged(self, update: Dict[str, Any]) -> "SessionConfig":
        data = self.to_dict()
        data.update(update)
        return SessionConfig.from_dict(data)

    def _coerce_types(self) -> None:
        # Values coming from HTML forms may be strings.
        for f in dataclasses.fields(self):
            value = getattr(self, f.name)
            if f.type in ("float",) and not isinstance(value, float):
                setattr(self, f.name, float(value))
            elif f.type in ("int",) and not isinstance(value, int):
                setattr(self, f.name, int(float(value)))
            elif f.type in ("bool",) and not isinstance(value, bool):
                setattr(self, f.name, str(value).lower() in ("1", "true", "yes", "on"))
        home = self.home_q
        if isinstance(home, str):  # "0, 0, 0, -2.15, 0, 2.15, 0"
            home = [v for v in home.replace(",", " ").split() if v]
        self.home_q = [float(v) for v in home]

    @classmethod
    def load(cls, path: str | Path) -> "SessionConfig":
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    def save(self, path: str | Path) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2)
