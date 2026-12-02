"""Franka Hand support: closedness convention (1 = closed, 0 = open, like Robotiq),
the VR control pair, the policy control pair and the data collection GUI in simulation."""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import pytest

from franka_control_client.franka_robot.panda_gripper import width_to_closedness
from franka_control_client.inference_gui.hardware import HOME_Q, SimPandaArm, SimPandaGripper


class CountingHand(SimPandaGripper):
    def __init__(self) -> None:
        super().__init__()
        self.sent = []

    def send_gripper_command(self, width: float, speed: float = 0.01) -> None:
        self.sent.append(float(width))
        super().send_gripper_command(width, speed)


def test_closedness_convention():
    assert width_to_closedness(0.08, 0.08) == 0.0
    assert width_to_closedness(0.0, 0.08) == 1.0
    assert width_to_closedness(0.04, 0.08) == pytest.approx(0.5)
    hand = CountingHand()
    try:
        hand.close()
        hand.open()
        hand.send_closedness(0.25)
        assert hand.sent == pytest.approx([0.0, 0.08, 0.06])
        assert hand.commanded_closedness == 0.25
        assert hand.closedness == pytest.approx(0.0)  # still fully open (sim moves slowly)
    finally:
        hand.loop.stop()


class FakeMQ3:
    def __init__(self) -> None:
        self.trigger = 0.0
        self.resets = 0

    def reset(self) -> None:
        self.resets += 1

    @property
    def current_control_signal(self):
        return {"pos": [0.4, 0.0, 0.4], "rot": [1.0, 0.0, 0.0, 0.0], "gripper_width": self.trigger}


def test_mq3_franka_hand_pair_hysteresis_and_send_on_change():
    from franka_control_client.control_pair.mq3_franka_hand_control_pair import MQ3FrankaHandControlPair
    from franka_control_client.data_collection_gui.hardware import _SimFrankaPanda

    arm, hand = SimPandaArm(), CountingHand()
    try:
        leader = FakeMQ3()
        pair = MQ3FrankaHandControlPair(leader, _SimFrankaPanda(arm, hand), control_hz=1000)
        for trigger, expected in [(0.0, 0.0), (0.5, 0.0), (0.7, 1.0), (0.5, 1.0), (0.9, 1.0), (0.3, 0.0)]:
            leader.trigger = trigger
            pair.control_step()
            pair.control_step()
            assert pair.gripper_command == expected, trigger
        # open, close, open: one width command per change only
        assert hand.sent == pytest.approx([0.08, 0.0, 0.08])
        pair.control_reset()
        assert leader.resets == 1 and hand.sent[-1] == pytest.approx(0.08)
    finally:
        arm.loop.stop()
        hand.loop.stop()


@pytest.mark.parametrize("pair_name", ["joint", "cartesian"])
def test_policy_pair_franka_hand_one_is_closed(pair_name):
    if pair_name == "joint":
        from franka_control_client.control_pair.policy_panda_control_pair import PolicyPandaControlPair as Pair
    else:
        from franka_control_client.control_pair.cartesian_policy_panda_control_pair import (
            CartesianPolicyPandaControlPair as Pair,
        )
    arm, hand = SimPandaArm(), CountingHand()
    try:
        pair = Pair(arm, hand, 100.0)
        pair.reset_action()
        state = arm.current_state
        head = list(state["q"]) if pair_name == "joint" else list(state["EE_pos"]) + list(state["EE_quat"])
        for g in (1.0, 1.0, 0.0, 0.0):
            pair.update_action(np.asarray(head + [g]))
            pair.control_step()
        assert hand.sent == pytest.approx([0.0, 0.08])  # 1 -> closed (width 0), 0 -> open, on change only
        pair.go_home()
        assert hand.sent[-1] == pytest.approx(0.08)  # home opens the hand
    finally:
        arm.loop.stop()
        hand.loop.stop()


def test_collection_config_franka_hand_modes():
    from franka_control_client.data_collection_gui.config import CollectionConfig

    assert CollectionConfig.from_dict({"mode": "vr", "gripper_type": "panda"}).gripper_type == "panda"
    CollectionConfig.from_dict({"mode": "keyboard", "gripper_type": "panda"})
    for mode in ("gello", "kinesthetic", "teach_replay"):
        with pytest.raises(ValueError):
            CollectionConfig.from_dict({"mode": mode, "gripper_type": "panda"})


def test_sim_vr_franka_hand_session_records(tmp_path):
    pytest.importorskip("torch")
    pytest.importorskip("cv2")
    from franka_control_client.data_collection_gui.config import CollectionConfig
    from franka_control_client.data_collection_gui.irl_format import load_tensor
    from franka_control_client.data_collection_gui.session import CollectionSession, State

    cfg = CollectionConfig.from_dict(dict(
        sim=True, mode="vr", gripper_type="panda", data_dir=str(tmp_path), task="t", record_hz=50,
        cameras=[{"name": "cam", "hz": 10}], save_irl=True, save_lerobot=False,
    ))
    s = CollectionSession(cfg)

    def wait(cond, timeout=20):
        t0 = time.time()
        while not cond():
            assert time.time() - t0 < timeout, s.state
            time.sleep(0.02)

    try:
        s.connect()
        wait(lambda: s.state == State.IDLE)
        assert type(s.rig.pair).__name__ == "MQ3FrankaHandControlPair"
        s.reset()
        wait(lambda: s.state == State.IDLE)
        s.start()
        time.sleep(1.5)
        snap = s.robot_snapshot()
        assert "error" not in snap and 0.0 <= snap["gripper"] <= 1.0
        s.finish(save=True, reason="test")
        wait(lambda: s.state == State.IDLE)
        eps = s.episodes()["episodes"]
        assert len(eps) == 1 and eps[0]["ok"] and eps[0]["leader"] == "MQ3"
        ep = Path(eps[0]["path"])
        follower = load_tensor(ep / "FrankaPanda" / "gripper_state.pt").reshape(-1)
        width = load_tensor(ep / "FrankaPanda" / "gripper_width.pt").reshape(-1)
        leader = load_tensor(ep / "MQ3" / "gripper_state.pt").reshape(-1)
        trigger = load_tensor(ep / "MQ3" / "trigger.pt").reshape(-1)
        assert len(follower) == len(width) == len(leader) == len(trigger) > 40
        assert np.all((follower >= 0) & (follower <= 1))
        assert np.allclose(follower, 1.0 - width / 0.08, atol=1e-6)
        assert set(np.unique(leader)) <= {0.0, 1.0}
        assert np.all(leader[trigger >= 0.6] == 1.0) and np.all(leader[trigger <= 0.4] == 0.0)
    finally:
        if s.state == State.IDLE:
            s.disconnect()
        s.shutdown()
