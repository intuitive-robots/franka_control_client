"""VR (Meta Quest 3) data collection with a Panda + Franka Hand, without the GUI.

Same as data_collection_droid_vr_irl.py, with MQ3FrankaHandControlPair instead of the
Robotiq pair. For the GUI, run the data collection GUI with "gripper_type": "panda"
and the "vr" mode.

Gripper: index trigger -> binary closedness (1 = closed, 0 = open), sent on change only.
"""

from typing import List

import pyzlc

from franka_control_client.camera.camera import CameraDevice
from franka_control_client.control_pair.mq3_franka_hand_control_pair import (
    MQ3FrankaHandControlPair,
)
from franka_control_client.data_collection.irl_vr_data_collection import (
    IRLDataCollection,
)
from franka_control_client.data_collection.irl_wrapper import (
    ImageDataWrapper,
    IRL_HardwareDataWrapper,
    MQ3DataWrapper,
    PandaArmDataWrapper,
    PandaGripperDataWrapper,
)
from franka_control_client.franka_robot.franka_panda import FrankaPanda
from franka_control_client.franka_robot.panda_arm import RemotePandaArm
from franka_control_client.franka_robot.panda_gripper import RemotePandaGripper
from franka_control_client.vr.meta_quest3 import MQ3Controller

if __name__ == "__main__":
    pyzlc.init(
        "data_collection",
        "192.168.1.1",
        group_name="DroidGroup",
        group_port=7730,
    )
    follower = FrankaPanda(
        "FrankaPanda",
        RemotePandaArm("FrankaPanda"),
        RemotePandaGripper("FrankaPanda"),
    )
    leader = MQ3Controller("IRL-MQ3-2", "192.168.0.117", follower.panda_arm)
    leader.mq3.wait_for_connection()
    control_pair = MQ3FrankaHandControlPair(leader, follower)

    data_collectors: List[IRL_HardwareDataWrapper] = [
        ImageDataWrapper(CameraDevice("zed_left", preview=False), capture_interval=0.033, hw_name="zed_left"),
        ImageDataWrapper(CameraDevice("zed_right", preview=False), capture_interval=0.033, hw_name="zed_right"),
        ImageDataWrapper(CameraDevice("zed_wrist", preview=False), capture_interval=0.033, hw_name="zed_wrist"),
        MQ3DataWrapper(leader),
        PandaArmDataWrapper(follower.panda_arm),
        PandaGripperDataWrapper(follower.panda_gripper),
    ]
    task = "pick_up_banana"
    data_collection_manager = IRLDataCollection(
        data_collectors,
        f"/home/irl-admin/data_collection/{task}",
        task,
        fps=40,
        control_pair=control_pair,
    )
    control_pair.control_reset()
    data_collection_manager.run()
    pyzlc.shutdown()
