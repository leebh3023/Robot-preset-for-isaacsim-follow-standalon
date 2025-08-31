from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.storage.native import get_assets_root_path
import isaacsim.core.api.tasks as tasks
from typing import Optional
import numpy as np


# Inheriting from the base class Follow Target
class FollowTarget(tasks.FollowTarget):
    def __init__(
        self,
        name: str = "franka_follow_target",
        target_prim_path: Optional[str] = None,
        target_name: Optional[str] = None,
        target_position: Optional[np.ndarray] = None,
        target_orientation: Optional[np.ndarray] = None,
        offset: Optional[np.ndarray] = None,
    ) -> None:
        tasks.FollowTarget.__init__(
            self,
            name=name,
            target_prim_path=target_prim_path,
            target_name=target_name,
            target_position=target_position,
            target_orientation=target_orientation,
            offset=offset,
        )
        return

    def set_robot(self) -> SingleManipulator:
        #TODO: change this to the robot USD file.
        prim_path="/World/Franka"
        end_effector_prim_name= "panda_rightfinger"

        assets_root = get_assets_root_path()
        usd_path = assets_root + "/Isaac/Robots/Franka/franka.usd"
        add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)

        gripper = ParallelGripper(
            end_effector_prim_path=f"{prim_path}/{end_effector_prim_name}",
            joint_prim_names=["panda_finger_joint1", "panda_finger_joint2"],
            joint_opened_positions=np.array([0, 0]),
            joint_closed_positions=np.array([0.628, -0.628]),
            action_deltas=np.array([0.02, 0.02]))
        manipulator = SingleManipulator(prim_path=prim_path,
                                        name="franka",
                                        end_effector_prim_name=end_effector_prim_name,
                                        gripper=gripper)
        joints_default_positions = np.zeros(9)
        joints_default_positions[7] = 0.04
        joints_default_positions[8] = 0.04
        manipulator.set_joints_default_state(positions=joints_default_positions)
        return manipulator