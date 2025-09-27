from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.storage.native import get_assets_root_path
import isaacsim.core.api.tasks as tasks
from typing import Optional
import numpy as np
from robots_preset import create_manipulator


# Inheriting from the base class Follow Target
class FollowTarget(tasks.FollowTarget):
    def __init__(
        self,
        name: str = "franka_follow_target",
        robot_preset_key: str = "franka",
        robot_name: str = "franka",
        robot_prim_path: str = "/World/Franka",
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
        self._robot_preset_key = robot_preset_key
        self._robot_name = robot_name
        self._robot_prim_path = robot_prim_path
        return

    def set_robot(self) -> SingleManipulator:
        manipulator = create_manipulator(
            preset_key=self._robot_preset_key,
            prim_path=self._robot_prim_path,
            name=self._robot_name,
        )
        return manipulator
