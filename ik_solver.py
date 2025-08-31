from isaacsim.robot_motion.motion_generation import ArticulationKinematicsSolver, LulaKinematicsSolver
from isaacsim.core.prims import Articulation
from typing import Optional


class KinematicsSolver(ArticulationKinematicsSolver):
    def __init__(self, robot_articulation: Articulation, end_effector_frame_name: Optional[str] = None) -> None:
        #TODO: change the config path
        self._kinematics = LulaKinematicsSolver(robot_description_path="/home/lbh/isaac-sim-4.5.0/my_project/follow_ik/rmpflow/robot_descriptor.yaml",
                                                urdf_path="/home/lbh/isaac-sim-4.5.0/my_project/follow_ik/franka_description/robots/panda_arm_hand.urdf")
        if end_effector_frame_name is None:
            end_effector_frame_name = "gripper_center"
        ArticulationKinematicsSolver.__init__(self, robot_articulation, self._kinematics, end_effector_frame_name)
        return