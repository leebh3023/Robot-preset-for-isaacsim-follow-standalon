from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.storage.native import get_assets_root_path
import numpy as np


ROBOT_PRESETS = {
    "franka": {
        "usd_rel": "/Isaac/Robots/Franka/franka.usd",
        "end_effector_prim_name": "panda_rightfinger",
        "ik_end_effector_frame_name": "gripper_center",
        "gripper_joint_names": ["panda_finger_joint1", "panda_finger_joint2"],
        "gripper_open": [0.04, 0.04],
        "gripper_closed": [0.0, 0.0],
        "action_delta": [0.02, 0.02],  
        "default_dofs": 9,
        "urdf_path": "/home/lbh/isaac-sim-4.5.0/my_project/follow_ik/franka_description/robots/panda_arm_hand.urdf",
        "robot_description_path": "/home/lbh/isaac-sim-4.5.0/my_project/follow_ik/rmpflow/robot_descriptor.yaml"
    },
    #ur10
    "ur10_2f85": {
        "usd_rel": "/Isaac/Robots/UniversalRobots/ur10/ur10.usd",
        "end_effector_prim_name": "robotiq_85_right_knuckle_link",
        "ik_end_effector_frame_name": "",
        "gripper_joint_names": ["finger_joint", "right_outer_knuckle_joint"],
        "gripper_open": [0.0, 0.0],
        "gripper_closed": [0.8, -0.8],
        "action_delta": 0.02,
        "default_dofs": 8,  
        "urdf_path": "", 
        "robot_description_path": "" 
    },
    # Denso + OnRobot RG6 
    "denso_rg6": {
        "usd_rel": "/Isaac/Robots/Denso/cobotta_pro_900.usd",
        "end_effector_prim_name": "onrobot_rg6_base_link",
        "ik_end_effector_frame_name": "onrobot_rg6_base_link",
        "gripper_joint_names": ["finger_joint", "right_outer_knuckle_joint"],
        "gripper_open": [0.0, 0.0],
        "gripper_closed": [0.628, -0.628],
        "action_delta": [-0.628, 0.628],
        "default_dofs": 12,  
        "urdf_path": "/home/lbh/isaac-sim-4.5.0/my_project/follow_ik/rmpflow/cobotta_pro_900.urdf",
        "robot_description_path": "/home/lbh/isaac-sim-4.5.0/my_project/follow_ik/rmpflow/denso_descriptor.yaml"
    },
}

def create_manipulator(
    preset_key: str,
    prim_path: str,
    name: str,
):
    
    cfg = ROBOT_PRESETS[preset_key]

    # 1) USD 로드
    assets_root = get_assets_root_path()
    usd_path = assets_root + cfg["usd_rel"]
    add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)

    
    end_effector_prim_name = cfg["end_effector_prim_name"]
    end_effector_prim_path = f"{prim_path}/{end_effector_prim_name}"

    
    gripper = ParallelGripper(
        end_effector_prim_path=end_effector_prim_path,
        joint_prim_names=cfg["gripper_joint_names"],
        joint_opened_positions=np.array(cfg["gripper_open"], dtype=float),
        joint_closed_positions=np.array(cfg["gripper_closed"], dtype=float),
        action_deltas=np.array(cfg["action_delta"]),
    )

    manipulator = SingleManipulator(
        prim_path=prim_path,
        name=name,
        end_effector_prim_name=end_effector_prim_name,
        gripper=gripper,
    )

    
    dof = cfg.get("default_dofs", 8)
    joints_default_positions = np.zeros(dof, dtype=float)
    
    if dof >= 2:
        joints_default_positions[-2:] = gripper.joint_opened_positions
    manipulator.set_joints_default_state(positions=joints_default_positions)

    return manipulator
