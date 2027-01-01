import logging
from robot_model import RobotModel, calcValidMotionState
from lxml import etree
import numpy as np
from scipy.spatial.transform import Rotation as R
from .helper import getOrigin, getAxis


# ToDo: add helper functions to make the whole function more readable
def close_loop(tree:etree.ElementTree, robot:RobotModel)->etree.ElementTree:
    """
    close the loop of a closed loop robot defined with a tree structure and an urdf using a numerical solver to calculate a valid state
    Args:
        tree: The urdf tree
        robot: The robot model
    Returns:
        The urdf tree with the loop closed
    """
    #import robot_model
    # parse tree
    root = tree.getroot()
    # calculate a valid zero configuration for the constrained robot
    zero_state, success = calcValidMotionState(robot, tol=1e-11, num_iterations=100)
    # check if the solver returned a valid solution
    if not success:
        raise ValueError("Failed to calculate valid motion state")
    
    # update the joint values in the tree
    for joint_name, valid_value in zip(robot.joint_names, zero_state):
        # get joint by name
        joint = root.find(f".//joint[@name='{joint_name}']")
        if joint is None:
            logging.warning(
                "Joint '%s' not found in URDF tree; skipping.",
                joint_name,
            )
            continue
        # change nothing for fixed joints
        if joint.get('type') == 'fixed':
            continue
        # read origin and create one if none is found
        origin = joint.find('origin')
        if origin is None:
            origin = etree.Element('origin', {'xyz': '0 0 0', 'rpy': '0 0 0'})
            joint.append(origin)
        xyz, rpy = getOrigin(joint, 'origin')
        origin_xyz = np.array(xyz.split(), dtype=float) if xyz is not None else np.zeros(3)
        origin_rpy = np.array(rpy.split(), dtype=float) if rpy is not None else np.zeros(3)
        # read axis
        axis = np.array(getAxis(joint, 'axis').split(), dtype=float)
        # revolute joints
        if joint.get('type') == 'revolute' or joint.get('type') == 'continuous':
            # calculate zero state for the joint and set it in the tree
            rotation_joint = R.from_rotvec(valid_value * axis)
            rotation_origin = R.from_euler('xyz', origin_rpy)
            valid_rotation = rotation_origin * rotation_joint
            valid_rpy = ' '.join(map(str, valid_rotation.as_euler('xyz')))
            origin.set('rpy', valid_rpy)
        # prismatic joints
        if joint.get('type') == 'prismatic':
            # calculate zero state for the joint and set it in the tree
            R_origin = R.from_euler('xyz', origin_rpy)
            translation_joint = R_origin.apply(valid_value*axis)
            valid_translation = origin_xyz + translation_joint
            valid_xyz = ' '.join(map(str, valid_translation))
            origin.set('xyz', valid_xyz)
        # update joint limits
        limit = joint.find('limit')
        if limit is not None:
            if limit.get('lower') is not None:
                limit.set('lower', str(float(limit.get('lower')) - valid_value)) 
            if limit.get('upper') is not None:
                limit.set('upper', str(float(limit.get('upper')) - valid_value)) 
    return tree