"""Transform a camera observation pose into the arm's tool0 target pose."""
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Pose


def matrix(transform):
    t = transform.translation
    q = transform.rotation
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [t.x, t.y, t.z]
    return result


def camera_target(position, pitch):
    # Mobile frame: +X forward, +Y left, +Z up. Optical +Z is sight direction.
    a = np.deg2rad(pitch)
    forward = np.array([np.cos(a), 0., -np.sin(a)])
    right = np.array([0., -1., 0.])
    down = np.cross(forward, right)
    target = np.eye(4)
    target[:3, :3] = np.column_stack((right, down, forward))
    target[:3, 3] = position
    return target


def tool_pose(arm_from_map, map_from_robot, tool_from_camera, position, pitch):
    transform = (matrix(arm_from_map) @ matrix(map_from_robot)
                 @ camera_target(position, pitch) @ np.linalg.inv(matrix(tool_from_camera)))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, transform[:3, 3])
    (pose.orientation.x, pose.orientation.y, pose.orientation.z,
     pose.orientation.w) = map(float, Rotation.from_matrix(transform[:3, :3]).as_quat())
    return pose
