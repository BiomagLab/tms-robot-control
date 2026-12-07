import numpy as np

import robot.control.robot_processing as robot_process
import robot.transformations as tr


class CoordinateStallMonitor:
    def __init__(self):
        self.previous = None
        self.count = 0

    def update(self, coordinates):
        same = self.previous is not None and np.array_equal(coordinates, self.previous)
        self.count = min(self.count + 1, 20) if same else 1
        self.previous = coordinates.copy()
        return self.count == 20


class RobotPoseStorage:
    """
    Class to set/send robot pose.
    The class is required to avoid acquisition conflict with different threads (coordinates and navigation)
    """

    def __init__(self):
        self.robot_pose = [None] * 6

    def SetRobotPose(self, robot_pose):
        robot_pose = np.array(robot_pose)
        self.robot_pose = robot_pose

    def GetRobotPose(self):
        return self.robot_pose


def tracker_pose_to_sxyz(pose):
    # Keep the existing rzyx-to-sxyz conversion used by the calibrated controller.
    pose = np.array(pose, copy=True)
    pose[3], pose[5] = pose[5], pose[3]
    return pose


class Tracker:
    """
    Class to set/get tracker coordinates and do tracker-related transformations.
    Tracker coordinates are acquired in InVesalius.
    The class is required to avoid acquisition conflict with different threads
    """

    def __init__(self):
        self.poses = [None, None, None]
        self.m_tracker_to_robot = None

        self.probe_visible = False
        self.head_visible = False
        self.coil_visible = False

        self.head_pose = None
        self.coil_pose = None

    def SetTrackerToRobotMatrix(self, m_tracker_to_robot):
        self.m_tracker_to_robot = m_tracker_to_robot

    def SetCoordinates(self, poses, visibilities):
        self.poses = poses

        self.probe_visible = visibilities[0]
        self.head_visible = visibilities[1]
        self.coil_visible = visibilities[2]

        self.head_pose = poses[1]
        self.coil_pose = poses[2]

        self.head_pose[:] = tracker_pose_to_sxyz(self.head_pose)
        self.coil_pose[:] = tracker_pose_to_sxyz(self.coil_pose)

    def get_head_pose(self):
        return self.head_pose

    def transform_matrix_to_robot_space(self, M):
        X, Y, affine = self.m_tracker_to_robot

        M_in_robot_space = Y @ M @ tr.inverse_matrix(X)
        M_affine_in_robot_space = affine @ M

        _, angles_as_deg = robot_process.transformation_matrix_to_coordinates(
            M_in_robot_space, axes="sxyz"
        )
        translation, _ = robot_process.transformation_matrix_to_coordinates(
            M_affine_in_robot_space, axes="sxyz"
        )

        pose_in_robot_space = list(translation) + list(angles_as_deg)

        return pose_in_robot_space

    def transform_pose_to_robot_space(self, pose):
        M = robot_process.coordinates_to_transformation_matrix(
            position=pose[:3],
            orientation=pose[3:],
            axes="sxyz",
        )
        pose_in_robot_space = self.transform_matrix_to_robot_space(M)

        if pose_in_robot_space is None:
            pose_in_robot_space = pose

        return pose_in_robot_space
