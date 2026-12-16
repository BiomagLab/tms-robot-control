import time
from enum import Enum

import numpy as np

from robot.control.color import Color


class MotionSequenceState(Enum):
    NOT_INITIATED = 0
    MOVE_UPWARD = 1
    MOVE_TO_TARGET = 2

    def next(self):
        """Returns the next state in the sequence, and remains in the last state."""
        members = list(MotionSequenceState)
        index = members.index(self)

        # Check if current state is the last state
        if index == len(members) - 1:
            return self

        # Otherwise, proceed to the next state
        return members[index + 1]


class DirectlyPIDAlgorithm:
    def __init__(self, robot, config, robot_config, pid_group):
        self.robot = robot
        self.config = config
        self.pid_group = pid_group

        self.default_speed_ratio = config["default_speed_ratio"]
        self.tuning_speed_ratio = config["tuning_speed_ratio"]
        self.translation_threshold = config["translation_threshold"]
        self.rotation_threshold = config["rotation_threshold"]

        self.robot_config = robot_config
        self.last_time_update = time.monotonic()

        self.reset_state()

    def reset_state(self):
        self.motion_sequence_state = MotionSequenceState.NOT_INITIATED

    def move_decision(
        self,
        displacement_to_target,
        target_pose_in_robot_space_estimated_from_head_pose,
        target_pose_in_robot_space_estimated_from_displacement,
        robot_pose,
        head_center,
    ):

        # Compute the maximum translation and rotation to the target.
        max_translation = np.max(np.abs(displacement_to_target[:3]))
        max_rotation = np.max(np.abs(displacement_to_target[3:]))

        if self.motion_sequence_state == MotionSequenceState.MOVE_UPWARD:
            # PID has zero dwell time, so READY can still mean the ascent is in progress.
            moving = self.robot.is_moving()
            if moving is None:
                return False, False
            if moving:
                return True, False

        if robot_pose[2] >= self.config["safe_height"]:
            self.motion_sequence_state = MotionSequenceState.MOVE_TO_TARGET
        elif self.motion_sequence_state == MotionSequenceState.MOVE_TO_TARGET:
            # Re-arm only after the approach has brought both errors within limits.
            if (
                max_translation <= self.translation_threshold
                and max_rotation <= self.rotation_threshold
            ):
                self.reset_state()
        elif self.motion_sequence_state == MotionSequenceState.NOT_INITIATED:
            # Start the upward sequence if either threshold is exceeded.
            if (
                max_translation > self.translation_threshold
                or max_rotation > self.rotation_threshold
            ):
                if max_translation > self.translation_threshold:
                    print(
                        "Translation ({:.2f} mm) exceeds the threshold ({:.2f} mm)".format(
                            max_translation, self.translation_threshold
                        )
                    )
                if max_rotation > self.rotation_threshold:
                    print(
                        "Rotation ({:.2f} deg) exceeds the threshold ({:.2f} deg)".format(
                            max_rotation, self.rotation_threshold
                        )
                    )
                print("Initiating motion sequence")
                self.motion_sequence_state = MotionSequenceState.MOVE_UPWARD

        # If motion sequence is initiated, continue the sequence, otherwise perform tuning motion.
        if self.motion_sequence_state == MotionSequenceState.MOVE_UPWARD:
            success = self._move_to_safe_height(
                target_pose_in_robot_space_estimated_from_displacement
            )
        else:
            success = self.tune(target_pose_in_robot_space_estimated_from_displacement)

        # TODO: The force sensor is not normalized for now - add some logic here.
        normalize_force_sensor = False

        return success, normalize_force_sensor

    def tune(self, target_pose_in_robot_space):
        if time.monotonic() - self.last_time_update < self.robot.dynamic_motion_interval:
            return True

        success = self.robot.tune_motion(
            target_pose_in_robot_space,
            self.pid_group.get_correction(),
            self.tuning_speed_ratio,
        )
        self.last_time_update = time.monotonic()
        return success

    def _move_to_safe_height(self, target_pose_in_robot_space=None):
        print("")
        print("{}Moving upward to a safe height{}".format(Color.BOLD, Color.END))

        success, pose = self.robot.get_pose()
        if not success:
            return False

        # Set the safe height
        actual_pose_z = pose[2]
        # Determine the height to move to, either move to the safe height or stay at current height. Cannot move down.
        if actual_pose_z < self.config["safe_height"]:
            pose[2] = self.config["safe_height"]
        # If a target pose is provided, modify Z pose for orientation
        if target_pose_in_robot_space:
            pose[3] = target_pose_in_robot_space[3]
            pose[4] = target_pose_in_robot_space[4]
            pose[5] = target_pose_in_robot_space[5]
        success = self.robot.start_linear_move(pose, self.default_speed_ratio)

        # Transition to the next state if needed
        if (
            target_pose_in_robot_space
            and success
            and (actual_pose_z >= self.config["safe_height"])
        ):
            self.motion_sequence_state = self.motion_sequence_state.next()

        return success

    def move_away_from_head(self):
        self.robot.stop_robot()
        success = self._move_to_safe_height()
        if not success:
            self.robot.stop_robot()

        return success
