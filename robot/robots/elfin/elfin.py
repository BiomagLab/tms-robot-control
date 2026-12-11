from time import sleep

from robot.robots.elfin.elfin_connection import (
    ElfinConnection,
    MotionState,
)
from robot.robots.robot import Robot


class Elfin(Robot):
    """
    The class for communicating with Elfin robot.
    """

    # Allow new targets on every PID cycle.
    dynamic_motion_interval = 0.0

    def __init__(self, ip, use_new_api=False):
        self.use_new_api = use_new_api
        self.connection = ElfinConnection(
            ip=ip,
            use_new_api=use_new_api,
        )
        self.tracking_motion_enabled = False
        self._last_dynamic_target = None

        # Smoothing and per-update step limits for new API servo updates.
        self._dynamic_target_alpha = 0.35
        self._max_translation_step_mm = 4.0
        self._max_rotation_step_deg = 1.5

    def _smooth_dynamic_target(self, target):
        if self._last_dynamic_target is None:
            self._last_dynamic_target = list(target)
            return list(target)

        previous = self._last_dynamic_target
        smoothed = []
        for idx, target_value in enumerate(target):
            previous_value = previous[idx]
            blended = previous_value + self._dynamic_target_alpha * (
                target_value - previous_value
            )

            max_step = (
                self._max_translation_step_mm if idx < 3 else self._max_rotation_step_deg
            )
            delta = blended - previous_value
            if delta > max_step:
                blended = previous_value + max_step
            elif delta < -max_step:
                blended = previous_value - max_step

            smoothed.append(blended)

        self._last_dynamic_target = smoothed
        return smoothed

    # Connection
    def connect(self):
        was_tracking = self.tracking_motion_enabled and not self.connection.connected
        if not self.connection.connect():
            return False
        if was_tracking and not self.stop_robot():
            self.connection.disconnect()
            return False
        return True

    def disconnect(self):
        return self.connection.disconnect()

    def is_connected(self):
        return self.connection.connected

    # Initialization
    def initialize(self):
        pass

    # Robot state
    def get_pose(self):
        return self.connection.get_pose()

    def is_moving(self):
        state = self.connection.get_motion_state()
        if state in (MotionState.ERROR, MotionState.UNKNOWN):
            return None
        return state == MotionState.IN_MOTION

    def is_error_state(self):
        state = self.connection.get_motion_state()
        if state == MotionState.UNKNOWN:
            return None
        return state == MotionState.ERROR

    def read_force_sensor(self):
        return self.connection.read_force_sensor()

    # Movement
    def start_linear_move(self, target, speed_ratio):
        if self.use_new_api:
            return self.move_linear(target, speed_ratio)
        return super().start_linear_move(target, speed_ratio)

    def move_linear(self, target, speed_ratio):
        if not self.pause_tracking():
            return False
        self._last_dynamic_target = None
        success = self.connection.set_speed_ratio(speed_ratio)
        if not success:
            return False

        # After sending the speed command, wait for a while, as it takes a moment for the robot to actually change speed.
        #
        # XXX: This seems to not be enough time for at least Elfin's new (Linux-based) version to fully change speed,
        # resulting in a speed gradient. However, it's better than not waiting at all, and the current design, where
        # there is a main loop that is periodically called, does not work that well with longer waiting times, as it
        # delays the main loop.
        sleep(0.1)

        return self.connection.move_linear(target)

    def dynamic_motion(self, target, speed_ratio):
        success = self.connection.set_speed_ratio(speed_ratio)
        if not success:
            return False

        if self.use_new_api:
            smoothed_target = self._smooth_dynamic_target(target)
            return self.connection.move_linear(smoothed_target)

        # Using MoveB in old API
        return self.connection.move_linear(target)

    def tune_motion(self, target_pose, displacement, speed_ratio):
        if not self.use_new_api:
            return super().tune_motion(target_pose, displacement, speed_ratio)

        if not self.tracking_motion_enabled:
            if not self.connection.set_pose_tracking_max_motion_limit(speed_ratio):
                return False
            if not self.connection.set_pose_tracking_target_pos([0] * 6):
                return False
            # The tracking state is uncertain if the enable acknowledgement is lost.
            self.tracking_motion_enabled = True
            if not self.connection.set_pose_tracking_state(True):
                return False

        if not self.connection.set_pose_tracking_max_motion_limit(speed_ratio):
            return False
        return self.connection.set_update_tracking_pose(displacement)

    def pause_tracking(self):
        if self.tracking_motion_enabled:
            if not self.connection.set_pose_tracking_state(False):
                return False
            self.tracking_motion_enabled = False
        return True

    def move_circular(self, start_position, waypoint, target, speed_ratio):
        if not self.pause_tracking():
            return False
        success = self.connection.set_speed_ratio(speed_ratio)
        if not success:
            return False

        # After sending the speed command, wait for a while, as it takes a moment for the robot to actually change speed.
        #
        # XXX: This seems to not be enough time for at least Elfin's new (Linux-based) version to fully change speed,
        # resulting in a speed gradient. However, it's better than not waiting at all, and the current design, where
        # there is a main loop that is periodically called, does not work that well with longer waiting times, as it
        # delays the main loop.
        sleep(0.1)

        return self.connection.move_circular(start_position, waypoint, target)

    def stop_robot(self):
        was_tracking = self.tracking_motion_enabled
        tracking_paused = self.pause_tracking()
        if was_tracking:
            sleep(0.05)

        success = self.connection.stop_robot()
        self._last_dynamic_target = None
        sleep(0.05)
        return success and tracking_paused

    def enable_free_drive(self):
        if not self.pause_tracking():
            return False
        success = self.connection.enable_assistive_robot()
        return success

    def disable_free_drive(self):
        success = self.connection.disable_assistive_robot()
        return success

    # Destruction and cleanup
    def close(self):
        self.stop_robot()
        self.disconnect()

    def clean_errors(self):
        if self.tracking_motion_enabled:
            if not self.stop_robot():
                return False
        else:
            self.connection.stop_robot()
        sleep(0.5)
        self.connection.clean_errors()
        sleep(1)
        self.connection.power_on_robot()
