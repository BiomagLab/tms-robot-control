import time
from enum import Enum

import numpy as np
from pynput import keyboard

import robot.constants as const
import robot.control.coordinates as coordinates
import robot.control.robot_processing as robot_process
import robot.robots.dobot.dobot as dobot
import robot.robots.elfin.elfin as elfin
import robot.robots.universal_robot.universal_robot as ur
import robot.transformations as tr
from robot.control.algorithms.directly_PID import DirectlyPIDAlgorithm, MotionSequenceState
from robot.control.algorithms.directly_upward import DirectlyUpwardAlgorithm
from robot.control.algorithms.radially_outward import RadiallyOutwardAlgorithm
from robot.control.color import Color
from robot.control.PID import PIDControllerGroup
from robot.control.robot_state_controller import RobotState, RobotStateController
from robot.sensors.force_and_torque_sensor import BufferedForceTorqueSensor
from robot.sensors.pressure_sensor import BufferedPressureSensorReader

HEAD_MOTION_WARNING = "Warning: Head is moving too fast"


class RobotObjective(Enum):
    NONE = 0
    TRACK_TARGET = 1
    MOVE_AWAY_FROM_HEAD = 2


class RobotControl:
    def __init__(self, remote_control, config, site_config, robot_config, connection):
        self.remote_control = remote_control
        self.config = config
        self.site_config = site_config
        self.robot_config = robot_config
        self.connection = connection

        # connection status variable, with the statuses: "Connected", "Not Connected", "Trying to connect", "Unable to connect"
        self.status_connection = "Not Connected"

        self.process_tracker = robot_process.TrackerProcessing(
            robot_config=robot_config,
        )

        # Robot state controller is initialized when the robot is connected;
        # initialize to None for now.
        self.robot_state_controller = None

        self.robot_pose_storage = coordinates.RobotPoseStorage()
        self.tracker = coordinates.Tracker()
        self._tracker_received_at = None
        self._filtered_tracker_at = None
        self._head_motion_paused = False

        self.robot = None

        self.tracker_coordinates = []
        self.robot_coordinates = []
        self.matrix_tracker_to_robot = []

        # reference force and moment values
        self.force_ref = np.array([0.0, 0.0, 0.0])
        self.moment_ref = np.array([0.0, 0.0, 0.0])

        listener = keyboard.Listener(on_press=self.on_keypress)
        listener.start()

        self.coil_index = 2 # Default coil index from tracker system

        self.target_set = False
        self.m_target_to_head = None
        self.target_reached = False
        self._prev_motion_sequence_state = None

        self.displacement_to_target = 6 * [0]
        self._displacement_stall_monitor = coordinates.CoordinateStallMonitor()
        self._stuck_displacement = False
        self.last_displacement_print_time = time.time()

        self.feedback_pressure_sensor = None
        self.z_offset = 0

        self.pressure_pid_active = False
        self._pressure_pid_done_for_current_target = False
        self._reset_pressure_recovery()
        # Raw 4x4 target matrix most recently received from neuronavigation (in its own space).
        # Used to distinguish a true new target from a refinement update (often only Z changes).
        self._last_nav_target_matrix = None
        # Initialize PID controllers
        self.pid_group = PIDControllerGroup(
            # Force sensor is safety-only; PID uses pressure feedback.
            use_force=False, use_pressure=self.pressure_pid_active, robot_type=self.config["robot"],
        )

        self.force_sensor = None
        self.pressure_sensor = None
        self.setup_sensors()

        self.robot_coord_matrix_list = np.zeros((4, 4))[np.newaxis]
        self.coord_coil_matrix_list = np.zeros((4, 4))[np.newaxis]

        self.last_displacement_update_time = None
        self._displacement_feedback = None
        self._last_processed_displacement = None
        self.last_tuning_time = None

        self.objective = RobotObjective.NONE
        self.moving_away_from_head = False

        self.last_warning = ""
        self.active_warning = None
        self.warning_timestamp = 0
        self.warning_duration = 10.0  # seconds on invesalius screen
        
        self._force_safety_active = False
        self._force_exceeded_since = None
        self.force_trigger_delay = 0.5  # seconds required above threshold before triggering

    def _set_pressure_pid_active(self, active):
        active = bool(active and self.config.get("use_pressure_sensor", False))
        if self.pressure_pid_active == active:
            return

        self._reset_pressure_recovery()
        if active and self.pressure_sensor is not None:
            self.pressure_sensor.clear_buffer()
        self.pressure_pid_active = active
        self.pid_group.reconfigure(
            use_force=False,
            use_pressure=self.pressure_pid_active,
            robot_type=self.config.get("robot"),
        )
        if active:
            self.pid_group.clear()
        print(
            "Pressure-guided PID {}.".format(
                "enabled" if self.pressure_pid_active else "disabled"
            )
        )

    def _reset_pressure_recovery(self):
        self._pressure_low_since = None
        self._pressure_contact_lost = False
        self._pressure_recovery_started_at = None
        self._pressure_recovery_origin = None

    def _reset_force_sensor_calibration(self):
        if isinstance(self.force_sensor, BufferedForceTorqueSensor):
            self.force_sensor.clear_calibration()
            # Stop/start commands can both execute between two control cycles.
            self._prev_motion_sequence_state = RobotObjective.NONE

    def print_every(self, seconds, attr_name, *args):
        now = time.time()
        if now - getattr(self, attr_name) >= seconds:
            print(*args)
            setattr(self, attr_name, now)

    def on_robot_connection(self, data):
        robot_ip = data["robot_IP"]
        self.connect_to_robot(robot_ip)

    def on_set_freedrive(self, data):
        if self.robot is None:
            print("Cannot change freedrive: robot is not connected")
            return False
        set = data["set"]
        if set is True:
            rejection = self.robot_state_controller.operation_rejection()
            if rejection:
                print(rejection)
                return False
            success = self.robot.enable_free_drive()
        else:
            success = self.robot.disable_free_drive()
        if success is not False:
            self.robot_state_controller.notify_recovery()
        return success

    def on_set_pressure_set_point(self, data):
        pressure = data["pressure"]
        self.pid_group.set_force_setpoint(pressure)

        # Recalculate stability with the new setpoint
        self._reset_pressure_recovery()
        self._pressure_pid_done_for_current_target = False
        self._set_pressure_pid_active(True)
        if self.pressure_sensor is not None:
            self.pressure_sensor.clear_buffer()

    def on_set_tracker_fiducials(self, data):
        self._reset_displacement_feedback()
        # TODO: This shouldn't call the constructor again but instead a separate reset method.
        self.process_tracker.__init__(robot_config=self.robot_config)

        # Set tracker fiducials.
        self.tracker_fiducials = np.array(data["tracker_fiducials"])
        self.process_tracker.SetTrackerFiducials(self.tracker_fiducials)

        print("Tracker fiducials set")

    def on_set_target(self, data, tracker_data=None):
        if not self.robot:
            print("ERROR: Attempting to set target, but robot not initialized.")
            return

        head_pose = self.tracker.get_head_pose()
        if tracker_data is not None:
            if not tracker_data:
                print("Cannot set target: no tracker pose was available when requested")
                return False
            head_pose = coordinates.tracker_pose_to_sxyz(tracker_data["poses"][1])
        if head_pose is None:
            print("Cannot set target: head pose is unavailable")
            return False

        self._reset_displacement_feedback()
        self.target_set = True

        target = data["target"]
        target = np.array(target, dtype=float).reshape(4, 4)

        # InVesalius may send a follow-up set_target right after we send a stable z_offset
        # (it updates its own target). That update should not re-enable pressure-PID.
        is_refinement_update = False
        if self._last_nav_target_matrix is not None:
            prev = self._last_nav_target_matrix
            dpos = target[:3, 3] - prev[:3, 3]
            dx, dy, dz = float(dpos[0]), float(dpos[1]), float(dpos[2])

            # Rotation delta angle (deg) between previous and current target frames.
            try:
                r_prev = prev[:3, :3]
                r_curr = target[:3, :3]
                r_rel = r_prev.T @ r_curr
                cos_theta = (np.trace(r_rel) - 1.0) / 2.0
                cos_theta = float(np.clip(cos_theta, -1.0, 1.0))
                dtheta_deg = float(np.degrees(np.arccos(cos_theta)))
            except Exception:
                dtheta_deg = 999.0

            # Treat as refinement if X/Y and rotation are effectively unchanged.
            # Allow Z to change (that is the common "update target depth" path).
            is_refinement_update = (abs(dx) < 0.5) and (abs(dy) < 0.5) and (dtheta_deg < 0.5)

        # Store latest raw target matrix regardless.
        self._last_nav_target_matrix = target.copy()

        if not is_refinement_update:
            # True new target => allow pressure-guided PID for this acquisition cycle.
            self._reset_pressure_recovery()
            self._pressure_pid_done_for_current_target = False
            self.target_reached = False
            if self.pressure_sensor is not None:
                self.pressure_sensor.clear_buffer()
        else:
            print("Target updated (refinement), not restarting pressure-guided PID cycle.")

        self.m_target_to_head = (
            self.process_tracker.compute_transformation_target_to_head(
                self.tracker, target, head_pose
            )
        )

        # Reset the state of the movement algorithm to ensure that the next movement starts from a known, well-defined state.
        self.movement_algorithm.reset_state()

        if self.config.get("movement_algorithm") == "directly_PID":
            self._set_pressure_pid_active(not self._pressure_pid_done_for_current_target)
            self.pid_group.clear()

        print("Target set" if not is_refinement_update else "Target updated")

    def on_unset_target(self, data):
        self._reset_displacement_feedback()
        self.target_set = False
        self._reset_force_sensor_calibration()

        # Reset the objective if the target is unset.
        self.objective = RobotObjective.NONE
        self.send_objective_to_neuronavigation()
        self._set_pressure_pid_active(False)
        self._pressure_pid_done_for_current_target = False

        self.m_target_to_head = None

        print("Target unset")

    def on_update_tracker_poses(self, data, received_at=None):
        if len(data) > 1:
            poses = data["poses"]
            visibilities = data["visibilities"]
            self.tracker.SetCoordinates(
                np.vstack([poses[0], poses[1], poses[self.coil_index]]), [visibilities[0], visibilities[1], visibilities[self.coil_index]]
            )
            self._tracker_received_at = time.monotonic() if received_at is None else received_at

    def on_set_coil_index(self, data):
        self._reset_displacement_feedback()
        self.coil_index = data["coil_idx"]

    def on_create_point(self, data, tracker_data=None):
        if self.create_calibration_point(tracker_data):
            if self.connection:
                self.connection.robot_pose_collected(success=True)
            if self.remote_control:
                topic = "Robot to Neuronavigation: Coordinates for the robot transformation matrix collected"
                data = {}
                self.remote_control.send_message(topic, data)
        else:
            return False

    def on_reset_robot_matrix(self, data):
        self._reset_displacement_feedback()
        self.robot_coord_matrix_list = np.zeros((4, 4))[np.newaxis]
        self.coord_coil_matrix_list = np.zeros((4, 4))[np.newaxis]
        self.tracker_coordinates = []
        self.robot_coordinates = []
        self.matrix_tracker_to_robot = []

    def on_robot_matrix_estimation(self, data=None):
        self._reset_displacement_feedback()
        try:
            affine_matrix_robot_to_tracker = robot_process.AffineTransformation(
                np.array(self.tracker_coordinates), np.array(self.robot_coordinates)
            )
            affine_matrix_tracker_to_robot = tr.inverse_matrix(
                affine_matrix_robot_to_tracker
            )

            robot_coordinates = np.stack(self.robot_coord_matrix_list[1:], axis=2)
            coord_coil_list = np.stack(self.coord_coil_matrix_list[1:], axis=2)

            # Estimating the transformation matrix between the tracker and the robot includes randomness; ensure that the
            # results are reproducible.
            np.random.seed(1)

            X_est, Y_est, Y_est_check, ErrorStats = (
                robot_process.Transformation_matrix.matrices_estimation(
                    robot_coordinates, coord_coil_list
                )
            )
            self.matrix_tracker_to_robot = X_est, Y_est, affine_matrix_tracker_to_robot
            self.tracker.SetTrackerToRobotMatrix(self.matrix_tracker_to_robot)

            if self.connection:
                self.connection.update_robot_transformation_matrix(
                    np.hstack(
                        np.concatenate((X_est, Y_est, affine_matrix_tracker_to_robot))
                    ).tolist()
                )
            if self.remote_control:
                topic = "Robot to Neuronavigation: Update robot transformation matrix"
                data = {
                    "data": np.hstack(
                        np.concatenate((X_est, Y_est, affine_matrix_tracker_to_robot))
                    ).tolist()
                }
                self.remote_control.send_message(topic, data)

        except np.linalg.LinAlgError:
            print("numpy.linalg.LinAlgError")
            print("Try a new acquisition")

    def on_set_robot_transformation_matrix(self, data):
        self._reset_displacement_feedback()
        X_est, Y_est, affine_matrix_tracker_to_robot = np.split(
            np.array(data["data"]).reshape(12, 4), 3, axis=0
        )
        self.matrix_tracker_to_robot = X_est, Y_est, affine_matrix_tracker_to_robot
        self.tracker.SetTrackerToRobotMatrix(self.matrix_tracker_to_robot)

    def on_coil_to_robot_alignment(self, displacement):
        # XXX: Why does the transformation done by this function exist in the first place? The displacement is received
        #   from neuronavigation in terms of the TCP coordinate system, and it is used to estimate the target position in robot
        #   space using the current robot pose and the displacement.
        #
        #   This function essentially transforms the displacement to the end effector coordinate system. However, it is only needed
        #   if robot pose was received from the robot in terms of the end effector coordinate system, but at least in case of Elfin
        #   the robot pose is in terms of TCP coordinate system, making the transformation done here seemingly incorrect (if the
        #   rx, ry, and rz offsets differ from zero - if they are zero, this transformation does not do anything.)
        xaxis, yaxis, zaxis = [1, 0, 0], [0, 1, 0], [0, 0, 1]

        rx_offset = self.site_config["rx_offset"]
        ry_offset = self.site_config["ry_offset"]
        rz_offset = self.site_config["rz_offset"]

        Rx = tr.rotation_matrix(np.radians(rx_offset), xaxis)
        Ry = tr.rotation_matrix(np.radians(ry_offset), yaxis)
        Rz = tr.rotation_matrix(np.radians(rz_offset), zaxis)

        rotation_alignment_matrix = tr.multiply_matrices(Rx, Ry, Rz)

        m_offset = robot_process.coordinates_to_transformation_matrix(
            position=displacement[:3],
            orientation=displacement[3:],
            axes="sxyz",
        )
        displacement_matrix = (
            np.linalg.inv(rotation_alignment_matrix)
            @ m_offset
            @ rotation_alignment_matrix
        )

        return robot_process.transformation_matrix_to_coordinates(
            displacement_matrix, axes="sxyz"
        )

    def on_set_objective(self, data):
        objective = data["objective"]
        if objective != RobotObjective.NONE.value:
            if self.robot_state_controller is None:
                print("Cannot start motion: robot is not connected")
                return False
            rejection = self.robot_state_controller.operation_rejection()
            if rejection:
                print(rejection)
                return False
        self._reset_displacement_feedback()
        self.objective = RobotObjective(objective)
        self._head_motion_paused = False
        self._reset_pressure_recovery()

        print("")
        print("{}Objective: {}{}".format(Color.BOLD, self.objective.name, Color.END))
        print("")

        # If the target has already been reached and the objective is to track the target, notify the user.
        if self.target_reached and self.objective == RobotObjective.TRACK_TARGET:
            print("Target already reached, not initiating movement.")
            print("")

        # Reset state of the movement algorithm. This is done because we want to ensure that the movement algorithm starts from a
        # known, well-defined state when the objective changes.
        if self.robot is not None:
            self.movement_algorithm.reset_state()
        self._reset_force_sensor_calibration()
        if self.config.get("movement_algorithm") == "directly_PID":
            # Contact monitoring can reactivate pressure PID after stabilization.
            self._set_pressure_pid_active(
                self.objective == RobotObjective.TRACK_TARGET
                and not self._pressure_pid_done_for_current_target
            )
            self.pid_group.clear()

        # Send the objective back to neuronavigation. This is a form of acknowledgment; it is used to update the robot-related
        # buttons in neuronavigation to reflect the current state of the robot.
        self.send_objective_to_neuronavigation()

    def on_stop(self, data):
        self.on_set_objective(data)
        success = self.stop_robot() if self.robot is not None else True
        warning = None
        if data.get("reason"):
            print(data["reason"])
            if data.get("show_warning", True):
                warning = data["reason"]
        if not success:
            warning = self.robot_state_controller.operation_rejection()
        self.update_navigation_variables(warning)
        return success

    def apply_navigation_updates(self, updates):
        """Refresh tracker selection and apply each newly consumed feedback sample."""
        for topic, (msg, received_at) in updates.items():
            if topic == const.UPDATE_TRACKER_POSES:
                self.on_update_tracker_poses(msg["data"], received_at=received_at)
            elif topic == const.UPDATE_DISPLACEMENT_TO_TARGET:
                self.on_update_displacement_to_target(
                    msg["data"], received_at=received_at
                )
            elif topic == const.COIL_AT_TARGET:
                self.on_coil_at_target(msg["data"])

    def check_navigation_safety(self):
        losses = self.remote_control.take_visibility_losses() if self.remote_control else ()
        if (
            self.objective == RobotObjective.TRACK_TARGET
            and self.config["stop_robot_if_head_not_visible"]
            and (
                1 in losses or self.coil_index in losses
                or not self.tracker.head_visible or not self.tracker.coil_visible
            )
        ):
            if self.robot_state_controller.get_state() != RobotState.STOPPING:
                self.stop_robot()
            self.movement_algorithm.reset_state()
            self._reset_displacement_feedback()
            self.update_navigation_variables("Warning: Head or coil marker is not visible")
            return True
        return False

    def compute_target_in_robot_space(self):
        # If the displacement to the target is not available, return early.
        if self.displacement_to_target is None:
            return None

        displacement = self.displacement_to_target
        if self.config["movement_algorithm"] == "directly_PID":
            displacement = self.pid_group.get_correction()

        robot_pose = self.robot_pose_storage.GetRobotPose()
        m_robot = robot_process.coordinates_to_transformation_matrix(
            position=robot_pose[:3],
            orientation=robot_pose[3:],
            axes="sxyz",
        )

        # XXX: The code below essentially copies the code from coordinates_to_transformation_matrix function, except that the order
        #   of rotation and translation is reversed (in the code below it is: rotation first, then translation). However,
        #   we should stick with one convention, hence the coordinates_to_transformation_matrix is not modified to allow
        #   using two different conventions. The correct solution would be to change neuronavigation so that the displacement
        #   received from the there follows the same convention as used elsewhere in this code and most likely in neuronavigation
        #   as well.
        a, b, g = np.radians(displacement[3:])

        # XXX: The order of axis rotations in the displacement received from neuronavigation is: rx, ry, rz in a rotating frame ('rxyz').
        #   Hence, use that when generating the rotation matrix, even though 'sxyz' (equivalent to 'rzyx') is the convention used in the
        #   rest of the code.
        r_ref = tr.euler_matrix(a, b, g, axes="rxyz")
        t_ref = tr.translation_matrix(displacement[:3])

        # XXX: First rotate, then translate. This is done because displacement received from neuronavigation uses that order.
        m_offset = tr.multiply_matrices(r_ref, t_ref)

        m_final = m_robot @ m_offset
        translation, angles_as_deg = robot_process.transformation_matrix_to_coordinates(
            m_final, axes="sxyz"
        )

        return list(translation) + list(angles_as_deg)

    def check_displacement_validity_and_stuck(self, displacement):    
        if self._displacement_stall_monitor.update(displacement):
            # Retry failed stops, but do not resend a successful stop for every frozen sample.
            if not self._stuck_displacement or self.objective != RobotObjective.NONE:
                self._stuck_displacement = self.stop_robot()
                self.objective = RobotObjective.NONE
                self.send_objective_to_neuronavigation()
                self._set_pressure_pid_active(False)
                print(
                    "ERROR: Same coordinates from Neuronavigator. Please check if the tracker device is connected."
                )
        else:
            self._stuck_displacement = False

    def _reset_displacement_feedback(self):
        self._displacement_feedback = None
        self._last_processed_displacement = None
        self.displacement_to_target = None
        self.last_displacement_update_time = None

    def on_update_displacement_to_target(self, data, received_at=None):
        # For the displacement received from the neuronavigation, the following holds:
        #
        # - It is a vector from the current robot pose to the target pose.
        # - It is represented as the vector (Dx, Dy, Dz, Da, Db, Dc) in the coordinate system of the tool center point (TCP), where
        #   Dx, Dy, and Dz are the differences along x-, y-, and z-axes, and Da, Db, Dc are the differences in Euler angles between the
        #   current pose and the target pose.
        # - The Euler angles are applied in the order of rx, ry, rz, i.e., the rotation around x-axis is performed first, followed by
        #   rotation around y-axis, and finally rotation around z-axis.
        # - The rotations are applied in this order in a rotating frame ('rxyz'), not a static frame.
        # - Contrary to the common convention and the convention used elsewhere in the code, the rotation is applied _before_ translation.
        displacement = data["displacement"].copy()

        # XXX: The handedness of the coordinate system used by neuronavigation is different from the one used by the robot,
        #   hence the sign reversal below.
        #
        # The exact axes (x- and rx-axes) that are reversed are determined using the observations below:
        #
        # Starting from the target (i.e., displacement = [0, 0, 0, 0, 0, 0]), move the robot in the positive x-direction by 10 mm.
        # The displacement is a vector from the current robot position to the target position, so the displacement should
        # become [-10, 0, 0, 0, 0, 0]. However, the displacement received from neuronavigation is [10, 0, 0, 0, 0, 0].
        # The same applies for rx-axis (but not for the other axes) - hence the sign reversal for x- and rx-axes.
        #
        displacement[0] = -displacement[0]
        displacement[3] = -displacement[3]

        received_at = time.monotonic() if received_at is None else received_at
        if self.config["verbose"] and self.last_displacement_update_time is not None:
            print(
                "Displacement received: {} (time since last: {:.2f} s)".format(
                    ", ".join("{:.2f}".format(x) for x in displacement),
                    received_at - self.last_displacement_update_time,
                )
            )

        self._displacement_feedback = (displacement, received_at)
        self.last_displacement_update_time = received_at
        if self.remote_control is None:
            self.check_displacement_validity_and_stuck(displacement)

    def update_displacement_to_target(self):
        feedback = self._displacement_feedback
        if feedback is None or feedback is self._last_processed_displacement:
            return
        self._last_processed_displacement = feedback
        displacement, received_at = feedback
        if time.monotonic() - received_at > 0.3:
            self.displacement_to_target = None
            return

        # Transform and run the PID once per control cycle using the latest sample.
        translation, angles_as_deg = self.on_coil_to_robot_alignment(displacement)
        if self.config.get("movement_algorithm") == "directly_PID":
            pressure_feedback = (
                self.get_pressure_sensor_values() if self.pressure_pid_active else None
            )
            self.pid_group.update_translation(
                translation,
                pressure_feedback,
                hold_z=(
                    self.config["use_pressure_sensor"]
                    and self._pressure_pid_done_for_current_target
                ),
            )
            self.pid_group.update_rotation(angles_as_deg)
            self.z_offset = translation[2]

        self.displacement_to_target = list(translation) + list(angles_as_deg)

    def on_coil_at_target(self, data):
        self.target_reached = data["state"]

    def connect_to_robot(self, robot_ip):

        self.status_connection = "Trying to connect"

        if self.remote_control:
            topic = "Robot to Neuronavigation: Robot connection status"
            data = {"data": self.status_connection}
            self.remote_control.send_message(topic, data)

        robot_type = self.config["robot"]
        print(
            "Trying to connect to robot '{}' with IP: {}".format(robot_type, robot_ip)
        )

        if robot_type == "elfin":
            robot = elfin.Elfin(robot_ip)
            success = robot.connect()

        elif robot_type == "elfin_new_api":
            robot = elfin.Elfin(robot_ip, use_new_api=True)
            success = robot.connect()

        elif robot_type == "dobot":
            robot = dobot.Dobot(robot_ip, robot_config=self.robot_config)
            success = robot.connect()

        elif robot_type == "ur":
            robot = ur.UniversalRobot(robot_ip)
            success = robot.connect()

        elif robot_type == "omron":
            # Imported lazily so the other robots do not require pymodbus.
            import robot.robots.omron.omron as omron

            robot = omron.Omron(robot_ip)
            success = robot.connect()

        elif robot_type == "test":
            # TODO: Add 'test' robot here.
            pass

        else:
            assert False, "Unknown robot model"

        if success:
            print("Connected to robot.")
            self.status_connection = "Connected"

            # Initialize the robot.
            robot.initialize()
            print("Robot initialized.")

            self.robot_pose_storage.SetRobotPose([None] * 6)
            # Initialize the robot state controller.
            self.robot_state_controller = RobotStateController(
                robot=robot,
                config=self.config,
            )

            self.robot = robot

            self.setup_sensors()

            movement_algorithm_name = self.config["movement_algorithm"]
            if movement_algorithm_name == "radially_outward":
                self.movement_algorithm = RadiallyOutwardAlgorithm(
                    robot=robot,
                    config=self.config,
                    robot_config=self.robot_config,
                )

            elif movement_algorithm_name == "directly_upward":
                self.movement_algorithm = DirectlyUpwardAlgorithm(
                    robot=robot,
                    config=self.config,
                    robot_config=self.robot_config,
                )

            elif movement_algorithm_name == "directly_PID":
                self.movement_algorithm = DirectlyPIDAlgorithm(
                    robot=robot,
                    config=self.config,
                    robot_config=self.robot_config,
                    pid_group=self.pid_group,
                )

            else:
                assert False, "Unknown movement algorithm"

        else:

            self.status_connection = "Unable to connect"

            # Send message to tms_robot_control to close the robot dialog.
            if self.remote_control:
                topic = "Robot to Neuronavigation: Close robot dialog"
                data = {}
                self.remote_control.send_message(topic, data)

            if self.connection:
                self.connection.close_robot_dialog(True)

            self.robot = None
            print("Error: Unable to connect to robot.")

        # Send message to tms_robot_control indicating the state of connection.
        if self.connection:
            self.connection.robot_connection_status(success)
        if self.remote_control:
            self.remote_control.send_message(
                "Robot to Neuronavigation: Initial config",
                {"config": self.config}
            )
            self.remote_control.send_message(
                "Robot to Neuronavigation: Robot connection status",
                {"data": self.status_connection}
            )

    def sensor_update_target(self, distance, status):
        # TODO: tune coil tilt based on the torque values
        pass

        # self.remote_control.send_message(topic, data)

    def send_warning_to_neuronavigation(self, warning):
        # Send warning message to invesalius.
        # TODO self.connection
        # if self.connection:
        #     self.connection.set_warning(warning)
        # Normalize: None means clear
        normalized = "" if warning is None else warning
        if normalized == self.last_warning:
            return
        if self.remote_control:
            topic = "Robot to Neuronavigation: Update robot warning"
            data = {"robot_warning": normalized}
            self.remote_control.send_message(topic, data)
        self.last_warning = normalized

    def send_force_sensor_data_to_neuronavigation(self, feedback_pressure_sensor):
        # Check if feedback_sensor is NaN (handles both scalars and arrays)
        if feedback_pressure_sensor is None or np.isnan(feedback_pressure_sensor).any():
            return
        feedback_sensor = np.round(feedback_pressure_sensor, 2)
        feedback_source = None
        if self.config["use_pressure_sensor"] and self.pressure_sensor is not None:
            feedback_source = self.pressure_sensor

        if feedback_source is not None and not feedback_source.force_changed(feedback_pressure_sensor):
            return

        # Send message to neuronavigation with force or pressure for GUI.
        if self.remote_control:
            topic = "Robot to Neuronavigation: Send force sensor data"
            data = {"force_feedback": -feedback_pressure_sensor}
            self.remote_control.send_message(topic, data)
        # TODO:
        # if self.connection:
        # self.connection.send_force_sensor(force_feedback)

    def send_force_stability_to_neuronavigation(self, z_offset):
        """
        Sends a z-offset update to the neuronavigation system if the applied force is stable.
        """
        displacement = self.displacement_to_target
        if self.config["movement_algorithm"] == "directly_PID":
            # A capped PID output can look stable while the coil is still far away.
            if (
                displacement is None
                or self.movement_algorithm.motion_sequence_state == MotionSequenceState.MOVE_UPWARD
                or self.movement_algorithm.exceeds_thresholds(displacement)
            ):
                return
            displacement = self.pid_group.get_correction()
        if displacement is not None and any(abs(displacement[i]) > 2 for i in [0, 1, 3, 4, 5]):
            return
        z_offset = round(z_offset, 2)
        # Check stability with pressure taking priority over force
        if self.pressure_pid_active:
            if self.pressure_sensor is None or not self.pressure_sensor.is_force_stable(
                self.pid_group.get_force_setpoint(), z_offset
            ):
                return  # Exit early if pressure is enabled and unstable

        if self.remote_control:
            topic = "Robot to Neuronavigation: Update z_offset target"
            data = {"z_offset": z_offset}
            self.remote_control.send_message(topic, data)
            # Use pressure-based PID only until stable target is reached and sent.
            self._pressure_pid_done_for_current_target = True
            self._set_pressure_pid_active(False)

    def send_objective_to_neuronavigation(self):
        # Send message to tms_robot_control indicating the current objective.
        if self.connection:
            self.connection.set_objective(self.objective.value)
        if self.remote_control:
            topic = "Robot to Neuronavigation: Set objective"
            data = {"objective": self.objective.value}
            self.remote_control.send_message(topic, data)

    def on_keypress(self, key):
        """
        Listens to keypresses:

          - If 'f1' is pressed, normalizes the F-T values.
          - If 'f2' is pressed, informs the robot state controller that a keypress has been detected.
            (Only has an effect if the environment variable WAIT_FOR_KEYPRESS_BEFORE_MOVEMENT is set to 'true'.)
          - If 'f12' is pressed, stops the robot and sets the objective to NONE.
        """
        # Single-char keys (such as 'n') have the attribute 'char', whereas, e.g., the function keys do not.
        #
        # Hence, check if 'key' has the attribute 'char' and use it if it does.
        key_str = (
            key.char
            if hasattr(key, "char") and key.char is not None
            else key.name if hasattr(key, "name") and key.name is not None else None
        )

        if (
            key_str == "f2"
            and self.robot_state_controller is not None
            and self.config["wait_for_keypress_before_movement"]
        ):
            print("")
            print(
                "{}Key 'f2' pressed:{} Initiating next movement...".format(
                    Color.BOLD, Color.END
                )
            )
            print("")
            self.robot_state_controller.keypress_detected()

        elif key_str == "f12":
            print("")
            print(
                "{}Key 'f12' pressed:{} Stopping the robot and setting objective to NONE...".format(
                    Color.BOLD, Color.END
                )
            )
            print("")

            if self.remote_control is not None:
                self.remote_control.request_stop("F12 stop requested")
            else:
                self.stop_robot()
                self.objective = RobotObjective.NONE
                self.send_objective_to_neuronavigation()
                self._set_pressure_pid_active(False)

    def stop_robot(self):
        success = self.robot_state_controller.request_stop()
        if not success:
            print("Error: Could not stop the robot")
            self.robot_pose_storage.SetRobotPose([None] * 6)
            if self.objective != RobotObjective.NONE:
                self.on_set_objective({"objective": RobotObjective.NONE.value})

        return success

    def update_robot_pose(self):
        success, robot_pose = self.robot.get_pose()

        # Only update the robot pose if the robot pose could be read.
        if success:
            self.robot_pose_storage.SetRobotPose(robot_pose)
        else:
            self.robot_pose_storage.SetRobotPose([None] * 6)
        return success

    def create_calibration_point(self, tracker_data=None):
        if self.robot_state_controller is None or self.robot_state_controller.operation_rejection():
            print("Cannot collect coordinates: robot state is not confirmed")
            return False
        coil_visible = self.tracker.coil_visible
        coil_pose = self.tracker.coil_pose
        if tracker_data is not None:
            if not tracker_data or not 0 <= self.coil_index < len(tracker_data["poses"]):
                print("Cannot collect coordinates: requested coil pose is unavailable")
                return False
            coil_visible = tracker_data["visibilities"][self.coil_index]
            coil_pose = coordinates.tracker_pose_to_sxyz(
                tracker_data["poses"][self.coil_index]
            )

        robot_pose = self.robot_pose_storage.GetRobotPose()

        if coil_visible and not any(coord is None for coord in robot_pose):
            new_robot_coordinates = robot_process.coordinates_to_transformation_matrix(
                position=robot_pose[:3],
                orientation=robot_pose[3:],
                axes="sxyz",
            )
            new_coord_coil_list = np.array(
                robot_process.coordinates_to_transformation_matrix(
                    position=coil_pose[:3],
                    orientation=coil_pose[3:],
                    axes="sxyz",
                )
            )

            self.robot_coord_matrix_list = np.vstack(
                [self.robot_coord_matrix_list.copy(), new_robot_coordinates[np.newaxis]]
            )
            self.coord_coil_matrix_list = np.vstack(
                [self.coord_coil_matrix_list.copy(), new_coord_coil_list[np.newaxis]]
            )

            self.tracker_coordinates.append(coil_pose[:3])
            self.robot_coordinates.append(robot_pose[:3])

            return True
        else:
            print("Cannot collect the coil markers, please try again")
            return False

    def get_pressure_sensor_values(self):
        if self.pressure_sensor is None:
            return None

        pressure = self.pressure_sensor.get_latest_value()
        if pressure is None:
            return None
        if np.isfinite(pressure):
            return pressure
        return None

    def _stop_pressure_tracking(self, warning):
        self.stop_robot()
        self._set_pressure_pid_active(False)
        self._pressure_pid_done_for_current_target = False
        self.objective = RobotObjective.NONE
        self.send_objective_to_neuronavigation()
        return warning

    def _update_pressure_contact(self):
        if (
            self.objective != RobotObjective.TRACK_TARGET
            or self.config.get("movement_algorithm") != "directly_PID"
            or not self.target_set
        ):
            self._reset_pressure_recovery()
            return None

        if not self.config.get("use_pressure_sensor", False):
            if self.pressure_pid_active:
                return self._stop_pressure_tracking("Pressure sensor disabled during pressure control; tracking stopped.")
            self._reset_pressure_recovery()
            return None

        if self.pressure_sensor is None:
            return self._stop_pressure_tracking("Pressure feedback missing or stale; tracking stopped.")
        self.feedback_pressure_sensor, sample_time = self.pressure_sensor.get_latest_sample()
        if self.feedback_pressure_sensor is None or not np.isfinite(self.feedback_pressure_sensor):
            return self._stop_pressure_tracking("Pressure feedback missing or stale; tracking stopped.")

        setpoint = self.pid_group.get_force_setpoint()
        if setpoint is None or not np.isfinite(setpoint) or setpoint >= 0:
            return self._stop_pressure_tracking("Invalid pressure setpoint; tracking stopped.")

        now = time.monotonic()
        pose_xyz = np.asarray(self.robot_pose_storage.GetRobotPose()[:3], dtype=float)
        if self._pressure_recovery_started_at is not None:
            if not self.tracker.head_visible or not self.tracker.coil_visible:
                return self._stop_pressure_tracking("Tracking markers lost during contact recovery; tracking stopped.")
            if now - self._pressure_recovery_started_at >= const.PRESSURE_RECOVERY_TIMEOUT_SECONDS:
                return self._stop_pressure_tracking("Contact recovery timed out; tracking stopped.")
            if (
                not np.isfinite(pose_xyz).all()
                or np.linalg.norm(pose_xyz - self._pressure_recovery_origin) >= const.PRESSURE_RECOVERY_MAX_TRAVEL_MM
            ):
                return self._stop_pressure_tracking("Contact recovery travel limit reached; tracking stopped.")

        if not self._pressure_pid_done_for_current_target:
            return None

        if self.feedback_pressure_sensor <= const.PRESSURE_UPPER_THRESHOLD_RATIO * setpoint:
            self._reactivate_pressure_pid("excess pressure")
        elif (
            not self._head_motion_paused
            and self.feedback_pressure_sensor >= const.PRESSURE_LOWER_THRESHOLD_RATIO * setpoint
            and self.tracker.head_visible
            and self.tracker.coil_visible
        ):
            if self._pressure_low_since is None:
                self._pressure_low_since = sample_time
            # Only start recovery after checking head speed and the current target error.
            self._pressure_contact_lost = (
                sample_time - self._pressure_low_since >= const.PRESSURE_CONTACT_LOSS_DELAY_SECONDS
            )
            if self._pressure_contact_lost and not np.isfinite(pose_xyz).all():
                return self._stop_pressure_tracking("Robot pose unavailable for contact recovery; tracking stopped.")
        else:
            self._pressure_low_since = None
            self._pressure_contact_lost = False
        return None

    def _reactivate_pressure_pid(self, reason):
        self._pressure_pid_done_for_current_target = False
        self._set_pressure_pid_active(True)
        # Wait for a displacement computed with the newly activated controller.
        self.displacement_to_target = None
        print(f"Pressure PID reactivated: {reason} ({self.feedback_pressure_sensor:.2f}).")

    def _is_force_safety_monitoring_enabled(self):
        return (
            self.config.get("use_force_sensor", False)
            and isinstance(self.force_sensor, BufferedForceTorqueSensor)
        )

    def _calibrate_force_sensor_before_motion(self):
        if not self._is_force_safety_monitoring_enabled():
            return

        algorithm_name = self.config.get("movement_algorithm")
        # Detect start of motion sequence
        previous_objective = (
            RobotObjective.NONE
            if self._prev_motion_sequence_state is None
            else self._prev_motion_sequence_state
        )

        motion_started = (
            algorithm_name == "directly_PID"
            and previous_objective == RobotObjective.NONE
            and self.objective != RobotObjective.NONE
        )

        if motion_started:
            success = self.force_sensor.calibrate()
            if success:
                print("Force sensor calibrated at motion start.")
            else:
                print("Warning: Could not calibrate force sensor.")

        # Update previous state
        self._prev_motion_sequence_state = self.objective

    def _handle_force_sensor_safety(self):
        if not self._is_force_safety_monitoring_enabled():
            return None

        force_exceeded = self.force_sensor.is_force_threshold_exceeded(
            const.FORCE_SENSOR_SAFETY_THRESHOLD_N
        )

        now = time.time()

        # --- Start timing when threshold first exceeded ---
        if force_exceeded:
            if self._force_exceeded_since is None:
                self._force_exceeded_since = now

            elapsed = now - self._force_exceeded_since

            if (
                    elapsed >= self.force_trigger_delay
                    and not self._force_safety_active
            ):
                self._force_safety_active = True

                warning = (
                    f"Safety stop: force exceeded "
                    f"{const.FORCE_SENSOR_SAFETY_THRESHOLD_N:.0f} N "
                    f"for {self.force_trigger_delay:.1f}s"
                )

                print(warning)
                self._set_pressure_pid_active(False)
                self.movement_algorithm.move_away_from_head()

                self.objective = RobotObjective.NONE
                self.send_objective_to_neuronavigation()

                return warning

        else:
            # Reset timer if force returns to safe range
            self._force_exceeded_since = None

            if self._force_safety_active:
                print("Force back within safe limits. Safety released.")
                self._force_safety_active = False

        return None

    def reconnect_to_robot(self):
        print("Trying to reconnect to robot...")
        success = self.robot.connect()
        if success:
            print("Reconnected to robot")
            self.robot_state_controller.notify_recovery()
        else:
            print("Error: Could not reconnect to robot")

        return success

    def on_check_connection_robot(self, data):

        topic = "Robot to Neuronavigation: Robot connection status"
        data = {"data": self.status_connection}
        self.remote_control.send_message(topic, data)

    def setup_sensors(self):
        """
        Configures or re-configures sensors based on self.config.
        Handles enabling/disabling pressure and force sensors dynamically.
        """
        use_pressure = self.config.get("use_pressure_sensor", False)
        use_force = self.config.get("use_force_sensor", False)
        if not use_pressure:
            self._set_pressure_pid_active(False)

        # --- Pressure Sensor Management ---
        if use_pressure:
            if not isinstance(self.pressure_sensor, BufferedPressureSensorReader):
                print("Enabling Pressure Sensor...")
                self.pressure_sensor = BufferedPressureSensorReader(
                    self.config, 
                    115200, 
                    buffer_size=100, 
                    sample_interval=self.config.get("pressure_sample_interval", 0.05)
                )
        else:
            if isinstance(self.pressure_sensor, BufferedPressureSensorReader):
                print("Disabling Pressure Sensor...")
                self.pressure_sensor.stop()
            self.pressure_sensor = None

        # --- Force/Torque Sensor Management ---
        if use_force:
            if self.robot is not None:
                if not isinstance(self.force_sensor, BufferedForceTorqueSensor):
                    print("Enabling Force/Torque Sensor...")
                    self.force_sensor = BufferedForceTorqueSensor(
                        self.config, self.robot, buffer_size=100
                    )
            else:
                # If robot is not connected yet, we can't fully instantiate the FLT sensor.
                self.force_sensor = None
        else:
            self.force_sensor = None

        if self.config["movement_algorithm"] == "directly_PID":
            self.pid_group.reconfigure(
            # Force sensor is safety-only; PID uses pressure feedback.
            use_force=False,
            use_pressure=self.pressure_pid_active,
            robot_type=self.config.get("robot")
            )

    def handle_objective_track_target(self):
        # If target has not been received, return early.
        if not self.target_set:
            return False, ""

        # Check that the state variables are available.
        if self.head_center is None:
            print("Error: Could not compute the head center")
            return False, ""

        if self.head_pose_in_robot_space is None:
            print("Error: Could not compute the head pose in robot space")
            return False, ""

        if self.tracker.m_tracker_to_robot is None:
            print("Error: Transformation matrix from tracker to robot is not available")
            return False, ""

        if not self.tracker.head_visible or not self.tracker.coil_visible:
            print("Warning: Head marker is not visible")

        if self.process_tracker.is_head_moving_too_fast(
            self.head_pose_in_robot_space, self._filtered_tracker_at
        ):
            if not self._head_motion_paused:
                self._head_motion_paused = self.stop_robot()
                self.movement_algorithm.reset_state()
            return True, HEAD_MOTION_WARNING

        if self._head_motion_paused:
            # Resume on a fresh displacement, without PID error accumulated during the stop.
            self._head_motion_paused = False
            self._reset_displacement_feedback()
            self.pid_group.clear()
            return True, ""

        # Check if the target is outside the working space. If so, return early.
        if not self.target_pose_in_robot_space_estimated_from_displacement:
            return True, ""
        working_space_radius = self.robot_config["working_space_radius"]
        normalized_distance_to_target = np.linalg.norm(
            self.target_pose_in_robot_space_estimated_from_displacement[:3]
        )
        if normalized_distance_to_target >= working_space_radius:
            warning = f"Warning: Head is too far from the robot basis. Distance: {normalized_distance_to_target:.2f}"
            print(warning)
            return True, warning

        # Check if the robot is ready to move.
        if self.robot_state_controller.get_state() != RobotState.READY:

            # Return True even if the robot is not ready to move; the return value is used to indicate
            # that the robot is generally in a good state.
            return True, ""

        # Check if enough time has passed since the last tuning.
        tuning_interval = self.config["tuning_interval"]
        if tuning_interval is not None:
            is_time_to_tune = (
                self.last_tuning_time is not None
                and time.time() - self.last_tuning_time > tuning_interval
            )
        else:
            is_time_to_tune = False

        # Pressure controls only Z. Keep tracking lateral and angular errors at the target.
        if (
            self.config["movement_algorithm"] == "directly_PID"
            and self.config["use_pressure_sensor"]
            and (self.pressure_pid_active or self._pressure_pid_done_for_current_target)
        ):
            can_pause = False
        elif self.pressure_pid_active and self.pressure_sensor is not None:
            can_pause = self.pressure_sensor.is_force_near_setpoint(
                self.pid_group.get_force_setpoint()
            )
        else:
            can_pause = True

        if self.target_reached and not is_time_to_tune and can_pause:
            if not self.robot.pause_tracking():
                self.stop_robot()
                return False, "Could not pause robot tracking"
            # A paused PID skips the approach completion check in move_decision.
            if self.config["movement_algorithm"] == "directly_PID":
                self.movement_algorithm.reset_state()
            return True, ""

        self.last_tuning_time = time.time()

        # Check if the displacement to the target is available.
        if self.displacement_to_target is None:
            print("Error: Displacement to target is not available")

            # Even though a recent displacement should be always available, it turns out that the 0.3 second time limit
            # is quite strict. Hence, interpret the lack of displacement as a "good state".
            return True, ""

        # Ensure that the displacement to target has been updated recently.
        if self.last_displacement_update_time is None:
            self.last_displacement_update_time = time.monotonic()
        if time.monotonic() > self.last_displacement_update_time + 0.3:
            print("Error: No displacement update received for 0.3 seconds")
            self.displacement_to_target = None
            return True, ""

        # Move the robot.
        self.print_every(
            1.0,
            "last_displacement_print_time",
            "Displacement to target:",
            np.array(self.displacement_to_target),
        )
        target_pose = self.target_pose_in_robot_space_estimated_from_displacement
        robot_pose = self.robot_pose_storage.GetRobotPose()
        start_ascent = (
            self.config["movement_algorithm"] == "directly_PID"
            and self.config["use_pressure_sensor"]
            and self.movement_algorithm.should_start_ascent(self.displacement_to_target, robot_pose)
        )
        if self._pressure_contact_lost and not start_ascent:
            self._reactivate_pressure_pid("insufficient pressure")
            self._pressure_recovery_started_at = time.monotonic()
            self._pressure_recovery_origin = np.array(robot_pose[:3], dtype=float)
            return True, ""

        if self._pressure_recovery_started_at is not None and not start_ascent:
            target_xyz = np.asarray(target_pose[:3], dtype=float)
            if (
                not np.isfinite(target_xyz).all()
                or np.linalg.norm(target_xyz - self._pressure_recovery_origin) > const.PRESSURE_RECOVERY_MAX_TRAVEL_MM
            ):
                warning = self._stop_pressure_tracking("Contact recovery command exceeds travel limit; tracking stopped.")
                return False, warning
            # Only the PID correction has been checked against the recovery travel limit.
            success = self.movement_algorithm.tune(target_pose)
        else:
            success, normalize_force_sensor = self.movement_algorithm.move_decision(
                displacement_to_target=self.displacement_to_target,
                target_pose_in_robot_space_estimated_from_head_pose=self.target_pose_in_robot_space_estimated_from_head_pose,
                target_pose_in_robot_space_estimated_from_displacement=target_pose,
                robot_pose=robot_pose,
                head_center=self.head_center,
            )
            if success and start_ascent:
                # The retreat intentionally breaks contact. Approach with a fresh pressure cycle.
                self._reset_pressure_recovery()
                self._pressure_pid_done_for_current_target = False
                if self.pressure_pid_active:
                    self.pressure_sensor.clear_buffer()
                    self.pid_group.clear()
                else:
                    self._set_pressure_pid_active(True)

        if not success:
            if start_ascent:
                self.movement_algorithm.reset_state()
            if not self.robot.pause_tracking():
                self.stop_robot()
            warning = "Error: Could not move the robot"
            print(warning)

            if self.robot.is_error_state():
                print("Error: Robot is in error state")

            return False, warning

        if (
            self.config["use_pressure_sensor"]
            and self.pressure_sensor is not None
            and not self.pressure_sensor.ready
        ):
            warning = "Error: Pressure force sensor is not connected."
            print(warning)
            return False, warning

        # Set the robot state to "start moving" if the movement was successful and the dwell_time is different from zero.
        if success:
            self.robot_state_controller.set_state_to_start_moving()

        return success, ""

    # Handle the movement away from the head.

    def handle_objective_move_away_from_head(self):
        # If the robot is not moving or starting to move, and we are in a state of moving away from the head, the movement is finished.
        if (
            self.moving_away_from_head
            and self.robot_state_controller.get_state()
            not in (RobotState.MOVING, RobotState.START_MOVING)
        ):

            print("Finished movement away from head")

            self.moving_away_from_head = False
            self.objective = RobotObjective.NONE

            self.send_objective_to_neuronavigation()
            self._set_pressure_pid_active(False)

            return True

        # If the robot is already moving away from the head, return early.
        if self.moving_away_from_head:
            return True

        # If robot is still performing the previous movement, first stop that.
        if self.robot_state_controller.get_state() in (
            RobotState.MOVING,
            RobotState.START_MOVING,
        ):
            success = self.stop_robot()
            return success

        # If robot is not ready (e.g., it is still stopping the previous movement), return early.
        if self.robot_state_controller.get_state() != RobotState.READY:
            return True

        # Otherwise, initiate the movement away from the head.
        print("Initiating movement away from head")

        success = self.movement_algorithm.move_away_from_head()

        # Store the state of the movement in the state variable.
        self.moving_away_from_head = success

        if success:
            # An intentional retreat ends contact even if the next approach uses the same target.
            self._pressure_pid_done_for_current_target = False
            self.robot_state_controller.set_state_to_start_moving()

        return success

    def handle_objective_none(self):
        if self.robot_state_controller.get_state() != RobotState.MOVING:
            return self.robot.pause_tracking() or self.stop_robot()

        print("No objective set, stopping the robot")

        self.moving_away_from_head = False

        success = self.stop_robot()
        return success

    # Update the state variables.

    def update_state_variables(self):
        """
        Updates the following state variables:

        - head_pose_in_tracker_space_filtered
        - head_pose_in_robot_space
        - head_center
        - target_pose_in_robot_space_estimated_from_head_pose
        - target_pose_in_robot_space_estimated_from_displacement

        If they cannot be computed, set the corresponding state variable to None.

        TODO: For now, store them in RobotControl object, but there would ideally be a better place for them.
        """
        if self.tracker.head_pose is None:
            self.head_pose_in_tracker_space_filtered = None
            self.head_pose_in_robot_space = None
            self.head_center = None
            self.target_pose_in_robot_space_estimated_from_head_pose = None
            self.target_pose_in_robot_space_estimated_from_displacement = None

            return

        if self._filtered_tracker_at is None or self._tracker_received_at > self._filtered_tracker_at:
            self._filtered_tracker_at = self._tracker_received_at
            self.head_pose_in_tracker_space_filtered = self.process_tracker.kalman_filter(
                self.tracker.head_pose
            )
        head_pose_in_tracker_space_filtered = self.head_pose_in_tracker_space_filtered

        if self.tracker.m_tracker_to_robot is not None:
            head_pose_in_robot_space = self.tracker.transform_pose_to_robot_space(
                head_pose_in_tracker_space_filtered
            )
        else:
            # XXX: This doesn't seem correct: if the transformation to robot space is not available, we should not
            #   claim that the head pose in tracker space is in robot space and use it as such.
            head_pose_in_robot_space = head_pose_in_tracker_space_filtered

        # Compute the head center in robot space.
        head_center = self.process_tracker.estimate_head_center_in_robot_space(
            self.tracker.m_tracker_to_robot, head_pose_in_tracker_space_filtered
        )

        # Compute the target pose in robot space using the displacement to the target.
        target_pose_in_robot_space_estimated_from_displacement = (
            self.compute_target_in_robot_space()
        )

        # Update the state variables.
        self.head_center = head_center
        self.head_pose_in_robot_space = head_pose_in_robot_space
        self.target_pose_in_robot_space_estimated_from_displacement = (
            target_pose_in_robot_space_estimated_from_displacement
        )

        # Compute the target pose in robot space using the head pose.
        if self.m_target_to_head is None:
            self.target_pose_in_robot_space_estimated_from_head_pose = None
            return

        self.target_pose_in_robot_space_estimated_from_head_pose = (
            robot_process.compute_head_move_compensation(
                head_pose_in_robot_space, self.m_target_to_head
            )
        )

        self.feedback_pressure_sensor = (
            self.get_pressure_sensor_values()
            if self.config["use_pressure_sensor"]
            else None
        )

    def update_navigation_variables(self, warning):
        now = time.time()
        if warning:
            # New warning → store and timestamp it
            if warning != self.active_warning or warning != self.last_warning:
                self.active_warning = warning
                self.warning_timestamp = now
                print(warning)
                self.send_warning_to_neuronavigation(warning)
        elif self.active_warning and (
            self.active_warning == HEAD_MOTION_WARNING
            or now - self.warning_timestamp > self.warning_duration
        ):
            self.send_warning_to_neuronavigation("")
            self.active_warning = None
        if self.config["use_pressure_sensor"]:
            self.send_force_sensor_data_to_neuronavigation(self.feedback_pressure_sensor)
            if (
                self.objective == RobotObjective.TRACK_TARGET
                and self.pressure_pid_active
                and not self._head_motion_paused
            ):
                self.send_force_stability_to_neuronavigation(self.z_offset)

    def update(self):
        """Advance hardware status and motion; pending commands block new movements."""
        # Check if the robot is connected.
        if not self.robot.is_connected():
            if self.remote_control and self.remote_control.peek_command() is not None:
                return True
            print("Error: Robot is not connected")

            success = self.reconnect_to_robot()
            if not success:
                return False

        # State transitions and stop retries must progress even with commands pending.
        previous_rejection = self.robot_state_controller.operation_rejection()
        self.robot_state_controller.update()
        rejection = self.robot_state_controller.operation_rejection()
        if rejection:
            if self.objective != RobotObjective.NONE:
                self.on_set_objective({"objective": RobotObjective.NONE.value})
            self.update_navigation_variables(rejection)
            return True
        if previous_rejection and self.active_warning == previous_rejection:
            self.send_warning_to_neuronavigation("")
            self.active_warning = None
        if self.remote_control and self.remote_control.peek_command() is not None:
            return True

        if not self.update_robot_pose():
            self.on_stop({
                "objective": RobotObjective.NONE.value,
                "reason": "Robot pose is unavailable; stopping robot",
            })
            return False

        if self.config["use_force_sensor"] and self.force_sensor is not None:
            self.force_sensor.update_force_buffer()
        # Calibrate force baseline
        self._calibrate_force_sensor_before_motion()
        if self.remote_control and self.remote_control.peek_command() is not None:
            return True
        # Force sensor acts only as a safety feature: stop and move up if any axis exceeds threshold.
        safety_warning = self._handle_force_sensor_safety()
        warning = self._update_pressure_contact()

        if self.check_navigation_safety():
            return True
        if self.remote_control and self.objective == RobotObjective.TRACK_TARGET:
            now = time.monotonic()
            if (
                self.remote_control.get_time_since_last_tracker_update() > const.MAX_NAVIGATION_UPDATE_GAP_SECONDS
                or (
                    self.last_displacement_update_time is not None
                    and now - self.last_displacement_update_time > 0.3
                )
            ):
                self.remote_control.request_stop("Navigation data is too old")
                return True

        self.update_displacement_to_target()
        self.update_state_variables()
        if self.remote_control and self.remote_control.peek_command() is not None:
            return True

        if self.objective == RobotObjective.NONE:
            success = self.handle_objective_none()

        elif self.objective == RobotObjective.TRACK_TARGET:
            success, warning = self.handle_objective_track_target()

        elif self.objective == RobotObjective.MOVE_AWAY_FROM_HEAD:
            success = self.handle_objective_move_away_from_head()

        if self._force_safety_active:
            warning = safety_warning

        self.update_navigation_variables(warning)

        return success

    def send_config(self, data):
        self.remote_control.send_message(
                    "Robot to Neuronavigation: Initial config",
                    {"config": self.config},
                )
    
    def set_config(self, data: dict):
        """
        Update runtime configuration parameters from neuronavigation.
        Only keys already present in the config dictionary can be updated.
        Automatically casts values to the correct type.
        """

        # Allowed editable config keys
        editable_keys = set(self.config.keys())

        changed = {}

        for key, new_value in data.items():
            if key not in editable_keys:
                print(f"[Config] Ignoring unknown config parameter: {key}")
                continue

            old_value = self.config[key]

            # --- Convert types dynamically ---
            if isinstance(old_value, bool):
                new_value = str(new_value).lower() == "true"

            elif isinstance(old_value, int):
                new_value = int(new_value)

            elif isinstance(old_value, float):
                new_value = float(new_value)

            elif new_value == "" and old_value is None:
                new_value = None

            # Assign new value
            self.config[key] = new_value
            changed[key] = (old_value, new_value)

        # Print changes
        if changed:
            self.setup_sensors()
            print(f"{Color.BOLD}Updated configuration parameters:{Color.END}")
            for key, (old, new) in changed.items():
                print(f" - {key}: {old} → {Color.BOLD}{new}{Color.END}")
        else:
            print("[Config] No valid configuration parameters updated.")
    
    def update_pid_values(self, pids_factors: dict):
        if "translations" in pids_factors and "rotations" in pids_factors:
            self.pid_group.update_pid_factors(pids_factors["translations"], pids_factors["rotations"])
    
    def send_pid_factors(self, data):
        self.remote_control.send_message(
                "Robot to Dashboard: PID factors",
                {"pid_factors": self.pid_group.get_pid_factors()})

    def on_clean_errors(self, data):
        if self.robot:
            self.on_set_objective({"objective": RobotObjective.NONE.value})
            success = self.robot.clean_errors()
            if success is not False:
                self.robot_state_controller.notify_recovery()
            return success
        return False
