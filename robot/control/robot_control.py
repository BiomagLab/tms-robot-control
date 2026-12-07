import time
from collections import deque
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
from robot.control.algorithms.directly_PID import DirectlyPIDAlgorithm
from robot.control.algorithms.directly_upward import DirectlyUpwardAlgorithm
from robot.control.algorithms.radially_outward import RadiallyOutwardAlgorithm
from robot.control.coil_geometry import CoilCollisionTracker
from robot.control.collision_avoidance import (
    CollisionAvoidanceController,
    CollisionStage,
    RepulsionConfig,
)
from robot.control.color import Color
from robot.control.PID import PIDControllerGroup
from robot.control.robot_state_controller import RobotState, RobotStateController
from robot.sensors.force_and_torque_sensor import BufferedForceTorqueSensor
from robot.sensors.pressure_sensor import BufferedPressureSensorReader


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
        self.displacement_to_target_history = []
        self.last_displacement_print_time = time.time()

        self.feedback_pressure_sensor = None
        self.z_offset = 0

        # Pressure-guided PID should be enabled only for the "current target acquisition"
        # phase (new target -> stabilize -> send z_offset). Keep it off by default.
        self.pressure_pid_active = False
        self._pressure_pid_done_for_current_target = False
        # Raw 4x4 target matrix most recently received from neuronavigation (in its own space).
        # Used to distinguish a true new target from a refinement update (often only Z changes).
        self._last_nav_target_matrix = None
        # Initialize PID controllers
        self.pid_group = PIDControllerGroup(
            # Force sensor is safety-only; PID uses pressure feedback.
            use_force=False, use_pressure=self.pressure_pid_active, robot_type=self.config["robot"],
        )
        self.collision_avoidance = CollisionAvoidanceController(
            RepulsionConfig(**const.COLLISION_AVOIDANCE_CONFIG)
        )
        self.collision_tracker = CoilCollisionTracker(self.collision_avoidance)
        self._last_collision_command_time = time.monotonic()
        self._collision_safety_active = False
        self._collision_stop_commanded = False
        self._collision_repulsion_active = False
        self._collision_warning = None
        self._last_collision_status_time = 0.0

        self.force_sensor = None
        self.pressure_sensor = None
        self.setup_sensors()

        self.robot_coord_matrix_list = np.zeros((4, 4))[np.newaxis]
        self.coord_coil_matrix_list = np.zeros((4, 4))[np.newaxis]

        self.last_displacement_update_time = None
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

    def _reset_force_sensor_calibration(self):
        if isinstance(self.force_sensor, BufferedForceTorqueSensor):
            self.force_sensor.clear_calibration()

    def print_every(self, seconds, attr_name, *args):
        now = time.time()
        if now - getattr(self, attr_name) >= seconds:
            print(*args)
            setattr(self, attr_name, now)

    def on_robot_connection(self, data):
        robot_ip = data["robot_IP"]
        self.connect_to_robot(robot_ip)

    def on_set_freedrive(self, data):
        set = data["set"]
        if set is True:
            self.robot.enable_free_drive()
        else:
            self.robot.disable_free_drive()

    def on_set_pressure_set_point(self, data):
        pressure = data["pressure"]
        self.pid_group.set_force_setpoint(pressure)

        # Recalculate stability with the new setpoint
        self._pressure_pid_done_for_current_target = False
        self._set_pressure_pid_active(True)
        if hasattr(self, "pressure_sensor") and self.pressure_sensor:
            self.pressure_sensor.buffer.clear()

    def on_set_tracker_fiducials(self, data):
        # TODO: This shouldn't call the constructor again but instead a separate reset method.
        self.process_tracker.__init__(robot_config=self.robot_config)

        # Set tracker fiducials.
        self.tracker_fiducials = np.array(data["tracker_fiducials"])
        self.process_tracker.SetTrackerFiducials(self.tracker_fiducials)

        print("Tracker fiducials set")

    def on_set_target(self, data):
        if not self.robot:
            print("ERROR: Attempting to set target, but robot not initialized.")
            return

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
            self._pressure_pid_done_for_current_target = False
        else:
            print("Target updated (refinement), not restarting pressure-guided PID cycle.")

        self.m_target_to_head = (
            self.process_tracker.compute_transformation_target_to_head(
                self.tracker, target
            )
        )

        # Reset the state of the movement algorithm to ensure that the next movement starts from a known, well-defined state.
        self.movement_algorithm.reset_state()

        if self.config.get("movement_algorithm") == "directly_PID":
            self._set_pressure_pid_active(not self._pressure_pid_done_for_current_target)
            self.pid_group.clear()

        print("Target set" if not is_refinement_update else "Target updated")

    def on_unset_target(self, data):
        self.target_set = False
        self._reset_force_sensor_calibration()

        # Reset the objective if the target is unset.
        self.objective = RobotObjective.NONE
        self.send_objective_to_neuronavigation()
        self._set_pressure_pid_active(False)
        self._pressure_pid_done_for_current_target = False

        self.m_target_to_head = None

        print("Target unset")

    def on_update_tracker_poses(self, data):
        if len(data) > 1:
            poses = data["poses"]
            visibilities = data["visibilities"]
            self._update_collision_from_tracker_poses(
                poses, visibilities, data.get("_received_at", time.monotonic())
            )
            self.tracker.SetCoordinates(
                np.vstack([poses[0], poses[1], poses[self.coil_index]]), [visibilities[0], visibilities[1], visibilities[self.coil_index]]
            )

    def on_set_coil_index(self, data):
        coil_index = data["coil_idx"]
        try:
            self.collision_tracker.set_coil_index(coil_index)
        except (TypeError, ValueError) as error:
            print(f"Invalid coil index: {error}")
            return False
        self.coil_index = coil_index
        return True

    def on_create_point(self, data):
        if self.create_calibration_point():
            if self.connection:
                self.connection.robot_pose_collected(success=True)
            if self.remote_control:
                topic = "Robot to Neuronavigation: Coordinates for the robot transformation matrix collected"
                data = {}
                self.remote_control.send_message(topic, data)

    def on_reset_robot_matrix(self, data):
        self.robot_coord_matrix_list = np.zeros((4, 4))[np.newaxis]
        self.coord_coil_matrix_list = np.zeros((4, 4))[np.newaxis]
        self.tracker_coordinates = []
        self.robot_coordinates = []
        self.matrix_tracker_to_robot = []

    def on_robot_matrix_estimation(self, data=None):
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
        self.objective = RobotObjective(objective)

        print("")
        print("{}Objective: {}{}".format(Color.BOLD, self.objective.name, Color.END))
        print("")

        # If the target has already been reached and the objective is to track the target, notify the user.
        if self.target_reached and self.objective == RobotObjective.TRACK_TARGET:
            print("Target already reached, not initiating movement.")
            print("")

        # Reset state of the movement algorithm. This is done because we want to ensure that the movement algorithm starts from a
        # known, well-defined state when the objective changes.
        self.movement_algorithm.reset_state()
        self._reset_force_sensor_calibration()
        if self.config.get("movement_algorithm") == "directly_PID":
            # Only enable pressure-guided PID during the acquisition cycle for a fresh
            # target. Once a stable z_offset has been sent, keep it off until a new
            # target arrives.
            if self.objective == RobotObjective.TRACK_TARGET and not self._pressure_pid_done_for_current_target:
                self._set_pressure_pid_active(True)
            else:
                self._set_pressure_pid_active(False)
            self.pid_group.clear()

        # Send the objective back to neuronavigation. This is a form of acknowledgment; it is used to update the robot-related
        # buttons in neuronavigation to reflect the current state of the robot.
        self.send_objective_to_neuronavigation()

    def compute_target_in_robot_space(self):
        # If the displacement to the target is not available, return early.
        if self.displacement_to_target is None:
            return None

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
        a, b, g = np.radians(self.displacement_to_target[3:])

        # XXX: The order of axis rotations in the displacement received from neuronavigation is: rx, ry, rz in a rotating frame ('rxyz').
        #   Hence, use that when generating the rotation matrix, even though 'sxyz' (equivalent to 'rzyx') is the convention used in the
        #   rest of the code.
        r_ref = tr.euler_matrix(a, b, g, axes="rxyz")
        t_ref = tr.translation_matrix(self.displacement_to_target[:3])

        # XXX: First rotate, then translate. This is done because displacement received from neuronavigation uses that order.
        m_offset = tr.multiply_matrices(r_ref, t_ref)

        m_final = m_robot @ m_offset
        translation, angles_as_deg = robot_process.transformation_matrix_to_coordinates(
            m_final, axes="sxyz"
        )

        return list(translation) + list(angles_as_deg)

    def check_displacement_validity_and_stuck(self, displacement):    
        self.last_displacement_update_time = time.time()

        self.displacement_to_target_history.append(displacement.copy())
        if len(self.displacement_to_target_history) >= 20:
            if all(
                x == self.displacement_to_target_history[0]
                for x in self.displacement_to_target_history
            ):
                self.stop_robot()
                self.objective = RobotObjective.NONE
                self.send_objective_to_neuronavigation()
                self._set_pressure_pid_active(False)
                print(
                    "ERROR: Same coordinates from Neuronavigator. Please check if the tracker device is connected."
                )
            del self.displacement_to_target_history[0]
        
        # === STUCK DETECTION LOGIC ===
        if self.objective == RobotObjective.TRACK_TARGET:
            # Compute displacement magnitude
            displacement_vector = np.array(self.displacement_to_target[:3])  # translation part only
            displacement_magnitude = np.linalg.norm(displacement_vector)

            # Track recent displacement magnitudes
            if not hasattr(self, "displacement_magnitude_history"):
                self.displacement_magnitude_history = deque(maxlen=20)

            self.displacement_magnitude_history.append(displacement_magnitude)

            if len(self.displacement_magnitude_history) >= self.displacement_magnitude_history.maxlen:
                std_dev = np.std(self.displacement_magnitude_history)
                avg_magnitude = np.mean(self.displacement_magnitude_history)

                STUCK_STD_THRESHOLD = 0.1        # How little movement over time is considered "stuck"
                MIN_MOVEMENT_THRESHOLD = 10.0     # Don’t trigger if displacement is already near target

                if avg_magnitude > MIN_MOVEMENT_THRESHOLD and std_dev < STUCK_STD_THRESHOLD:
                    print("[!] Displacement magnitude not changing.")
                    #self.stop_robot()
                    #self.objective = RobotObjective.NONE
                    #self.send_objective_to_neuronavigation()
                    # print("ERROR: Robot seems stuck — displacement is not changing over time.")

    def on_update_displacement_to_target(self, data):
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
        displacement = data["displacement"]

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

        translation, angles_as_deg = self.on_coil_to_robot_alignment(displacement)
        # Update PID controllers
        if self.config.get("movement_algorithm") == "directly_PID":
            pressure_feedback = (
                self.feedback_pressure_sensor if self.pressure_pid_active else None
            )
            self.pid_group.update_translation(translation, pressure_feedback)
            self.pid_group.update_rotation(angles_as_deg)
            self.z_offset = translation[2]
            translation, angles_as_deg = self.pid_group.get_outputs()

        self.displacement_to_target = list(translation) + list(angles_as_deg)

        if self.config["verbose"] and self.last_displacement_update_time is not None:
            print(
                "Displacement received: {} (time since last: {:.2f} s)".format(
                    ", ".join(
                        ["{:.2f}".format(x) for x in self.displacement_to_target]
                    ),
                    time.time() - self.last_displacement_update_time,
                )
            )

        self.check_displacement_validity_and_stuck(displacement)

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

    def send_collision_status_to_neuronavigation(self):
        if not self.remote_control:
            return
        now = time.monotonic()
        if now - self._last_collision_status_time < 0.1:
            return
        status = self.collision_avoidance.get_status()
        if status["distance_mm"] is None:
            return
        self.remote_control.send_message(
            "Robot to Neuronavigation: Update coil collision status",
            status,
        )
        self._last_collision_status_time = now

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
        # displacement_to_target = [x, y, z, rx, ry, rz]
        # Return early if any components (except Z) are within threshold
        if self.displacement_to_target is not None:
            if any(abs(self.displacement_to_target[i]) > 2 for i in [0, 1, 3, 4, 5]):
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

            self.stop_robot()

            self.objective = RobotObjective.NONE
            self.send_objective_to_neuronavigation()
            self._set_pressure_pid_active(False)

    def stop_robot(self):
        success = self.robot.stop_robot()
        if success:
            self.robot_state_controller.set_state_to_stopping()
        else:
            print("Error: Could not stop the robot")

        return success

    def update_robot_pose(self):
        success, robot_pose = self.robot.get_pose()

        # Only update the robot pose if the robot pose could be read.
        if success:
            self.robot_pose_storage.SetRobotPose(robot_pose)

    def create_calibration_point(self):
        coil_visible = self.tracker.coil_visible
        coil_pose = self.tracker.coil_pose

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
        if not np.isnan(pressure):
            return pressure
        return None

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
            self.pressure_pid_active = False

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

        # Check if head is visible.
        if (
            self.head_pose_in_robot_space is None
            or not self.tracker.head_visible
            or not self.tracker.coil_visible
        ):
            if self.config["stop_robot_if_head_not_visible"]:
                warning = "Warning: Head or coil marker is not visible"
                print(warning)

                # Stop the robot. This is done because if the head marker is not visible, we cannot trust that the ongoing
                # movement does not collide with the head.
                self.stop_robot()

                # Reset the state of the movement algorithm. This is done because the movement algorithm may have trouble
                # resuming the state after the robot is stopped - this is the case for 'directly upward' algorithm - hence,
                # it's better to continue from a known, well-defined state.
                self.movement_algorithm.reset_state()

                return True, warning

            print("Warning: Head marker is not visible")

        # Check that the head is not moving too fast.
        if self.process_tracker.is_head_moving_too_fast(self.head_pose_in_robot_space):
            warning = "Warning: Head is moving too fast"
            print(warning)
            # Stop the robot. This is done because if the head is moving too fast, we cannot trust that the ongoing
            # movement does not collide with the head.
            self.stop_robot()

            # Reset the state of the movement algorithm. This is done because the movement algorithm may have trouble
            # resuming the state after the robot is stopped - this is the case for 'directly upward' algorithm - hence,
            # it's better to continue from a known, well-defined state.
            self.movement_algorithm.reset_state()

            return True, warning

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

        # Determine if pressure feedback is either not available or within acceptable range.
        if self.pressure_pid_active and self.pressure_sensor is not None:
            force_ok = self.pressure_sensor.is_force_near_setpoint(
                self.pid_group.get_force_setpoint()
            )
        else:
            force_ok = True

        # Check if the robot is already in the target position and not enough time has passed since the last tuning.
        if self.target_reached and not is_time_to_tune and force_ok:
            # Return True if the robot is already in the target position; the return value is used to indicate
            # that the robot is in a good state.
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
            self.last_displacement_update_time = time.time()
        if time.time() > self.last_displacement_update_time + 0.3:
            print("Error: No displacement update received for 0.3 seconds")
            self.displacement_to_target = None
            return True, ""

        robot_pose = self.robot_pose_storage.GetRobotPose()

        # Move the robot.
        self.print_every(
            1.0,
            "last_displacement_print_time",
            "Moving the robot based on the displacement:",
            np.array(self.displacement_to_target),
        )
        success, normalize_force_sensor = self.movement_algorithm.move_decision(
            displacement_to_target=self.displacement_to_target,
            target_pose_in_robot_space_estimated_from_head_pose=self.target_pose_in_robot_space_estimated_from_head_pose,
            target_pose_in_robot_space_estimated_from_displacement=self.target_pose_in_robot_space_estimated_from_displacement,
            robot_pose=robot_pose,
            head_center=self.head_center,
        )

        if not success:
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
            self.robot_state_controller.set_state_to_start_moving()

        return success

    def handle_objective_none(self):
        if self.robot_state_controller.get_state() != RobotState.MOVING:
            return True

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

        head_pose_in_tracker_space_filtered = self.process_tracker.kalman_filter(
            self.tracker.head_pose
        )

        if self.config["use_force_sensor"] and self.force_sensor is not None:
            self.force_sensor.update_force_buffer()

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
        self.head_pose_in_tracker_space_filtered = head_pose_in_tracker_space_filtered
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

        # Continuous check: if stability was reached, but force spikes beyond a threshold,
        # reactivate the PID to retreat and recalculate stability.
        if self._pressure_pid_done_for_current_target and self.feedback_pressure_sensor is not None:
            if self.pid_group:
                setpoint = self.pid_group.get_force_setpoint()
                spike_multiplier = self.config.get("force_spike_threshold_multiplier", 1.4)
                if setpoint is not None and self.feedback_pressure_sensor <= spike_multiplier * setpoint:
                    print(f"[!] Force spike detected ({self.feedback_pressure_sensor:.2f} <= {spike_multiplier} * {setpoint:.2f}). Reactivating pressure PID to retreat.")
                    self._pressure_pid_done_for_current_target = False
                    self._set_pressure_pid_active(True)
                    if self.pressure_sensor:
                        self.pressure_sensor.buffer.clear()

    def update_navigation_variables(self, warning):
        now = time.time()
        if warning:
            # New warning → store and timestamp it
            if warning != self.active_warning:
                self.active_warning = warning
                self.warning_timestamp = now
                print(warning)
                self.send_warning_to_neuronavigation(warning)
        else:
            # No new warning → keep showing existing one until timeout
            if self.active_warning and (now - self.warning_timestamp) > self.warning_duration:
                self.send_warning_to_neuronavigation("")
                self.active_warning = None
        if self.config["use_pressure_sensor"]:
            self.send_force_sensor_data_to_neuronavigation(self.feedback_pressure_sensor)
            if self.objective == RobotObjective.TRACK_TARGET and self.pressure_pid_active:
                self.send_force_stability_to_neuronavigation(self.z_offset)

    def update(self):
        # Check if the robot is connected.
        if not self.robot.is_connected():
            print("Error: Robot is not connected")

            success = self.reconnect_to_robot()
            if not success:
                return False

        # Update the robot pose.
        self.update_robot_pose()

        # Update the robot state.
        self.robot_state_controller.update()

        self.update_state_variables()

        warning = None

        collision_warning = self._enforce_collision_stop()
        if collision_warning:
            self.update_navigation_variables(collision_warning)
            return True

        # Calibrate force baseline
        self._calibrate_force_sensor_before_motion()
        # Force sensor acts only as a safety feature: stop and move up if any axis exceeds threshold.
        safety_warning = self._handle_force_sensor_safety()

        collision_repulsion_warning = self._apply_collision_repulsion()
        if collision_repulsion_warning:
            self.update_navigation_variables(collision_repulsion_warning)
            return True

        if self.objective == RobotObjective.NONE:
            success = self.handle_objective_none()

        elif self.objective == RobotObjective.TRACK_TARGET:
            # Check update rate
            if self.remote_control.get_time_since_last_update() > const.MAX_NAVIGATION_UPDATE_GAP_SECONDS:
                warning = "Navigation updates too slow or stopped — stopping robot!"
                print(warning)
                success = self.handle_objective_none()
            else:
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
            self.robot.clean_errors()

    def _update_collision_from_tracker_poses(self, poses, visibilities, timestamp):
        try:
            result = self.collision_tracker.update_from_tracker_poses(
                poses,
                visibilities,
                self.matrix_tracker_to_robot,
                lambda: self.process_tracker.head_center_from_tracker_poses(
                    poses, visibilities, self.matrix_tracker_to_robot
                ),
                timestamp,
            )
        except (IndexError, TypeError, ValueError, RuntimeError) as error:
            self._stop_on_collision_error(error)
            return False

        if result is None:
            return False
        stage, distance = result
        if stage is CollisionStage.STOP:
            self._activate_collision_stop(f"Coil collision stop at {distance:.2f} mm")
        elif not self.collision_avoidance.stop_latched:
            self._clear_collision_stop()
        return True

    def _stop_on_collision_error(self, error):
        self.collision_avoidance.latch_stop()
        self._activate_collision_stop(f"Coil collision safety error: {error}")

    def on_set_collision_registrations(self, data):
        try:
            coil_index = data["coil_idx"]
            self.collision_tracker.set_registrations(
                data["registrations"], coil_index, **const.COIL_COLLISION_GEOMETRY_CONFIG
            )
        except (KeyError, TypeError, ValueError) as error:
            print(f"Invalid coil collision registrations: {error}")
            return False

        self.coil_index = coil_index
        print("Coil collision registrations set")
        return True

    def _compute_collision_command(self):
        now = time.monotonic()
        delta_time = now - self._last_collision_command_time
        self._last_collision_command_time = now
        return self.collision_avoidance.compute_command(delta_time)

    def _collision_stop_reason(self):
        if self.collision_avoidance.stop_latched:
            return "Coil collision emergency stop is latched"
        if not self.collision_avoidance.has_measurement:
            return "Coil collision measurement is unavailable"
        return "Coil collision measurements are stale"

    def _activate_collision_stop(self, reason):
        first_activation = not self._collision_safety_active
        self._collision_warning = reason
        self._collision_repulsion_active = False
        self._collision_safety_active = True
        if first_activation:
            print(reason)

        if self.robot is None or self._collision_stop_commanded:
            return

        self._collision_stop_commanded = self.stop_robot()

    def _clear_collision_stop(self):
        self._collision_safety_active = False
        self._collision_stop_commanded = False
        self._collision_warning = None

    def _enforce_collision_stop(self):
        if self.collision_avoidance.stop_requested():
            self._activate_collision_stop(self._collision_stop_reason())
            return self._collision_warning

        if self._collision_safety_active:
            self._clear_collision_stop()
        return None

    def _apply_collision_repulsion(self):
        command = self._compute_collision_command()
        if command.stop_requested:
            self._activate_collision_stop(self._collision_stop_reason())
            return self._collision_warning

        active_stages = (CollisionStage.APPROACH, CollisionStage.WORKING)
        if command.stage not in active_stages:
            self._collision_repulsion_active = False
            return None

        # With no automatic objective, do not unexpectedly move the robot or
        # compete with free-drive. The hard-stop watchdog remains active.
        if self.objective is RobotObjective.NONE:
            self._collision_repulsion_active = False
            return None

        state = self.robot_state_controller.get_state()
        if state not in (
            RobotState.READY,
            RobotState.START_MOVING,
            RobotState.MOVING,
        ):
            self._collision_repulsion_active = False
            return None

        robot_pose = self.robot_pose_storage.GetRobotPose()
        if robot_pose is None or len(robot_pose) < 6:
            self._stop_on_collision_error("Robot pose is unavailable")
            return self._collision_warning

        if not self._collision_repulsion_active:
            self.movement_algorithm.reset_state()
            self._collision_repulsion_active = True

        try:
            offset = self.collision_tracker.constrain_repulsion_offset(command.offset)
        except (TypeError, ValueError, RuntimeError) as error:
            self._stop_on_collision_error(error)
            return self._collision_warning

        target = np.asarray(robot_pose, dtype=float).copy()
        target[:3] += offset
        working_space_radius = self.robot_config["working_space_radius"]
        current_radius = np.linalg.norm(np.asarray(robot_pose, dtype=float)[:3])
        target_radius = np.linalg.norm(target[:3])
        if target_radius >= working_space_radius and target_radius >= current_radius:
            self._stop_on_collision_error(
                "Coil repulsion target is outside the robot working space"
            )
            return self._collision_warning
        speed_ratio = self.config["tuning_speed_ratio"]
        success = self.robot.dynamic_motion(target.tolist(), speed_ratio)
        if not success:
            self._stop_on_collision_error(
                "Robot rejected the coil repulsion movement"
            )
            return self._collision_warning

        self.robot_state_controller.set_state_to_start_moving()
        return f"Coil collision avoidance active ({command.stage.value})"
