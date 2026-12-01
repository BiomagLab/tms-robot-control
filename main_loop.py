#!/usr/bin/env python3
import asyncio
import math
import os
import sys
import time
from collections import deque
from dataclasses import dataclass
from threading import Event, Lock, Thread

import numpy as np
import socketio
from dotenv import load_dotenv

import robot.constants as const
from robot.control.color import Color
from robot.control.coordinates import CoordinateStallMonitor
from robot.control.robot_control import RobotControl, RobotObjective


@dataclass(frozen=True)
class ControlCommand:
    message: dict
    sequence: int
    state: dict


class RemoteControl:
    TRACKER_POSES_TOPIC = const.PUB_MESSAGES[const.FUNCTION_UPDATE_TRACKER_POSES]
    DISPLACEMENT_TOPIC = const.PUB_MESSAGES[const.FUNCTION_UPDATE_DISPLACEMENT_TO_TARGET]
    COIL_AT_TARGET_TOPIC = const.PUB_MESSAGES[const.FUNCTION_COIL_AT_TARGET]
    OBJECTIVE_TOPIC = const.PUB_MESSAGES[const.FUNCTION_SET_OBJECTIVE]
    NAVIGATION_TOPICS = (TRACKER_POSES_TOPIC, DISPLACEMENT_TOPIC, COIL_AT_TARGET_TOPIC)
    FEEDBACK_CONTEXT_TOPICS = tuple(const.PUB_MESSAGES[index] for index in (
        const.FUNCTION_SET_TARGET,
        const.FUNCTION_UNSET_TARGET,
        const.FUNCTION_SET_OBJECTIVE,
        const.FUNCTION_SET_COIL_INDEX,
        const.FUNCTION_SET_TRACKER_FIDUCIALS,
        const.FUNCTION_RESET_ROBOT_MATRIX,
        const.FUNCTION_ROBOT_MATRIX_ESTIMATION,
        const.FUNCTION_SET_ROBOT_TRANSFORMATION_MATRIX,
    ))

    def __init__(self, remote_host, robot_id=0):
        # shortcut: command floods still need sender backpressure; navigation never enters these queues.
        self.__commands = deque()
        self.__stops = deque()
        self.__state = {}
        self.__sequence = 0
        self.__last_stop_sequence = 0
        self.__visibility_losses = set()
        self.__faults = set()
        self.__stall_monitor = CoordinateStallMonitor()
        self.__commands_ready = Event()
        self.__remote_host = remote_host
        self.robot_id = robot_id
        self.__sio = socketio.AsyncClient(handle_sigint=False)
        self.__loop = asyncio.new_event_loop()
        self.__shutdown = asyncio.Event()
        self.__send_lock = asyncio.Lock()
        self.__thread = None

        self.__sio.on("connect", self.__on_connect)
        self.__sio.on("disconnect", self.__on_disconnect)
        self.__sio.on("to_robot", self.__on_message_receive)
        self.__sio.on("restart_robot_main_loop", self.__on_restart_main_loop)
        self.__lock = Lock()

        self.last_nav_update_time = time.monotonic()

    def __on_connect(self):
        print("Connected to {}".format(self.__remote_host))

    def __on_disconnect(self):
        print("Disconnected")

    def __on_message_receive(self, msg):
        if not isinstance(msg, dict) or msg.get("topic") not in const.PUB_MESSAGES:
            return
        data = msg.get("data")
        if not isinstance(data, dict):
            return
        topic = msg["topic"]
        robot_id = data.get("robot_id", 0)
        if robot_id != self.robot_id and not (
            topic in const.PUB_MESSAGES_WL and robot_id == -1
        ):
            return

        received_at = time.monotonic()
        with self.__lock:
            if topic == self.TRACKER_POSES_TOPIC:
                poses = data.get("poses")
                visibilities = data.get("visibilities")
                valid = (
                    isinstance(poses, list) and isinstance(visibilities, list)
                    and len(poses) >= 3 and len(poses) == len(visibilities)
                    and all(self.__valid_pose(pose) for pose in poses)
                    and all(value in (True, False) for value in visibilities)
                )
                self.__set_fault("Invalid tracker coordinates", not valid)
                if not valid:
                    return
                self.__visibility_losses.update(
                    index for index, visible in enumerate(visibilities) if not visible
                )
            elif topic == self.DISPLACEMENT_TOPIC:
                displacement = data.get("displacement")
                valid = self.__valid_pose(displacement)
                self.__set_fault("Invalid navigation displacement", not valid)
                if not valid:
                    return
                self.__set_fault(
                    "Coordinates from neuronavigation are frozen",
                    self.__stall_monitor.update(displacement),
                )
            elif topic == self.COIL_AT_TARGET_TOPIC:
                valid = data.get("state") in (True, False)
                self.__set_fault("Invalid coil target status", not valid)
                if not valid:
                    return

            if topic in self.NAVIGATION_TOPICS:
                # shortcut: receive times are local; matching acquisition frames needs source frame IDs.
                self.__state[topic] = (msg, received_at)
            else:
                if topic == const.PUB_MESSAGES[const.FUNCTION_UNSET_TARGET] or (
                    topic == const.PUB_MESSAGES[const.FUNCTION_SET_FREE_DRIVE] and data.get("set") is True
                ):
                    self.__enqueue_stop("Stopping before " + topic, show_warning=False)
                self.__enqueue_command(msg)

    @staticmethod
    def __valid_pose(pose):
        try:
            return isinstance(pose, list) and len(pose) == 6 and all(
                type(value) in (int, float) and math.isfinite(value) for value in pose
            )
        except OverflowError:
            return False

    def __enqueue_command(self, msg):
        self.__sequence += 1
        command = ControlCommand(msg, self.__sequence, self.__state.copy())
        if msg["topic"] == self.OBJECTIVE_TOPIC and msg["data"].get("objective") == RobotObjective.NONE.value:
            self.__stops.append(command)
            self.__last_stop_sequence = command.sequence
        else:
            self.__commands.append(command)
        if msg["topic"] in self.FEEDBACK_CONTEXT_TOPICS:
            self.__state.pop(self.DISPLACEMENT_TOPIC, None)
            self.__state.pop(self.COIL_AT_TARGET_TOPIC, None)
        self.__commands_ready.set()

    def __set_fault(self, reason, active):
        if active and reason not in self.__faults:
            self.__faults.add(reason)
            self.__enqueue_stop(reason)
        elif not active:
            self.__faults.discard(reason)

    def __enqueue_stop(self, reason, show_warning=True):
        self.__enqueue_command({
            "topic": self.OBJECTIVE_TOPIC,
            "data": {
                "objective": RobotObjective.NONE.value,
                "robot_id": self.robot_id,
                "reason": reason,
                "show_warning": show_warning,
            },
        })

    def __on_restart_main_loop(self):
        """Restarts the current program.
        Automatically restarts the main_loop.py when Invesalius is started.
        The restart only works if the code is running in the python console.
        For pycharm users, the "Edit configuration" can be used to select the option "Run with Python Console".
        The conventional pycharm "run" can also be used, but every time InVesalius is started the main_loop will stop and
        requires to be manually started again.
        """
        # TODO: Disable for now - there needs to be another way around the problems that InVesalius
        #   causes here when it starts.
        pass

    def peek_command(self):
        with self.__lock:
            queue = self.__stops or self.__commands
            return queue[0] if queue else None

    def complete_command(self, command):
        with self.__lock:
            queue = self.__stops if self.__stops and self.__stops[0] is command else self.__commands
            if not queue or queue[0] is not command:
                raise ValueError("Command is no longer pending")
            queue.popleft()
            if not self.__stops and not self.__commands:
                self.__commands_ready.clear()

    def command_rejection(self, command):
        msg = command.message
        automatic_motion = msg["topic"] == self.OBJECTIVE_TOPIC and msg["data"].get("objective") != RobotObjective.NONE.value
        enables_freedrive = msg["topic"] == const.PUB_MESSAGES[const.FUNCTION_SET_FREE_DRIVE] and msg["data"].get("set") is True
        with self.__lock:
            if (automatic_motion or enables_freedrive) and command.sequence < self.__last_stop_sequence:
                return "Movement request cancelled by a newer stop"
            if automatic_motion and self.__faults:
                return "Tracking rejected: " + ", ".join(sorted(self.__faults))
        return None

    def request_stop(self, reason):
        with self.__lock:
            self.__enqueue_stop(reason)

    def get_state(self):
        with self.__lock:
            if self.__stops or self.__commands:
                return None
            state = self.__state.copy()
            if self.TRACKER_POSES_TOPIC in state:
                self.last_nav_update_time = state[self.TRACKER_POSES_TOPIC][1]
            return state

    def take_visibility_losses(self):
        with self.__lock:
            losses = self.__visibility_losses
            self.__visibility_losses = set()
            return losses

    def wait_for_commands(self, timeout):
        self.__commands_ready.wait(timeout)

    def get_time_since_last_update(self):
        return time.monotonic() - self.last_nav_update_time

    def connect(self):
        self.__thread = Thread(target=self.__run_transport, name="navigation-io", daemon=True)
        self.__thread.start()
        try:
            asyncio.run_coroutine_threadsafe(
                self.__sio.connect(self.__remote_host), self.__loop
            ).result()
        except BaseException:
            self.close()
            raise

    def __run_transport(self):
        # All callbacks share one I/O thread instead of creating a thread per packet.
        asyncio.set_event_loop(self.__loop)
        with asyncio.Runner(loop_factory=lambda: self.__loop) as runner:
            runner.run(self.__wait_for_shutdown())

    async def __wait_for_shutdown(self):
        await self.__shutdown.wait()
        await self.__sio.shutdown()

    def close(self):
        if self.__thread is not None:
            self.__loop.call_soon_threadsafe(self.__shutdown.set)
            self.__thread.join()
            self.__thread = None

    def send_message(self, topic, data=None):
        data = dict(data or {}, robot_id=self.robot_id)
        asyncio.run_coroutine_threadsafe(self.__send_message(topic, data), self.__loop)

    async def __send_message(self, topic, data):
        async with self.__send_lock:
            try:
                await self.__sio.emit("from_robot", {"topic": topic, "data": data})
            except Exception as error:
                print(f"Could not send '{topic}': {error}")


# Run the script like this: python main_loop.py [--robot-id ID] [host] [port].
#
# If not given, use the defaults, as shown below.
def get_command_line_arguments():
    default_host = "127.0.0.1"
    default_port = 5000

    args = sys.argv[1:]
    if "--robot-id" in args:
        idx = args.index("--robot-id")
        if idx + 1 < len(args):
            args.pop(idx)
            args.pop(idx)

    if len(args) == 2:
        host = args[0]
        port = int(args[1])
    elif len(args) == 1:
        host = default_host
        port = int(args[0])
    else:
        host = default_host
        port = default_port

    return host, port


def get_config():
    # Load environment variables from .env file.
    load_dotenv()

    # List environment variables.
    env_vars = [
        "SITE",
        "ROBOT",
        "VERBOSE",
        "MOVEMENT_ALGORITHM",
        "USE_FORCE_SENSOR",
        "USE_PRESSURE_SENSOR",
        "COM_PORT_PRESSURE_SENSOR",
        "DWELL_TIME",
        "SAFE_HEIGHT",
        "DEFAULT_SPEED_RATIO",
        "TUNING_SPEED_RATIO",
        "STOP_ROBOT_IF_HEAD_NOT_VISIBLE",
        "TUNING_INTERVAL",
        "WAIT_FOR_KEYPRESS_BEFORE_MOVEMENT",
        "TRANSLATION_THRESHOLD",
        "ROTATION_THRESHOLD",
    ]
    for var in env_vars:
        if os.getenv(var) is None:
            print(f"Environment variable {var} not provided, exiting")
            return None

    # Create configuration dictionary.
    site = os.getenv("SITE")
    robot = os.getenv("ROBOT")
    verbose = os.getenv("VERBOSE").lower() == "true"
    movement_algorithm = os.getenv("MOVEMENT_ALGORITHM")
    dwell_time = float(os.getenv("DWELL_TIME"))
    use_force_sensor = os.getenv("USE_FORCE_SENSOR").lower() == "true"
    use_pressure_sensor = os.getenv("USE_PRESSURE_SENSOR").lower() == "true"
    com_port_pressure_sensor = os.getenv("COM_PORT_PRESSURE_SENSOR")
    safe_height = float(os.getenv("SAFE_HEIGHT"))
    default_speed_ratio = float(os.getenv("DEFAULT_SPEED_RATIO"))
    tuning_speed_ratio = float(os.getenv("TUNING_SPEED_RATIO"))
    stop_robot_if_head_not_visible = (
        os.getenv("STOP_ROBOT_IF_HEAD_NOT_VISIBLE").lower() == "true"
    )
    wait_for_keypress_before_movement = (
        os.getenv("WAIT_FOR_KEYPRESS_BEFORE_MOVEMENT").lower() == "true"
    )
    translation_threshold = float(os.getenv("TRANSLATION_THRESHOLD"))
    rotation_threshold = float(os.getenv("ROTATION_THRESHOLD"))

    # If tuning interval is not provided, set it to None, otherwise convert to float.
    tuning_interval = os.getenv("TUNING_INTERVAL")
    if tuning_interval == "":
        tuning_interval = None
    else:
        tuning_interval = float(tuning_interval)

    config = {
        "site": site,
        "robot": robot,
        "verbose": verbose,
        "movement_algorithm": movement_algorithm,
        "dwell_time": dwell_time,
        "use_force_sensor": use_force_sensor,
        "use_pressure_sensor": use_pressure_sensor,
        "com_port_pressure_sensor": com_port_pressure_sensor,
        "safe_height": safe_height,
        "default_speed_ratio": default_speed_ratio,
        "tuning_speed_ratio": tuning_speed_ratio,
        "stop_robot_if_head_not_visible": stop_robot_if_head_not_visible,
        "tuning_interval": tuning_interval,
        "wait_for_keypress_before_movement": wait_for_keypress_before_movement,
        "translation_threshold": translation_threshold,
        "rotation_threshold": rotation_threshold,
    }

    # Print configuration.
    print("Configuration")
    print("")
    for key, value in config.items():
        key_formatted = key.replace("_", " ").capitalize()
        print("{}: {}{}{}".format(key_formatted, Color.BOLD, value, Color.END))

    print("")
    if wait_for_keypress_before_movement:
        print(
            "{}Note: The robot only performs a movement when a key is pressed{}".format(
                Color.BOLD, Color.END
            )
        )
        print("")

    # Validate configuration.
    if site not in const.SITE_CONFIG:
        print("Invalid site configuration, exiting.")
        return None

    if default_speed_ratio < 0.01 or default_speed_ratio > 1:
        print("Default speed ratio must be between 0.01 and 1, exiting.")
        return None

    if tuning_speed_ratio < 0.01 or tuning_speed_ratio > 1:
        print("Tuning speed ratio must be between 0.01 and 1, exiting.")
        return None

    return config


def main(connection=None):
    # Parse robot_id from command line arguments
    robot_id = 0
    if "--robot-id" in sys.argv:
        idx = sys.argv.index("--robot-id")
        if idx + 1 < len(sys.argv):
            try:
                robot_id = int(sys.argv[idx + 1])
            except ValueError:
                pass

    config = get_config()
    if config is None:
        exit(1)

    # Configure logging.
    np.set_printoptions(formatter={"float": "{:0.1f}".format})

    # Initialize robot controller

    site = config["site"]
    robot = config["robot"]

    site_config = const.SITE_CONFIG[site]

    # If robot is set to elfin_new_api, use elfin config instead.
    robot_config = const.ROBOT_CONFIG[robot if robot != "elfin_new_api" else "elfin"]

    try:
        from .robot_api import RobotApi

        robot_control = RobotControl(
            remote_control=None,
            config=config,
            site_config=site_config,
            robot_config=robot_config,
            connection=connection,
        )
        RobotApi(connection, robot_control)
        connection_type = "ros"

    except:
        host, port = get_command_line_arguments()
        # Connect to server
        url = "http://{}:{}".format(host, port)
        remote_control = RemoteControl(url, robot_id=robot_id)
        remote_control.connect()
        robot_control = RobotControl(
            remote_control=remote_control,
            config=config,
            site_config=site_config,
            robot_config=robot_config,
            connection=None,
        )
        connection_type = "server"

    message_handlers = {
        const.PUB_MESSAGES[const.FUNCTION_CONNECT_TO_ROBOT]: robot_control.on_robot_connection,
        const.PUB_MESSAGES[const.FUNCTION_SET_TARGET]: robot_control.on_set_target,
        const.PUB_MESSAGES[const.FUNCTION_UNSET_TARGET]: robot_control.on_unset_target,
        const.PUB_MESSAGES[const.FUNCTION_SET_TRACKER_FIDUCIALS]: robot_control.on_set_tracker_fiducials,
        const.PUB_MESSAGES[const.FUNCTION_COLLECT_COORDINATES_TO_ROBOT_MATRIX]: robot_control.on_create_point,
        const.PUB_MESSAGES[const.FUNCTION_RESET_ROBOT_MATRIX]: robot_control.on_reset_robot_matrix,
        const.PUB_MESSAGES[const.FUNCTION_ROBOT_MATRIX_ESTIMATION]: robot_control.on_robot_matrix_estimation,
        const.PUB_MESSAGES[const.FUNCTION_SET_ROBOT_TRANSFORMATION_MATRIX]: robot_control.on_set_robot_transformation_matrix,
        const.PUB_MESSAGES[const.FUNCTION_SET_OBJECTIVE]: robot_control.on_set_objective,
        const.PUB_MESSAGES[const.FUNCTION_SET_FREE_DRIVE]: robot_control.on_set_freedrive,
        const.PUB_MESSAGES[const.FUNCTION_CHECK_CONNECTION]: robot_control.on_check_connection_robot,
        const.PUB_MESSAGES[const.FUNCTION_SET_PRESSURE_SET_POINT]: robot_control.on_set_pressure_set_point,
        const.PUB_MESSAGES[const.FUNCTION_UPDATE_CONFIG]: robot_control.set_config,
        const.PUB_MESSAGES[const.FUNCTION_UPDATE_PID]: robot_control.update_pid_values,
        const.PUB_MESSAGES[const.FUNCTION_REQUEST_CONFIG]: robot_control.send_config,
        const.PUB_MESSAGES[const.FUNCTION_REQUEST_PID]: robot_control.send_pid_factors,
        const.PUB_MESSAGES[const.FUNCTION_SET_COIL_INDEX]: robot_control.on_set_coil_index,
        const.PUB_MESSAGES[const.FUNCTION_CLEAN_ERRORS]: robot_control.on_clean_errors,
    }

    previous_success = False
    period = robot_config["sleep"]
    next_cycle = time.monotonic()
    try:
        while True:
            if connection_type == "server":
                robot_control.check_navigation_safety()
                command = remote_control.peek_command()
                if command is not None:
                    msg = command.message
                    rejection = remote_control.command_rejection(command)
                    if rejection:
                        print(f"{rejection}: {msg['topic']}")
                        robot_control.send_warning_to_neuronavigation(rejection)
                        remote_control.complete_command(command)
                        continue

                    is_stop = msg["topic"] == remote_control.OBJECTIVE_TOPIC and msg["data"].get("objective") == RobotObjective.NONE.value
                    if is_stop:
                        success = robot_control.on_stop(msg["data"])
                    else:
                        robot_control.apply_navigation_state(command.state)
                        result = message_handlers[msg["topic"]](msg["data"])
                        if result is False:
                            warning = f"Command failed: {msg['topic']}"
                            print(warning)
                            robot_control.send_warning_to_neuronavigation(warning)
                        success = True

                    if success:
                        remote_control.complete_command(command)
                    else:
                        time.sleep(period)
                    continue

            remaining = next_cycle - time.monotonic()
            if remaining > 0:
                if connection_type == "server":
                    remote_control.wait_for_commands(remaining)
                else:
                    time.sleep(remaining)
                continue
            # Run one fresh cycle even when several deadlines were missed.
            next_cycle += (math.floor(-remaining / period) + 1) * period

            if robot_control.robot:
                success = robot_control.update()

                if previous_success != success:
                    # Reset objective if robot update was not successful.
                    robot_control.objective = RobotObjective.NONE
                    robot_control.send_objective_to_neuronavigation()

                    if connection_type == "ros":
                        connection.update_robot_status(success)

                    elif connection_type == "server":
                        # Send robot status to tms_robot_control via remote control.
                        topic = "Robot to Neuronavigation: Update robot status"
                        data = {"robot_status": success}
                        remote_control.send_message(topic, data)

                previous_success = success

    finally:
        if connection_type == "server":
            remote_control.close()


if __name__ == "__main__":
    main()
