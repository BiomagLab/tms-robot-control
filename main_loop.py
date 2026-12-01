#!/usr/bin/env python3
import os
import sys
import time
from collections import deque
from threading import Lock

import numpy as np
import socketio
from dotenv import load_dotenv

import robot.constants as const
from robot.control.color import Color
from robot.control.robot_control import RobotControl, RobotObjective


class RemoteControl:
    TRACKER_POSES_TOPIC = const.PUB_MESSAGES[const.FUNCTION_UPDATE_TRACKER_POSES]

    def __init__(self, remote_host, robot_id=0):
        # shortcut: lossless messages can still queue; add sender backpressure if they outpace control.
        self.__buffer = deque()
        self.__remote_host = remote_host
        self.robot_id = robot_id
        self.__connected = False
        self.__sio = socketio.Client()

        self.__sio.on("connect", self.__on_connect)
        self.__sio.on("disconnect", self.__on_disconnect)
        self.__sio.on("to_robot", self.__on_message_receive)
        self.__sio.on("restart_robot_main_loop", self.__on_restart_main_loop)
        self.__lock = Lock()

        self.last_nav_update_time = time.monotonic()

    def __on_connect(self):
        print("Connected to {}".format(self.__remote_host))
        self.__connected = True

    def __on_disconnect(self):
        print("Disconnected")
        self.__connected = False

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
            previous = self.__buffer[-1][0] if self.__buffer else None
            if (
                topic == self.TRACKER_POSES_TOPIC
                and data.get("visibilities") is not None
                and previous is not None
                and previous["topic"] == topic
                and previous["data"].get("robot_id", 0) == robot_id
                and previous["data"].get("visibilities") == data["visibilities"]
            ):
                # Only replace consecutive poses; commands and visibility changes are barriers.
                self.__buffer[-1] = (msg, received_at)
            else:
                self.__buffer.append((msg, received_at))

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

    def get_buffer(self):
        res = []
        visibilities = None
        with self.__lock:
            for _ in range(len(self.__buffer)):
                msg, received_at = self.__buffer[0]
                if msg["topic"] == self.TRACKER_POSES_TOPIC:
                    current_visibilities = msg["data"].get("visibilities")
                    # Let robot.update observe a visibility change before consuming the next one.
                    if visibilities is not None and current_visibilities != visibilities:
                        break
                    visibilities = current_visibilities
                    self.last_nav_update_time = received_at
                self.__buffer.popleft()
                res.append((msg, received_at))
        return res

    def get_time_since_last_update(self):
        return time.monotonic() - self.last_nav_update_time

    def connect(self):
        self.__sio.connect(self.__remote_host)

        while not self.__connected:
            print("Connecting...")
            time.sleep(1.0)

    def send_message(self, topic, data=None):
        if data is None:
            data = {}
        data["robot_id"] = self.robot_id
        self.__sio.emit("from_robot", {"topic": topic, "data": data})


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
        const.PUB_MESSAGES[const.FUNCTION_UPDATE_TRACKER_POSES]: robot_control.on_update_tracker_poses,
        const.PUB_MESSAGES[const.FUNCTION_COLLECT_COORDINATES_TO_ROBOT_MATRIX]: robot_control.on_create_point,
        const.PUB_MESSAGES[const.FUNCTION_RESET_ROBOT_MATRIX]: robot_control.on_reset_robot_matrix,
        const.PUB_MESSAGES[const.FUNCTION_ROBOT_MATRIX_ESTIMATION]: robot_control.on_robot_matrix_estimation,
        const.PUB_MESSAGES[const.FUNCTION_SET_ROBOT_TRANSFORMATION_MATRIX]: robot_control.on_set_robot_transformation_matrix,
        const.PUB_MESSAGES[const.FUNCTION_COIL_AT_TARGET]: robot_control.on_coil_at_target,
        const.PUB_MESSAGES[const.FUNCTION_UPDATE_DISPLACEMENT_TO_TARGET]: robot_control.on_update_displacement_to_target,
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
    while True:
        if connection_type == "server":
            for msg, received_at in remote_control.get_buffer():
                handler = message_handlers[msg["topic"]]
                if msg["topic"] == const.PUB_MESSAGES[const.FUNCTION_UPDATE_DISPLACEMENT_TO_TARGET]:
                    handler(msg["data"], received_at=received_at)
                else:
                    handler(msg["data"])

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

        time.sleep(robot_config["sleep"])


if __name__ == "__main__":
    main()
