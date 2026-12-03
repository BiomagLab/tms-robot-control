import time
from enum import Enum


class RobotState(Enum):
    READY = 0
    START_MOVING = 1
    MOVING = 2
    WAITING = 3
    STOPPING = 4
    WAITING_FOR_KEYPRESS = 5
    UNKNOWN = 6
    STOP_FAILED = 7


class RobotStateController:
    """
    The class for controlling the state of the robot.

    The controller tracks these states:

    - READY: The robot is ready to receive a new command.
    - START_MOVING: The robot has received a command to move but has not started moving yet.
    - MOVING: The robot is moving.
    - WAITING: The robot has stopped moving and is waiting for a while before going back to READY.
    - STOPPING: The robot has been issued a stop command and is stopping. Once finished, it will go back to READY.
    - WAITING_FOR_KEYPRESS: The robot is waiting for a keypress to move back to READY.
    - UNKNOWN: The robot state has not been confirmed yet.
    - STOP_FAILED: A stop was not acknowledged; motion stays blocked while it is retried.
    """

    STOP_RETRY_INITIAL_SECONDS = 0.1
    STOP_RETRY_MAX_SECONDS = 1.0

    def __init__(self, robot, config):
        self.robot = robot
        self.stop_retry_interval = self.STOP_RETRY_INITIAL_SECONDS
        self.next_stop_retry = 0.0

        self.dwell_time = (
            0
            if (
                config["movement_algorithm"] == "directly_PID"
                or config["robot"] == "dobot"
            )
            else config["dwell_time"]
        )
        self.wait_for_keypress_before_movement = config[
            "wait_for_keypress_before_movement"
        ]

        self.state = RobotState.UNKNOWN
        self.previous_state = None

        self.not_moving_counter = 0

        self.keypress = False

        self.print_state()

    def keypress_detected(self):
        self.keypress = True

    def update(self):
        self.previous_state = self.state

        if self.state == RobotState.STOP_FAILED:
            if time.monotonic() >= self.next_stop_retry:
                self.stop_robot()
            return

        moving = None
        if self.state in (
            RobotState.UNKNOWN, RobotState.START_MOVING,
            RobotState.MOVING, RobotState.STOPPING,
        ):
            moving = self.robot.is_moving()
            if moving is None:
                self.not_moving_counter = 0
                return
            if self.state in (RobotState.UNKNOWN, RobotState.STOPPING) and not moving:
                error = self.robot.is_error_state()
                if error is None or error:
                    self.not_moving_counter = 0
                    return

        if self.state == RobotState.UNKNOWN:
            if moving:
                self.state = RobotState.MOVING
            else:
                self.state = (
                    RobotState.READY
                    if not self.wait_for_keypress_before_movement
                    else RobotState.WAITING_FOR_KEYPRESS
                )

        stopped_moving = False

        # Check if the robot is starting to move
        if self.state == RobotState.START_MOVING:
            # Check if the robot has started moving; if it has, change the state to MOVING.
            if moving:
                self.state = RobotState.MOVING
            else:
                # Sometimes the robot movement may be over already before this 'update' method is called.
                #
                # Infer if that's the case by checking if the movement command has been issued (resulting in the
                # robot being in the START_MOVING state) but the robot has not moved for a while.
                self.not_moving_counter += 1
                if self.not_moving_counter > 10:
                    stopped_moving = True

        # Check if the robot was previously detected to be moving but is not moving anymore.
        if self.state == RobotState.MOVING and not moving:
            stopped_moving = True

        # If the robot has stopped moving, change the state to WAITING.
        if stopped_moving:
            self.state = RobotState.WAITING
            self.waiting_start_time = time.time()

        # If we are in WAITING, check if we have waited long enough.
        if self.state == RobotState.WAITING:
            waited_for = time.time() - self.waiting_start_time
            self.remaining_dwell_time = self.dwell_time - waited_for

            # If we have waited long enough, go back to READY.
            if self.remaining_dwell_time <= 0:
                self.state = (
                    RobotState.READY
                    if not self.wait_for_keypress_before_movement
                    else RobotState.WAITING_FOR_KEYPRESS
                )

        # If we are in STOPPING, check if we should go back to READY.
        if self.state == RobotState.STOPPING and not moving:
            # XXX: At least Elfin's new version (using Linux) is not ready to receive a new movement
            #   command immediately when it reports not moving. This is a workaround to wait for a while
            #   before going back to READY.
            self.not_moving_counter += 1
            if self.not_moving_counter > 5:
                self.state = (
                    RobotState.READY
                    if not self.wait_for_keypress_before_movement
                    else RobotState.WAITING_FOR_KEYPRESS
                )
        elif self.state == RobotState.STOPPING:
            self.not_moving_counter = 0

        # If we are in WAITING_FOR_KEYPRESS, check if a keypress has been detected; if so, set state to READY.
        if self.state == RobotState.WAITING_FOR_KEYPRESS:
            if self.keypress:
                self.state = RobotState.READY
                self.keypress = False

        # Print the state if it has changed.
        self.print_state()

    def print_state(self):
        state_changed = self.state != self.previous_state
        if state_changed:
            if self.state != RobotState.WAITING:
                print("Robot state: {}".format(self.state.name))
            else:
                print(
                    "Robot state: WAITING, remaining dwell time: {:.2f} s".format(
                        self.remaining_dwell_time
                    )
                )

    def get_state(self):
        return self.state

    def operation_rejection(self):
        if self.state == RobotState.UNKNOWN:
            return "Robot state is not confirmed; automatic motion is blocked"
        if self.state == RobotState.STOP_FAILED:
            return "Robot stop is not confirmed; automatic motion is blocked"
        return None

    def set_state_to_start_moving(self):
        # TODO: Dobot has internal methods to check and control if the robot is moving and the controller was making
        #  dobot have weird behavior. The best approach would be to use the controller instead of the internal methods.
        #  By now, for dobot, its requires that the self.config['dwell_time'] is equal to zero.
        if self.state != RobotState.READY or not self.dwell_time:
            return

        self.state = RobotState.START_MOVING
        self.not_moving_counter = 0

    def request_stop(self):
        # Failed stops are retried by update(), not by each incoming request.
        if self.state == RobotState.STOP_FAILED:
            return False
        return self.stop_robot()

    def notify_recovery(self):
        if self.state == RobotState.STOP_FAILED:
            self.stop_retry_interval = self.STOP_RETRY_INITIAL_SECONDS
            self.next_stop_retry = 0.0

    def stop_robot(self):
        self.previous_state = self.state
        try:
            success = self.robot.stop_robot()
        except Exception as error:
            print(f"Robot stop failed ({type(error).__name__}): {error}")
            success = False
        self.state = RobotState.STOPPING if success else RobotState.STOP_FAILED
        self.not_moving_counter = 0
        if success:
            self.stop_retry_interval = self.STOP_RETRY_INITIAL_SECONDS
            self.next_stop_retry = 0.0
        else:
            self.next_stop_retry = time.monotonic() + self.stop_retry_interval
            self.stop_retry_interval = min(
                self.stop_retry_interval * 2, self.STOP_RETRY_MAX_SECONDS
            )
        self.print_state()
        return success
