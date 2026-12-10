DISPLAY_POA = True

TEMP_FILE = "tmp"

MAX_NAVIGATION_UPDATE_GAP_SECONDS = 1

# Site config
#
# rx_offset, ry_offset, rz_offset:
#   The offset to align the coil and robot end effector (TODO: unit?)

SITE_CONFIG = {
    "usp_coil": {
        "rx_offset": 0,
        "ry_offset": 0,
        "rz_offset": 0,
    },
    "usp_neurosoft": {
        "rx_offset": -90,
        "ry_offset": 0,
        "rz_offset": -30,
    },
    "aalto": {
        "rx_offset": 0,
        "ry_offset": 0,
        "rz_offset": 0,
    },
    "tubingen": {
        "rx_offset": 0,
        "ry_offset": 0,
        "rz_offset": 0,
    },
    # Omron TM5X-700 at MPI CBS: the coil needs a 180 degree rz offset.
    "mpi": {
        "rx_offset": 0,
        "ry_offset": 0,
        "rz_offset": 180,
    },
    "default": {
        "rx_offset": 0,
        "ry_offset": 0,
        "rz_offset": 0,
    },
}

# Robot config
#
# General:
#   Working space: TODO (in mm)
#   Sleep: The time between two cycles of the main loop (in seconds).
#   Waiting time: The time to wait after a movement (in seconds).
#
# Head motion:
#   Head velocity threshold: TODO (in mm/s)
#
# Tuning motion:
#   Target tuning threshold distance: TODO (unit?)
#   Target tuning threshold angle: TODO (in degrees)
#
# Arc motion:
#   Arc threshold distance: TODO (unit?)
#   Arc threshold angle: TODO (in degrees)
#   Arc bezier curve step: Step size between 0 and 1; 0.1 generates 10 points, 0.01 generates 100 points along the curve path.
#   Threshold to update target arc: TODO (in mm)
#   Versor scale factor: TODO
#   Middle arc scale factor: TODO
#
# Robot tracker registration:
#   Transformation matrix threshold: TODO (in mm)
#
# Force and torque sensor:
#   Force sensor threshold: TODO (in Newtons)
#   Sensor scale threshold: TODO (as percentage of initial force)
FORCE_SENSOR_SAFETY_THRESHOLD_N = 30.0

PRESSURE_LOWER_THRESHOLD_RATIO = 0.75
PRESSURE_UPPER_THRESHOLD_RATIO = 1.25
PRESSURE_STABILITY_TOLERANCE_RATIO = 0.15
PRESSURE_SENSOR_MAX_AGE_SECONDS = 1.0
PRESSURE_CONTACT_LOSS_DELAY_SECONDS = 0.5
PRESSURE_RECOVERY_TIMEOUT_SECONDS = 5.0
PRESSURE_RECOVERY_MAX_TRAVEL_MM = 3.0

ROBOT_CONFIG = {
    "ur": {
        # General
        # Robot working space is defined as 800 mm in Elfin 5 manual. For safety, the value is
        # reduced by 5%. For debugging, feel free to use 1000 mm.
        "working_space_radius": 1000,
        "sleep": 0.005,
        # Head motion
        "head_velocity_threshold": 15,
        # Tuning motion
        "distance_threshold_for_tuning": 30,
        "angular_distance_threshold_for_tuning": 5,
        # Arc motion
        "distance_threshold_for_arc_motion": 80,
        "angular_distance_threshold_for_arc_motion": 30,
        "arc_bezier_curve_step": None,
        "threshold_to_update_arc_motion_target": 40,
        "versor_scale_factor": 50,
        "middle_arc_scale_factor": 1.5,
        # Robot tracker registration
        "transformation_matrix_threshold": 1,
        # Force and torque sensor
        "force_sensor_threshold": 10,
        "force_sensor_scale_threshold": 30,
    },
    "dobot": {
        # General
        "working_space_radius": 1500,
        "sleep": 0.005,
        # Head motion
        "head_velocity_threshold": 60,
        # Tuning motion
        "distance_threshold_for_tuning": 50,
        "angular_distance_threshold_for_tuning": 15,
        # Arc motion
        "distance_threshold_for_arc_motion": 100,
        "angular_distance_threshold_for_arc_motion": 45,
        "arc_bezier_curve_step": 0.4,
        "threshold_to_update_arc_motion_target": 40,
        "versor_scale_factor": 50,
        "middle_arc_scale_factor": 4,
        # Robot tracker registration
        "transformation_matrix_threshold": 1,
        # Force and torque sensor
        "force_sensor_threshold": 10,
        "force_sensor_scale_threshold": 100,
    },
    "elfin": {
        # General
        # Robot working space is defined as 800 mm in Elfin 5 manual. For safety, the value is
        # reduced by 5%. For debugging, feel free to use 1000 mm.
        "working_space_radius": 850,
        "sleep": 0.01,
        # Head motion
        "head_velocity_threshold": 120,
        # Tuning motion
        "distance_threshold_for_tuning": 30,
        "angular_distance_threshold_for_tuning": 5,
        # Arc motion
        "distance_threshold_for_arc_motion": 80,
        "angular_distance_threshold_for_arc_motion": 30,
        "arc_bezier_curve_step": None,
        "threshold_to_update_arc_motion_target": 40,
        "versor_scale_factor": 50,
        "middle_arc_scale_factor": 1.5,
        # Robot tracker registration
        "transformation_matrix_threshold": 1,
        # Force and torque sensor
        "force_sensor_threshold": 10,
        "force_sensor_scale_threshold": 30,
    },
    "omron": {
        # General
        # The MPI cell uses a 1200 mm working-space limit.
        "working_space_radius": 1200,
        # The main loop polls several Modbus registers; do not spin flat out.
        "sleep": 0.02,
        # Head motion
        "head_velocity_threshold": 60,
        # Tuning motion
        "distance_threshold_for_tuning": 30,
        "angular_distance_threshold_for_tuning": 5,
        # Arc motion
        "distance_threshold_for_arc_motion": 80,
        "angular_distance_threshold_for_arc_motion": 30,
        "arc_bezier_curve_step": None,
        "threshold_to_update_arc_motion_target": 40,
        "versor_scale_factor": 50,
        "middle_arc_scale_factor": 1.5,
        # Robot tracker registration
        "transformation_matrix_threshold": 1,
        # Force and torque sensor
        "force_sensor_threshold": 10,
        "force_sensor_scale_threshold": 30,
    },
}

# Publisher message topics from InVesalius.
CONNECT_TO_ROBOT = "Neuronavigation to Robot: Connect to robot"
SET_TARGET = "Neuronavigation to Robot: Set target"
UNSET_TARGET = "Neuronavigation to Robot: Unset target"
SET_TRACKER_FIDUCIALS = "Neuronavigation to Robot: Set tracker fiducials"
UPDATE_TRACKER_POSES = "From Neuronavigation: Update tracker poses"
COLLECT_COORDINATES_TO_ROBOT_MATRIX = "Neuronavigation to Robot: Collect coordinates for the robot transformation matrix"
RESET_ROBOT_MATRIX = "Neuronavigation to Robot: Reset coordinates collection for the robot transformation matrix"
ROBOT_MATRIX_ESTIMATION = "Neuronavigation to Robot: Estimate robot transformation matrix"
SET_ROBOT_TRANSFORMATION_MATRIX = "Neuronavigation to Robot: Set robot transformation matrix"
COIL_AT_TARGET = "From Neuronavigation: Coil at target"
UPDATE_DISPLACEMENT_TO_TARGET = "Neuronavigation to Robot: Update displacement to target"
SET_OBJECTIVE = "Neuronavigation to Robot: Set objective"
SET_FREE_DRIVE = "Neuronavigation to Robot: Set free drive"
CHECK_CONNECTION = "Neuronavigation to Robot: Check connection robot"
SET_PRESSURE_SET_POINT = "Neuronavigation to Robot: Pressure set point"
UPDATE_CONFIG = "Neuronavigation to Robot: Update config"
UPDATE_PID = "Neuronavigation to Robot: Update robot control pid factors"
REQUEST_CONFIG = "Neuronavigation to Robot: Request config"
REQUEST_PID = "Dashboard to Robot: Request pid factors"
SET_COIL_INDEX = "Neuronavigation to Robot: Set coil index"
CLEAN_ERRORS = "Neuronavigation to Robot: Reset errors"

# Feedback is consumed once; tracker poses stay available across control cycles.
NAVIGATION_FEEDBACK_TOPICS = (
    UPDATE_DISPLACEMENT_TO_TARGET,
    COIL_AT_TARGET,
)

NAVIGATION_TOPICS = (UPDATE_TRACKER_POSES, *NAVIGATION_FEEDBACK_TOPICS)

# Commands that use the tracker poses available when the request arrived.
TRACKER_CAPTURE_COMMANDS = (SET_TARGET, COLLECT_COORDINATES_TO_ROBOT_MATRIX)

# Old displacement/target status cannot be reused after these commands.
FEEDBACK_RESET_COMMANDS = (
    SET_TARGET,
    UNSET_TARGET,
    SET_OBJECTIVE,
    SET_COIL_INDEX,
    SET_TRACKER_FIDUCIALS,
    RESET_ROBOT_MATRIX,
    ROBOT_MATRIX_ESTIMATION,
    SET_ROBOT_TRANSFORMATION_MATRIX,
)

PUB_MESSAGES = {
    *NAVIGATION_TOPICS,
    *FEEDBACK_RESET_COMMANDS,
    *TRACKER_CAPTURE_COMMANDS,
    CONNECT_TO_ROBOT,
    SET_FREE_DRIVE,
    CHECK_CONNECTION,
    SET_PRESSURE_SET_POINT,
    UPDATE_CONFIG,
    UPDATE_PID,
    REQUEST_CONFIG,
    REQUEST_PID,
    CLEAN_ERRORS,
}

# Topics accepted for any robot when robot_id is -1.
PUB_MESSAGES_WL = [UPDATE_TRACKER_POSES]
