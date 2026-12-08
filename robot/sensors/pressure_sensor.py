import threading
import time
from collections import deque

import numpy as np
import serial
import serial.tools.list_ports

import robot.constants as const


class BufferedPressureSensorReader:
    def __init__(self, config, baudrate=115200, buffer_size=100, reconnect_interval=1, sample_interval=0.0):
        self.config = config
        self.baudrate = baudrate
        self.buffer_size = buffer_size
        self.reconnect_interval = reconnect_interval
        self.sample_interval = sample_interval
        self.connect_attempts = 0  # Track how many times we've tried to connect

        self.buffer = deque(maxlen=buffer_size)
        self.lock = threading.Lock()
        self._stop_event = threading.Event()
        self.ready = False
        self.started = False  # Flag: has valid data been received
        self.serial = None

        self._last_z_offset_sent = None
        self._last_force_sent = 0
        self._last_invalid_data_log_time = 0.0
        self._last_sample_time = None

        # Start background thread
        self.thread = threading.Thread(target=self._serial_loop, daemon=True)
        self.thread.start()

    def _serial_loop(self):
        while not self._stop_event.is_set():
            if not self.ready:
                self.connect_attempts += 1
                if self.connect_attempts > 60:
                    print("[X] Too many failed connection attempts. Giving up.")
                    self._stop_event.set()  # Stop the thread
                    self.config["use_pressure_sensor"] = False
                    return  # Exit the loop/thread

                if self._try_connect():
                    self.connect_attempts = 0
                    print(f"[✓] Connected to {self.config['com_port_pressure_sensor']}")
                else:
                    print(f"[!] Retrying in {self.reconnect_interval}s...")
                    time.sleep(self.reconnect_interval)
                    continue

            try:
                if self.sample_interval > 0:
                    self.serial.reset_input_buffer()
                    self.serial.readline()  # Discard partial line resulting from the flush

                line = self.serial.readline().decode("utf-8", errors="ignore").strip()
                if line:
                    try:
                        value = (
                            -float(line) / 10
                        )  # Rescale to match the force and torque sensor.
                        if not self._is_valid(value):
                            self.clear_buffer(invalidate=True)
                            now = time.time()
                            if now - self._last_invalid_data_log_time >= 1.0:
                                print("[i] Waiting for valid pressure data...")
                                self._last_invalid_data_log_time = now
                            continue

                        with self.lock:
                            if (
                                self._last_sample_time is None
                                or time.monotonic() - self._last_sample_time > const.PRESSURE_SENSOR_MAX_AGE_SECONDS
                            ):
                                self.buffer.clear()
                            self.buffer.append(value)
                            self._last_sample_time = time.monotonic()
                        if not self.started:
                            self.started = True
                            print("[✓] Pressure data started.")

                        if self.sample_interval > 0:
                            time.sleep(self.sample_interval)

                    except ValueError:
                        self.clear_buffer(invalidate=True)
                        print(f"[!] Invalid float: {line}")
            except serial.SerialException as e:
                print(f"[!] Serial error: {e}. Attempting reconnect.")
                self._disconnect()

    def _try_connect(self):
        if not self._verify_port():
            return False
        try:
            self.serial = serial.Serial(self.config['com_port_pressure_sensor'], self.baudrate, timeout=1)
            self.serial.dtr = False
            self.serial.rts = False
            self.ready = True
            return True
        except serial.SerialException as e:
            print(f"[!] Failed to open port '{self.config['com_port_pressure_sensor']}': {e}")
            self.ready = False
            return False

    def _is_valid(self, value):
        return not (
            value is None
            or isinstance(value, float)
            and (value != value or value == float("inf") or value == float("-inf"))
        )

    def _disconnect(self):
        self.ready = False
        self.started = False
        self.clear_buffer(invalidate=True)
        try:
            if self.serial and self.serial.is_open:
                self.serial.close()
        except Exception as e:
            print(f"[!] Error closing serial: {e}")
        self.serial = None

    def _verify_port(self):
        """Check if the port exists and is accessible."""
        available_ports = [p.device for p in serial.tools.list_ports.comports()]
        if self.config['com_port_pressure_sensor'] not in available_ports:
            print(f"[!] Port '{self.config['com_port_pressure_sensor']}' not found among: {available_ports}")
            return False

        try:
            with serial.Serial(self.config['com_port_pressure_sensor'], self.baudrate, timeout=1):
                return True
        except serial.SerialException:
            return False

    def get_latest_value(self):
        return self.get_latest_sample()[0]

    def get_latest_sample(self):
        with self.lock:
            if (
                not self.ready
                or self._last_sample_time is None
                or time.monotonic() - self._last_sample_time > const.PRESSURE_SENSOR_MAX_AGE_SECONDS
            ):
                return None, None
            if not self.buffer:
                return None, None
            return self.buffer[-1], self._last_sample_time

    def clear_buffer(self, invalidate=False):
        with self.lock:
            latest = self.buffer[-1] if self.buffer and not invalidate else None
            self.buffer.clear()
            if latest is not None:
                self.buffer.append(latest)
            if invalidate:
                self._last_sample_time = None
            self._last_z_offset_sent = None

    def get_buffer(self):
        with self.lock:
            return list(self.buffer)

    def has_started(self):
        return self.started

    def force_changed(self, force_feedback, tolerance=0.1):
        """
        Checks whether the new z_offset differs significantly from the last one.
        """
        has_force_changed = not np.isclose(self._last_force_sent or 0.0, force_feedback, atol=tolerance)
        if has_force_changed:
            self._last_force_sent = force_feedback

        return has_force_changed
    
    def is_force_near_setpoint(self, force_setpoint, threshold=1.5):
        """
        Check if the average force from the buffer is within a threshold of the force setpoint.

        Parameters:
        - get_buffer: callable that returns the recent force readings in the Z-axis
        - force_setpoint: float, the target force value to compare against
        - threshold: float, allowable deviation from the setpoint (default: 1.5)

        Returns:
        - bool: True if the average force is within threshold of the setpoint, False otherwise
        """
        force_buffer = self.get_buffer()
        if self.get_latest_value() is None or not force_buffer:
            return False
        threshold = min(threshold, abs(force_setpoint) * const.PRESSURE_STABILITY_TOLERANCE_RATIO)
        avg_force = np.mean(force_buffer, axis=0)
        return abs(avg_force - force_setpoint) <= threshold

    def is_force_stable(
        self,
        force_setpoint,
        z_offset,
        setpoint_tolerance=1.5,
        threshold_std=0.5,
        min_samples=15,
        window_size=25,
        smoothing=True,
        z_offset_tolerance=1,
    ):
        """
        Determine if the force is stable and the z_offset is different enough to be sent.

        Args:
            force_setpoint (float): Target force value (before scaling).
            z_offset (float): The current z-offset candidate to check.
            setpoint_tolerance (float): Allowed deviation from the scaled force setpoint.
            threshold_std (float): Max allowed standard deviation to consider force stable.
            min_samples (int): Minimum number of samples required for evaluation.
            window_size (int): Number of recent samples to consider.
            smoothing (bool): If True, apply exponential smoothing to reduce noise.
            z_offset_tolerance (float): Minimum change required from last sent z_offset.

        Returns:
            bool: True if force is stable and z_offset differs enough from the last sent value.
        """
        buffer = self.get_buffer()
        if self.get_latest_value() is None or not buffer or len(buffer) < min_samples:
            return False
        if not np.isfinite(force_setpoint) or force_setpoint >= 0:
            return False

        setpoint_tolerance = min(
            setpoint_tolerance,
            abs(force_setpoint) * const.PRESSURE_STABILITY_TOLERANCE_RATIO,
        )

        recent = buffer[-window_size:] if len(buffer) > window_size else buffer

        if smoothing and len(recent) > 1:
            alpha = 0.2
            smoothed = [recent[0]]
            for val in recent[1:]:
                smoothed.append(alpha * val + (1 - alpha) * smoothed[-1])
            recent = smoothed

        std_dev = np.std(recent)
        mean_val = np.mean(recent)

        force_near_setpoint = abs(mean_val - force_setpoint) <= setpoint_tolerance
        force_stable = std_dev < threshold_std
        z_offset_changed = self._last_z_offset_sent is None or not np.isclose(
            self._last_z_offset_sent, z_offset, atol=z_offset_tolerance
        )  # Avoid sending the same value repeatedly

        is_stable = force_stable and force_near_setpoint and z_offset_changed
        if is_stable:
            self._last_z_offset_sent = z_offset

        return is_stable

    def stop(self):
        self._stop_event.set()
        self.thread.join()
        self._disconnect()
