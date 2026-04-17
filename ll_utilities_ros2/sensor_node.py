import time
import threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int64MultiArray

try:
    from .ColorV2 import SensorUART as ColorSensorUART
    from .DistanceV2 import SensorUART as DistanceSensorUART
    from .ForceV2 import SensorUART as ForceSensorUART
    from .MotorV2 import MotorUART
    from .shared_pwm import stop_all_pwm
except ImportError:
    # Fallback for direct script execution during local debugging.
    PACKAGE_DIR = Path(__file__).resolve().parent
    import sys
    if str(PACKAGE_DIR) not in sys.path:
        sys.path.insert(0, str(PACKAGE_DIR))
    from ColorV2 import SensorUART as ColorSensorUART  # noqa: E402
    from DistanceV2 import SensorUART as DistanceSensorUART  # noqa: E402
    from ForceV2 import SensorUART as ForceSensorUART  # noqa: E402
    from MotorV2 import MotorUART  # noqa: E402
    from shared_pwm import stop_all_pwm  # noqa: E402


SENSOR_TYPE_IDS = {
    "motor": 1,
    "color": 2,
    "distance": 3,
    "force": 4,
}

COLOR_NAME_TO_ID = {
    "Black": 0,
    "Violet": 1,
    "Blue": 3,
    "Light Blue": 4,
    "Green": 5,
    "Yellow": 7,
    "Red": 9,
    "White": 10,
    "Color not detected": 255,
}

EXPECTED_DEVICE_IDS = {
    "motor": {48, 49, 65},
    "color": {61},
    "distance": {62},
    "force": {63},
}

SENSOR_READERS = {
    "motor": MotorUART,
    "color": ColorSensorUART,
    "distance": DistanceSensorUART,
    "force": ForceSensorUART,
}

IDLE_TIMEOUTS = {
    "motor": 3.0,
    "color": 4.0,
    "distance": 6.0,
    "force": 4.0,
}

NO_DATA_REINIT_COUNTS = {
    "motor": 4,
    "color": 4,
    "distance": 3,
    "force": 4,
}

INIT_RETRY_COUNTS = {
    "motor": 6,
    "color": 6,
    "distance": 6,
    "force": 6,
}

INIT_SETTLE_DELAYS = {
    "motor": 0.15,
    "color": 0.20,
    "distance": 0.20,
    "force": 0.15,
}

ACTIVE_TIMEOUTS = {
    "motor": 0.10,
    "color": 0.10,
    "distance": 0.10,
    "force": 0.05,
}

DETECT_SERIAL_TIMEOUT = 0.2
DETECT_WINDOW_SECONDS = 5.0
POST_HANDSHAKE_DELAY = 0.10
RETRY_DELAY_HANDSHAKE = 0.10
RETRY_DELAY_NO_DEVICE = 0.20
RETRY_DELAY_INIT_FAIL = 0.30


class SensorNode(Node):
    def __init__(self):
        super().__init__("sensor_node")

        self.declare_parameter("sensor_type", "distance")
        self.declare_parameter("port", "/dev/ttyAMA3")
        self.declare_parameter("mode", 1)
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("verbose", True)

        self.sensor_type = self.get_parameter("sensor_type").value
        self.port = self.get_parameter("port").value
        self.mode = int(self.get_parameter("mode").value)
        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.verbose = bool(self.get_parameter("verbose").value)

        if self.sensor_type not in SENSOR_READERS:
            raise ValueError(f"Unsupported sensor_type: {self.sensor_type}")

        self.publisher_ = self.create_publisher(Int64MultiArray, "sensor_data", 10)
        self.reader = None
        self.read_thread = None
        self.stop_read_event = threading.Event()
        self.motor_lock = threading.Lock()
        self.motor_latest_sample = None
        self.motor_last_sample_time = 0.0
        self.last_message = None
        self.last_valid_time = 0.0
        self.idle_timeout = IDLE_TIMEOUTS[self.sensor_type]
        self.max_no_data_count = NO_DATA_REINIT_COUNTS[self.sensor_type]
        self.max_init_retries = INIT_RETRY_COUNTS[self.sensor_type]
        self.init_settle_delay = INIT_SETTLE_DELAYS[self.sensor_type]
        self.no_data_count = 0

        self.initialize_reader()
        timer_period = 1.0 / self.publish_hz if self.publish_hz > 0 else 0.1
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(
            f"Started sensor_node type={self.sensor_type} port={self.port} mode={self.mode} hz={self.publish_hz}"
        )

    def initialize_reader(self):
        self.stop_motor_reader()
        stop_all_pwm()
        if self.reader is not None:
            try:
                self.reader.close()
            except Exception:
                pass

        reader_class = SENSOR_READERS[self.sensor_type]
        last_error = None

        for attempt in range(1, self.max_init_retries + 1):
            try:
                detected_id = self.detect_device_id()
                if detected_id not in EXPECTED_DEVICE_IDS[self.sensor_type]:
                    self.get_logger().warn(
                        f"Init attempt {attempt}/{self.max_init_retries} detected unexpected "
                        f"device_id={detected_id} for type={self.sensor_type} on {self.port}"
                    )
                    time.sleep(RETRY_DELAY_NO_DEVICE)
                    continue

                self.reader = reader_class(self.port)
                self.reader.device_id = detected_id
                if detected_id in EXPECTED_DEVICE_IDS["motor"]:
                    stop_all_pwm()

                # Match the stable MultiAutoReader behavior: detect once at
                # 2400 bps, then switch straight to the active 115200 link.
                # Re-running each reader's initialize() repeats the low-speed
                # handshake and has been the main source of instability here.
                self.reader.ser = self.reader.open_serial(
                    115200,
                    ACTIVE_TIMEOUTS[self.sensor_type],
                    self.port,
                )
                self.reader.ser.reset_input_buffer()

                time.sleep(self.init_settle_delay)

                device_id = getattr(self.reader, "device_id", None)
                if device_id in EXPECTED_DEVICE_IDS[self.sensor_type]:
                    self.last_valid_time = self.get_clock().now().nanoseconds / 1e9
                    self.no_data_count = 0
                    if self.sensor_type == "motor":
                        self.start_motor_reader()
                    self.get_logger().info(
                        f"Reader initialized type={self.sensor_type} port={self.port} "
                        f"mode={self.mode} device_id={device_id} attempt={attempt}"
                    )
                    return

                self.get_logger().warn(
                    f"Init attempt {attempt}/{self.max_init_retries} did not detect device_id "
                    f"for type={self.sensor_type} port={self.port}, got device_id={device_id}, retrying"
                )
            except Exception as exc:
                last_error = exc
                self.get_logger().warn(
                    f"Init attempt {attempt}/{self.max_init_retries} failed for "
                    f"type={self.sensor_type} port={self.port}: {exc}"
                )

            try:
                if self.reader is not None:
                    self.reader.close()
            except Exception:
                pass
            self.reader = None
            stop_all_pwm()
            time.sleep(RETRY_DELAY_INIT_FAIL)

        raise RuntimeError(
            f"Unable to initialize {self.sensor_type} on {self.port}"
            + (f": {last_error}" if last_error is not None else "")
        )

    def detect_device_id(self):
        stop_all_pwm()
        probe = MotorUART(self.port)
        ser = probe.open_serial(2400, DETECT_SERIAL_TIMEOUT)
        ser.reset_input_buffer()
        detected_id = None
        start_time = time.time()
        redo_handshake = False

        try:
            while time.time() - start_time < DETECT_WINDOW_SECONDS:
                data = ser.read(64)
                if not data:
                    continue

                if b"\x00" * 16 in data:
                    redo_handshake = True
                    break

                header_index = data.find(b"\x40")
                if header_index != -1 and len(data) > header_index + 1:
                    candidate_id = int(data[header_index + 1])
                    if candidate_id in EXPECTED_DEVICE_IDS[self.sensor_type]:
                        detected_id = candidate_id
                        break
        finally:
            try:
                ser.write(b"\x04")
                ser.flush()
                time.sleep(POST_HANDSHAKE_DELAY)
            except Exception:
                pass
            ser.close()

        if detected_id is None and redo_handshake:
            time.sleep(RETRY_DELAY_HANDSHAKE)
        elif detected_id is None:
            time.sleep(RETRY_DELAY_NO_DEVICE)

        return detected_id

    def build_payload(self, data, value):
        payload = Int64MultiArray()
        sensor_type_id = SENSOR_TYPE_IDS[self.sensor_type]
        device_id = int(getattr(self.reader, "device_id", 0) or 0)

        if self.verbose:
            if value is None:
                nice_value = -1
            elif self.sensor_type == "color" and isinstance(value, str):
                nice_value = COLOR_NAME_TO_ID.get(value, -1)
            else:
                nice_value = int(value)
            payload.data = [sensor_type_id, self.mode, device_id, nice_value]
        else:
            raw_bytes = list(data) if data is not None else []
            payload.data = [sensor_type_id, self.mode, device_id, *raw_bytes]

        return payload

    def start_motor_reader(self):
        self.stop_read_event.clear()
        self.motor_latest_sample = None
        self.motor_last_sample_time = self.get_clock().now().nanoseconds / 1e9
        self.read_thread = threading.Thread(target=self.motor_read_loop, daemon=True)
        self.read_thread.start()

    def stop_motor_reader(self):
        self.stop_read_event.set()
        if self.read_thread is not None:
            self.read_thread.join(timeout=0.5)
            self.read_thread = None

    def motor_read_loop(self):
        while not self.stop_read_event.is_set() and self.reader is not None:
            try:
                data, value = self.reader.read_packet_and_data(self.mode)
            except Exception:
                return

            if data is None:
                continue

            now = self.get_clock().now().nanoseconds / 1e9
            with self.motor_lock:
                # Keep the strongest recent reading so low ROS publish rates
                # still reflect brief shaft motion captured by the tight read loop.
                if (
                    self.motor_latest_sample is None
                    or abs(int(value)) >= abs(int(self.motor_latest_sample[1]))
                ):
                    self.motor_latest_sample = (data, value)
                self.motor_last_sample_time = now
                self.last_valid_time = now
                self.no_data_count = 0

    def read_for_publish(self):
        if self.sensor_type != "motor":
            return self.reader.read_packet_and_data(self.mode)

        with self.motor_lock:
            sample = self.motor_latest_sample
            self.motor_latest_sample = None
            last_sample_time = self.motor_last_sample_time

        if sample is not None:
            return sample

        now = self.get_clock().now().nanoseconds / 1e9
        if now - last_sample_time >= self.idle_timeout:
            return None, None

        return b"\x00", 0

    def timer_callback(self):
        try:
            data, value = self.read_for_publish()
            if data is None:
                now = self.get_clock().now().nanoseconds / 1e9
                self.no_data_count += 1
                if (
                    self.no_data_count >= self.max_no_data_count
                    and now - self.last_valid_time >= self.idle_timeout
                ):
                    self.get_logger().warn(
                        f"No data for {self.idle_timeout:.1f}s on {self.port} "
                        f"({self.no_data_count} empty polls), reinitializing reader"
                    )
                    self.initialize_reader()
                return

            message = self.build_payload(data, value)
            self.publisher_.publish(message)
            self.last_message = message
            self.last_valid_time = self.get_clock().now().nanoseconds / 1e9
            self.no_data_count = 0
        except Exception as exc:
            self.get_logger().warn(f"Reader error, reinitializing: {exc}")
            self.initialize_reader()

    def destroy_node(self):
        self.stop_motor_reader()
        stop_all_pwm()
        if self.reader is not None:
            try:
                self.reader.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
