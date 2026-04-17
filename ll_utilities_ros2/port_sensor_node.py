import threading
import time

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
    from ColorV2 import SensorUART as ColorSensorUART  # noqa: E402
    from DistanceV2 import SensorUART as DistanceSensorUART  # noqa: E402
    from ForceV2 import SensorUART as ForceSensorUART  # noqa: E402
    from MotorV2 import MotorUART  # noqa: E402
    from shared_pwm import stop_all_pwm  # noqa: E402


DEVICE_TO_SENSOR_TYPE = {
    48: "motor",
    49: "motor",
    61: "color",
    62: "distance",
    63: "force",
    65: "motor",
}

SENSOR_TYPE_IDS = {
    "motor": 1,
    "color": 2,
    "distance": 3,
    "force": 4,
}

DEVICE_READERS = {
    48: MotorUART,
    49: MotorUART,
    61: ColorSensorUART,
    62: DistanceSensorUART,
    63: ForceSensorUART,
    65: MotorUART,
}

DEFAULT_MODES = {
    48: 1,
    49: 1,
    61: 0,
    62: 1,
    63: 1,
    65: 1,
}

IDLE_TIMEOUTS = {
    48: 3.0,
    49: 3.0,
    61: 4.0,
    62: 6.0,
    63: 4.0,
    65: 3.0,
}

NO_DATA_REINIT_COUNTS = {
    48: 4,
    49: 4,
    61: 4,
    62: 3,
    63: 4,
    65: 4,
}

ACTIVE_TIMEOUTS = {
    48: 0.10,
    49: 0.10,
    61: 0.10,
    62: 0.10,
    63: 0.05,
    65: 0.10,
}

INIT_SETTLE_DELAYS = {
    48: 0.15,
    49: 0.15,
    61: 0.20,
    62: 0.20,
    63: 0.15,
    65: 0.15,
}

KNOWN_DEVICE_IDS = set(DEVICE_TO_SENSOR_TYPE.keys())

DETECT_SERIAL_TIMEOUT = 0.2
DETECT_WINDOW_SECONDS = 5.0
POST_HANDSHAKE_DELAY = 0.10
RETRY_DELAY_HANDSHAKE = 0.10
RETRY_DELAY_NO_DEVICE = 0.20
RETRY_DELAY_INIT_FAIL = 0.30
INIT_ATTEMPTS = 6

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


class PortSensorNode(Node):
    def __init__(self):
        super().__init__("port_sensor_node")

        self.declare_parameter("port", "/dev/ttyAMA0")
        self.declare_parameter("mode_override", -1)
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("verbose", True)

        self.port = self.get_parameter("port").value
        self.mode_override = int(self.get_parameter("mode_override").value)
        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.verbose = bool(self.get_parameter("verbose").value)

        self.publisher_ = self.create_publisher(Int64MultiArray, "sensor_data", 10)

        self.reader = None
        self.device_id = None
        self.sensor_type = None
        self.mode = None
        self.idle_timeout = 2.0
        self.max_no_data_count = 4
        self.no_data_count = 0
        self.last_valid_time = 0.0

        self.read_thread = None
        self.stop_read_event = threading.Event()
        self.motor_lock = threading.Lock()
        self.motor_latest_sample = None
        self.motor_last_sample_time = 0.0

        self.initialize_reader()
        timer_period = 1.0 / self.publish_hz if self.publish_hz > 0 else 0.1
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(
            f"Started port_sensor_node port={self.port} hz={self.publish_hz} "
            f"mode_override={self.mode_override}"
        )

    def detect_device_id(self):
        stop_all_pwm()
        probe = MotorUART(self.port)
        ser = probe.open_serial(2400, DETECT_SERIAL_TIMEOUT)
        ser.reset_input_buffer()
        detected_id = None
        redo_handshake = False
        start_time = time.time()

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
                    if candidate_id in KNOWN_DEVICE_IDS:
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

    def initialize_reader(self):
        self.stop_motor_reader()
        stop_all_pwm()
        if self.reader is not None:
            try:
                self.reader.close()
            except Exception:
                pass
        self.reader = None
        self.device_id = None
        self.sensor_type = None
        self.mode = None

        last_error = None
        for attempt in range(1, INIT_ATTEMPTS + 1):
            try:
                detected_id = self.detect_device_id()
                if detected_id not in KNOWN_DEVICE_IDS:
                    self.get_logger().warn(
                        f"Init attempt {attempt}/{INIT_ATTEMPTS} did not detect a supported device on {self.port}"
                    )
                    continue

                reader_class = DEVICE_READERS[detected_id]
                if detected_id in (48, 49, 65):
                    stop_all_pwm()
                reader = reader_class(self.port)
                reader.device_id = detected_id
                reader.ser = reader.open_serial(
                    115200,
                    ACTIVE_TIMEOUTS[detected_id],
                    self.port,
                )
                reader.ser.reset_input_buffer()

                time.sleep(INIT_SETTLE_DELAYS[detected_id])

                self.reader = reader
                self.device_id = detected_id
                self.sensor_type = DEVICE_TO_SENSOR_TYPE[detected_id]
                self.mode = (
                    self.mode_override
                    if self.mode_override >= 0
                    else DEFAULT_MODES[detected_id]
                )
                self.idle_timeout = IDLE_TIMEOUTS[detected_id]
                self.max_no_data_count = NO_DATA_REINIT_COUNTS[detected_id]
                self.last_valid_time = self.get_clock().now().nanoseconds / 1e9
                self.no_data_count = 0

                if self.sensor_type == "motor":
                    self.start_motor_reader()

                self.get_logger().info(
                    f"Reader initialized port={self.port} sensor_type={self.sensor_type} "
                    f"device_id={self.device_id} mode={self.mode} attempt={attempt}"
                )
                return
            except Exception as exc:
                last_error = exc
                self.get_logger().warn(
                    f"Init attempt {attempt}/{INIT_ATTEMPTS} failed on {self.port}: {exc}"
                )
                stop_all_pwm()
                time.sleep(RETRY_DELAY_INIT_FAIL)

        raise RuntimeError(
            f"Unable to initialize a device on {self.port}"
            + (f": {last_error}" if last_error is not None else "")
        )

    def build_payload(self, data, value):
        payload = Int64MultiArray()
        sensor_type_id = SENSOR_TYPE_IDS[self.sensor_type]

        if self.verbose:
            if value is None:
                nice_value = -1
            elif self.sensor_type == "color" and isinstance(value, str):
                nice_value = COLOR_NAME_TO_ID.get(value, -1)
            else:
                nice_value = int(value)
            payload.data = [sensor_type_id, int(self.mode), int(self.device_id), nice_value]
        else:
            raw_bytes = list(data) if data is not None else []
            payload.data = [sensor_type_id, int(self.mode), int(self.device_id), *raw_bytes]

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
                        f"({self.no_data_count} empty polls), re-detecting device"
                    )
                    self.initialize_reader()
                return

            message = self.build_payload(data, value)
            self.publisher_.publish(message)
            self.last_valid_time = self.get_clock().now().nanoseconds / 1e9
            self.no_data_count = 0
        except Exception as exc:
            self.get_logger().warn(f"Reader error on {self.port}, re-detecting: {exc}")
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
    node = PortSensorNode()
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
