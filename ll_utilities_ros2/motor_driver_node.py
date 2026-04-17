import math
import threading
import time

import rclpy
from gpiozero import PWMOutputDevice
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int64MultiArray

try:
    from .MotorV2 import MotorUART
except ImportError:
    from MotorV2 import MotorUART  # noqa: E402


PORT_PWM_PAIRS = {
    "/dev/ttyAMA0": (18, 19),  # PORT 1
    "/dev/ttyAMA1": (20, 21),  # PORT 4 in the user's current wiring
    "/dev/ttyAMA2": (12, 13),  # PORT 3 in the older mapping
    "/dev/ttyAMA3": (6, 16),   # PORT 3 in the user's current wiring
}

LEFT_DIRECTION = 1.0
RIGHT_DIRECTION = -1.0

MOTOR_DEVICE_IDS = {48, 49, 65}
DETECT_SERIAL_TIMEOUT = 0.2
DETECT_WINDOW_SECONDS = 5.0
POST_HANDSHAKE_DELAY = 0.10
ACTIVE_MOTOR_TIMEOUT = 0.10
INIT_SETTLE_DELAY = 0.15
RETRY_DELAY = 0.20
IDLE_TIMEOUT = 2.0
SPEED_FILTER_ALPHA = 0.12
AVG_SPEED_FILTER_ALPHA = 0.20
BASE_DUTY_FILTER_ALPHA = 0.55
SPEED_ERROR_DEADBAND = 5.0
SYNC_ERROR_DEADBAND = 5.0


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def target_speed_to_duty(speed, full_speed):
    magnitude = abs(float(speed))
    if magnitude < 5.0:
        return 0.0
    return min(magnitude / max(full_speed, 1.0), 1.0)


def apply_deadband(value, threshold):
    if abs(value) <= threshold:
        return 0.0
    return value


class PIDController:
    def __init__(self, kp, ki, kd=0.0, output_limit=0.20):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.output_limit = abs(float(output_limit))
        self.integral = 0.0
        self.previous_error = 0.0
        self.previous_time = None

    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0
        self.previous_time = None

    def update(self, error, now):
        if self.previous_time is None:
            self.previous_time = now
            self.previous_error = error
            return max(-self.output_limit, min(self.output_limit, self.kp * error))

        dt = max(now - self.previous_time, 1e-3)
        self.previous_time = now
        self.integral += error * dt
        derivative = (error - self.previous_error) / dt
        self.previous_error = error
        output = (
            (self.kp * error)
            + (self.ki * self.integral)
            + (self.kd * derivative)
        )
        return max(-self.output_limit, min(self.output_limit, output))


class HBridgeMotor:
    def __init__(self, forward_gpio, reverse_gpio, max_duty_step):
        self.forward_pin = PWMOutputDevice(forward_gpio)
        self.reverse_pin = PWMOutputDevice(reverse_gpio)
        self.max_duty_step = float(max_duty_step)
        self.current_duty = 0.0

    def set_output(self, duty):
        duty = clamp(float(duty), -1.0, 1.0)
        delta = duty - self.current_duty
        if delta > self.max_duty_step:
            duty = self.current_duty + self.max_duty_step
        elif delta < -self.max_duty_step:
            duty = self.current_duty - self.max_duty_step

        self.current_duty = duty
        if duty >= 0.0:
            self.forward_pin.value = duty
            self.reverse_pin.value = 0.0
        else:
            self.forward_pin.value = 0.0
            self.reverse_pin.value = -duty

    def stop(self):
        self.forward_pin.value = 0.0
        self.reverse_pin.value = 0.0
        self.current_duty = 0.0


class MotorFeedbackReader:
    def __init__(self, port, label):
        self.port = port
        self.label = label
        self.reader = None
        self.device_id = None
        self.latest_speed = 0
        self.filtered_speed = 0.0
        self.last_sample_time = 0.0
        self.status = "Starting..."
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None

    def detect_device_id(self):
        probe = MotorUART(self.port)
        ser = probe.open_serial(2400, DETECT_SERIAL_TIMEOUT)
        ser.reset_input_buffer()
        detected_id = None
        redo_handshake = False
        start_time = time.time()

        try:
            while time.time() - start_time < DETECT_WINDOW_SECONDS and not self.stop_event.is_set():
                data = ser.read(64)
                if not data:
                    continue

                if b"\x00" * 16 in data:
                    redo_handshake = True
                    break

                header_index = data.find(b"\x40")
                if header_index != -1 and len(data) > header_index + 1:
                    candidate_id = int(data[header_index + 1])
                    if candidate_id in MOTOR_DEVICE_IDS:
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

        if detected_id is None:
            time.sleep(0.1 if redo_handshake else RETRY_DELAY)
        return detected_id

    def open_reader(self):
        self.close()
        detected_id = self.detect_device_id()
        if detected_id not in MOTOR_DEVICE_IDS:
            with self.lock:
                self.status = "Detecting motor..."
            return False

        reader = MotorUART(self.port)
        reader.device_id = detected_id
        reader.ser = reader.open_serial(115200, ACTIVE_MOTOR_TIMEOUT, self.port)
        reader.ser.reset_input_buffer()
        time.sleep(INIT_SETTLE_DELAY)

        self.reader = reader
        self.device_id = detected_id
        with self.lock:
            self.latest_speed = 0
            self.filtered_speed = 0.0
            self.last_sample_time = time.time()
            self.status = "Reading"
        return True

    def start(self):
        self.stop_event.clear()
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()

    def read_loop(self):
        while not self.stop_event.is_set():
            if self.reader is None and not self.open_reader():
                continue

            last_valid_time = time.time()
            while not self.stop_event.is_set() and self.reader is not None:
                try:
                    data, value = self.reader.read_packet_and_data(1)
                except Exception:
                    with self.lock:
                        self.status = "Reinitializing..."
                    self.close()
                    time.sleep(RETRY_DELAY)
                    break

                now = time.time()
                if data is not None:
                    with self.lock:
                        self.latest_speed = int(value)
                        self.filtered_speed = (
                            (1.0 - SPEED_FILTER_ALPHA) * self.filtered_speed
                            + (SPEED_FILTER_ALPHA * float(value))
                        )
                        self.last_sample_time = now
                        self.status = "Reading"
                    last_valid_time = now
                    continue

                if now - last_valid_time >= IDLE_TIMEOUT:
                    with self.lock:
                        self.status = "Reinitializing..."
                    self.close()
                    time.sleep(0.1)
                    break

    def snapshot(self):
        with self.lock:
            return {
                "speed": self.latest_speed,
                "filtered_speed": self.filtered_speed,
                "device_id": self.device_id,
                "last_sample_time": self.last_sample_time,
                "status": self.status,
                "port": self.port,
            }

    def close(self):
        if self.reader is not None:
            try:
                self.reader.close()
            except Exception:
                pass
        self.reader = None
        self.device_id = None

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=0.5)
            self.thread = None
        self.close()


class MotorDriverNode(Node):
    def __init__(self):
        super().__init__("motor_driver_node")

        self.declare_parameter("max_linear", 1.0)
        self.declare_parameter("max_angular", 1.0)
        self.declare_parameter("max_duty", 1.0)
        self.declare_parameter("max_duty_step", 0.08)
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("control_hz", 50.0)
        self.declare_parameter("left_motor_port", "/dev/ttyAMA0")
        self.declare_parameter("right_motor_port", "/dev/ttyAMA2")
        self.declare_parameter("publish_feedback", True)
        self.declare_parameter("max_speed_target", 100.0)
        self.declare_parameter("speed_at_full_duty", 300.0)
        self.declare_parameter("speed_kp", 0.0030)
        self.declare_parameter("speed_ki", 0.0008)
        self.declare_parameter("speed_kd", 0.0)
        self.declare_parameter("speed_output_limit", 0.28)
        self.declare_parameter("sync_kp", 0.0032)
        self.declare_parameter("sync_ki", 0.0009)
        self.declare_parameter("sync_kd", 0.0)
        self.declare_parameter("sync_output_limit", 0.26)

        self.max_linear = float(self.get_parameter("max_linear").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.max_duty = float(self.get_parameter("max_duty").value)
        self.command_timeout = float(self.get_parameter("command_timeout").value)
        self.control_hz = float(self.get_parameter("control_hz").value)
        self.left_motor_port = str(self.get_parameter("left_motor_port").value)
        self.right_motor_port = str(self.get_parameter("right_motor_port").value)
        self.publish_feedback = bool(self.get_parameter("publish_feedback").value)
        self.max_speed_target = max(1.0, float(self.get_parameter("max_speed_target").value))
        self.speed_at_full_duty = max(1.0, float(self.get_parameter("speed_at_full_duty").value))
        speed_kp = float(self.get_parameter("speed_kp").value)
        speed_ki = float(self.get_parameter("speed_ki").value)
        speed_kd = float(self.get_parameter("speed_kd").value)
        speed_output_limit = float(self.get_parameter("speed_output_limit").value)
        sync_kp = float(self.get_parameter("sync_kp").value)
        sync_ki = float(self.get_parameter("sync_ki").value)
        sync_kd = float(self.get_parameter("sync_kd").value)
        sync_output_limit = float(self.get_parameter("sync_output_limit").value)

        max_duty_step = float(self.get_parameter("max_duty_step").value)
        left_pwm_pair = PORT_PWM_PAIRS.get(self.left_motor_port)
        right_pwm_pair = PORT_PWM_PAIRS.get(self.right_motor_port)
        if left_pwm_pair is None:
            raise ValueError(f"Unsupported left_motor_port for PWM mapping: {self.left_motor_port}")
        if right_pwm_pair is None:
            raise ValueError(f"Unsupported right_motor_port for PWM mapping: {self.right_motor_port}")

        self.left_motor = HBridgeMotor(left_pwm_pair[0], left_pwm_pair[1], max_duty_step)
        self.right_motor = HBridgeMotor(right_pwm_pair[0], right_pwm_pair[1], max_duty_step)
        self.left_feedback = None
        self.right_feedback = None
        self.speed_pid = PIDController(speed_kp, speed_ki, speed_kd, speed_output_limit)
        self.sync_pid = PIDController(sync_kp, sync_ki, sync_kd, sync_output_limit)

        self.target_left_speed = 0.0
        self.target_right_speed = 0.0
        self.last_command_time = 0.0
        self.filtered_avg_speed = 0.0
        self.filtered_base_duty = 0.0
        if self.publish_feedback:
            self.feedback_publisher = self.create_publisher(
                Int64MultiArray,
                "motor_speed",
                10,
            )
            self.left_feedback = MotorFeedbackReader(self.left_motor_port, "left")
            self.right_feedback = MotorFeedbackReader(self.right_motor_port, "right")
            self.left_feedback.start()
            self.right_feedback.start()
        else:
            self.feedback_publisher = None

        self.subscription = self.create_subscription(
            Twist,
            "cmd_vel",
            self.cmd_vel_callback,
            10,
        )
        self.command_subscription = self.create_subscription(
            Int64MultiArray,
            "motor_command",
            self.motor_command_callback,
            10,
        )
        timer_period = 1.0 / self.control_hz if self.control_hz > 0 else 0.02
        self.timer = self.create_timer(timer_period, self.control_callback)

        self.get_logger().info(
            "Started motor_driver_node "
            f"max_linear={self.max_linear} max_angular={self.max_angular} "
            f"max_duty={self.max_duty} timeout={self.command_timeout}s "
            f"feedback={self.publish_feedback} max_speed_target={self.max_speed_target}"
        )

    def cmd_vel_callback(self, msg):
        linear = clamp(msg.linear.x / self.max_linear, -1.0, 1.0)
        angular = clamp(msg.angular.z / self.max_angular, -1.0, 1.0)

        left = clamp(linear - angular, -1.0, 1.0)
        right = clamp(linear + angular, -1.0, 1.0)

        max_mag = max(1.0, abs(left), abs(right))
        left /= max_mag
        right /= max_mag

        self.target_left_speed = clamp(
            left * self.max_speed_target * LEFT_DIRECTION,
            -self.max_speed_target,
            self.max_speed_target,
        )
        self.target_right_speed = clamp(
            right * self.max_speed_target * RIGHT_DIRECTION,
            -self.max_speed_target,
            self.max_speed_target,
        )
        self.last_command_time = time.time()

    def motor_command_callback(self, msg):
        if len(msg.data) < 2:
            self.get_logger().warn("Ignoring /motor_command without 2 values")
            return

        left_speed = clamp(float(msg.data[0]), -self.max_speed_target, self.max_speed_target)
        right_speed = clamp(float(msg.data[1]), -self.max_speed_target, self.max_speed_target)

        self.target_left_speed = left_speed * LEFT_DIRECTION
        self.target_right_speed = right_speed * RIGHT_DIRECTION
        self.last_command_time = time.time()

    def control_callback(self):
        now = time.time()
        left = None
        right = None

        if self.feedback_publisher is not None:
            left = self.left_feedback.snapshot()
            right = self.right_feedback.snapshot()

        if now - self.last_command_time > self.command_timeout:
            self.target_left_speed = 0.0
            self.target_right_speed = 0.0

        if self.feedback_publisher is None or left is None or right is None:
            self.speed_pid.reset()
            self.sync_pid.reset()
            self.filtered_avg_speed = 0.0
            self.filtered_base_duty = 0.0
            self.left_motor.stop()
            self.right_motor.stop()
        else:
            left_fresh = now - left["last_sample_time"] < 1.0
            right_fresh = now - right["last_sample_time"] < 1.0

            if not left_fresh or not right_fresh:
                self.speed_pid.reset()
                self.sync_pid.reset()
                self.filtered_avg_speed = 0.0
                self.filtered_base_duty = 0.0
                self.left_motor.stop()
                self.right_motor.stop()
            elif abs(self.target_left_speed) < 5.0 and abs(self.target_right_speed) < 5.0:
                self.speed_pid.reset()
                self.sync_pid.reset()
                self.filtered_avg_speed = 0.0
                self.filtered_base_duty = 0.0
                self.left_motor.stop()
                self.right_motor.stop()
            else:
                left_mag = abs(left["filtered_speed"])
                right_mag = abs(right["filtered_speed"])
                target_speed = (abs(self.target_left_speed) + abs(self.target_right_speed)) / 1.5
                avg_speed = (left_mag + right_mag) / 1.5
                self.filtered_avg_speed = (
                    (1.0 - AVG_SPEED_FILTER_ALPHA) * self.filtered_avg_speed
                    + (AVG_SPEED_FILTER_ALPHA * avg_speed)
                )
                speed_error = apply_deadband(
                    target_speed - self.filtered_avg_speed,
                    SPEED_ERROR_DEADBAND,
                )
                sync_error = apply_deadband(
                    left_mag - right_mag,
                    SYNC_ERROR_DEADBAND,
                )

                requested_base_duty = max(
                    0.0,
                    min(
                        self.max_duty,
                        target_speed_to_duty(target_speed, self.speed_at_full_duty)
                        + self.speed_pid.update(speed_error, now),
                    ),
                )
                self.filtered_base_duty = (
                    (1.0 - BASE_DUTY_FILTER_ALPHA) * self.filtered_base_duty
                    + (BASE_DUTY_FILTER_ALPHA * requested_base_duty)
                )
                base_duty = self.filtered_base_duty
                sync_duty = self.sync_pid.update(sync_error, now)

                left_sign = 1.0 if self.target_left_speed > 0 else -1.0
                right_sign = 1.0 if self.target_right_speed > 0 else -1.0
                left_target_ratio = abs(self.target_left_speed) / max(target_speed, 1.0)
                right_target_ratio = abs(self.target_right_speed) / max(target_speed, 1.0)

                left_duty = left_sign * max(
                    0.0,
                    min(self.max_duty, (base_duty - sync_duty) * left_target_ratio),
                )
                right_duty = right_sign * max(
                    0.0,
                    min(self.max_duty, (base_duty + sync_duty) * right_target_ratio),
                )
                self.left_motor.set_output(left_duty)
                self.right_motor.set_output(right_duty)

        if self.feedback_publisher is not None:
            msg = Int64MultiArray()
            # Match MotorV2 mode-1 semantics first: publish the decoded speed
            # values directly, then the filtered versions as helper values.
            msg.data = [
                int(left["speed"]),
                int(right["speed"]),
                int(round(left["filtered_speed"])),
                int(round(right["filtered_speed"])),
            ]
            self.feedback_publisher.publish(msg)

    def destroy_node(self):
        if self.left_feedback is not None:
            self.left_feedback.stop()
        if self.right_feedback is not None:
            self.right_feedback.stop()
        self.left_motor.stop()
        self.right_motor.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorDriverNode()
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
