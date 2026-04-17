import glob
import os
import select
import struct
import sys
import termios
import threading
import time
import tty

from DistanceV2 import SensorUART as DistanceSensorUART
from MotorV2 import MotorUART, PORT, PORTA
from shared_pwm import PWM_A, PWM_B, PWM_C, PWM_D, stop_all_pwm


PWM_PAIRS = {
    "AB": (PWM_C, PWM_D),
    "CD": (PWM_A, PWM_B),
}

MOTOR_DEVICE_IDS = {48, 49, 65}
DISTANCE_PORT = "/dev/ttyAMA3"
DISTANCE_MODE = 1
IDLE_TIMEOUT = 2.0
SPEED_AT_FULL_DUTY = 300.0
MAX_DUTY_STEP = 0.10
FORWARD_SPEED = 120
TURN_SPEED = 100
SPEED_FILTER_ALPHA = 0.12
KEY_HOLD_TIMEOUT = 0.01
FALLBACK_KEY_HOLD_TIMEOUT = 0.20
TARGET_DECAY_STEP = 16.0
TARGET_RAMP_STEP = 20.0
AVG_SPEED_FILTER_ALPHA = 0.20
BASE_DUTY_FILTER_ALPHA = 0.55
SPEED_ERROR_DEADBAND = 5.0
SYNC_ERROR_DEADBAND = 5.0
INPUT_EVENT_FORMAT = "llHHi"
INPUT_EVENT_SIZE = struct.calcsize(INPUT_EVENT_FORMAT)
KEY_CODES = {
    72: "8",
    75: "4",
    80: "2",
    77: "6",
    82: "0",
    16: "q",
}


class PIDController:
    def __init__(self, kp=0.002, ki=0.0005, kd=0.0, output_limit=0.20):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = abs(output_limit)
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
            return self.kp * error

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
    def __init__(self, pair_name):
        self.forward_pin, self.reverse_pin = PWM_PAIRS[pair_name]
        self.current_duty = 0.0

    def set_output(self, duty):
        duty = max(-1.0, min(1.0, duty))
        delta = duty - self.current_duty
        if delta > MAX_DUTY_STEP:
            duty = self.current_duty + MAX_DUTY_STEP
        elif delta < -MAX_DUTY_STEP:
            duty = self.current_duty - MAX_DUTY_STEP

        self.current_duty = duty
        if duty >= 0:
            self.forward_pin.value = duty
            self.reverse_pin.value = 0
        else:
            self.forward_pin.value = 0
            self.reverse_pin.value = -duty

    def stop(self):
        self.forward_pin.value = 0
        self.reverse_pin.value = 0
        self.current_duty = 0.0


class MotorSpeedReader(threading.Thread):
    def __init__(self, port, mode=1):
        super().__init__(daemon=True)
        self.port = port
        self.mode = mode
        self.reader = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.speed = 0
        self.filtered_speed = 0.0
        self.status = "Starting..."
        self.last_update = 0.0

    def detect_motor(self):
        probe = MotorUART(self.port)
        ser = probe.open_serial(2400, 0.2)
        ser.reset_input_buffer()
        detected_id = None
        start_time = time.time()

        while time.time() - start_time < 5 and not self.stop_event.is_set():
            data = ser.read(64)
            if not data:
                continue
            header_index = data.find(b"\x40")
            if header_index != -1 and len(data) > header_index + 1:
                candidate_id = int(data[header_index + 1])
                if candidate_id in MOTOR_DEVICE_IDS:
                    detected_id = candidate_id
                    break

        ser.write(b"\x04")
        ser.flush()
        time.sleep(0.1)
        ser.close()
        return detected_id

    def open_reader(self):
        if self.detect_motor() is None:
            with self.lock:
                self.status = "Detecting motor..."
            return False

        self.reader = MotorUART(self.port)
        self.reader.ser = self.reader.open_serial(115200, 0.1)
        self.reader.ser.reset_input_buffer()
        with self.lock:
            self.status = "Reading"
        return True

    def close_reader(self):
        if self.reader is not None:
            self.reader.close()
            self.reader = None

    def run(self):
        try:
            while not self.stop_event.is_set():
                if self.reader is None and not self.open_reader():
                    time.sleep(0.2)
                    continue

                last_valid_time = time.time()
                while not self.stop_event.is_set() and self.reader is not None:
                    data, value = self.reader.read_packet_and_data(self.mode)
                    now = time.time()
                    if data is not None:
                        last_valid_time = now
                        with self.lock:
                            self.speed = int(value)
                            self.filtered_speed = (
                                (1.0 - SPEED_FILTER_ALPHA) * self.filtered_speed
                                + (SPEED_FILTER_ALPHA * float(value))
                            )
                            self.last_update = now
                            self.status = "Reading"
                        continue

                    if now - last_valid_time >= IDLE_TIMEOUT:
                        with self.lock:
                            self.status = "Reinitializing..."
                        self.close_reader()
                        time.sleep(0.1)
                        break
        finally:
            self.close_reader()

    def snapshot(self):
        with self.lock:
            return {
                "speed": self.speed,
                "filtered_speed": self.filtered_speed,
                "status": self.status,
                "last_update": self.last_update,
            }

    def stop(self):
        self.stop_event.set()


class DistanceReader(threading.Thread):
    def __init__(self, port=DISTANCE_PORT, mode=DISTANCE_MODE):
        super().__init__(daemon=True)
        self.port = port
        self.mode = mode
        self.reader = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.distance = None
        self.status = "Starting..."
        self.last_update = 0.0

    def open_reader(self):
        self.reader = DistanceSensorUART(self.port)
        self.reader.initialize(self.port)
        with self.lock:
            self.status = "Reading"
        return True

    def close_reader(self):
        if self.reader is not None:
            self.reader.close()
            self.reader = None

    def run(self):
        try:
            while not self.stop_event.is_set():
                if self.reader is None:
                    try:
                        self.open_reader()
                    except Exception:
                        with self.lock:
                            self.status = "Detecting distance..."
                        time.sleep(0.2)
                        continue

                last_valid_time = time.time()
                while not self.stop_event.is_set() and self.reader is not None:
                    data, value = self.reader.read_packet_and_data(self.mode)
                    now = time.time()
                    if data is not None:
                        last_valid_time = now
                        reading = value
                        if data[4] == 0xFF and data[5] == 0xFF:
                            reading = None
                        with self.lock:
                            self.distance = reading
                            self.last_update = now
                            self.status = "Reading"
                        continue

                    if now - last_valid_time >= IDLE_TIMEOUT:
                        with self.lock:
                            self.status = "Reinitializing..."
                            self.distance = None
                        self.close_reader()
                        time.sleep(0.1)
                        break
        finally:
            self.close_reader()

    def snapshot(self):
        with self.lock:
            return {
                "distance": self.distance,
                "status": self.status,
                "last_update": self.last_update,
            }

    def stop(self):
        self.stop_event.set()


class KeyboardReader(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.active_keys = set()
        self.last_key = None
        self.fd = None
        self.available = False

    def open_device(self):
        candidates = glob.glob("/dev/input/by-id/*-event-kbd")
        if not candidates:
            return False
        try:
            self.fd = os.open(candidates[0], os.O_RDONLY | os.O_NONBLOCK)
        except OSError:
            return False
        self.available = True
        return True

    def run(self):
        if not self.open_device():
            return

        try:
            while not self.stop_event.is_set():
                try:
                    data = os.read(self.fd, INPUT_EVENT_SIZE)
                except BlockingIOError:
                    time.sleep(0.01)
                    continue

                if len(data) != INPUT_EVENT_SIZE:
                    time.sleep(0.01)
                    continue

                _, _, event_type, event_code, event_value = struct.unpack(
                    INPUT_EVENT_FORMAT, data
                )
                if event_type != 1 or event_code not in KEY_CODES:
                    continue

                key = KEY_CODES[event_code]
                with self.lock:
                    self.last_key = key
                    if event_value in (1, 2):
                        self.active_keys.add(key)
                    elif event_value == 0:
                        self.active_keys.discard(key)
        finally:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None

    def snapshot(self):
        with self.lock:
            last_key = self.last_key
            self.last_key = None
            return set(self.active_keys), last_key, self.available

    def stop(self):
        self.stop_event.set()


def target_speed_to_duty(speed):
    magnitude = abs(float(speed))
    if magnitude < 5:
        return 0.0
    return min(magnitude / SPEED_AT_FULL_DUTY, 1.0)


def command_targets(command):
    if command == "8":
        return 1, -1, FORWARD_SPEED
    if command == "2":
        return -1, 1, FORWARD_SPEED
    if command == "4":
        return -1, -1, TURN_SPEED
    if command == "6":
        return 1, 1, TURN_SPEED
    return 0, 0, 0


def combine_command_targets(commands):
    if not commands:
        return 0.0, 0.0

    left_total = 0.0
    right_total = 0.0

    for command in commands:
        left_sign, right_sign, speed = command_targets(command)
        left_total += left_sign * speed
        right_total += right_sign * speed

    scale = float(len(commands))
    return left_total / scale, right_total / scale


def move_toward_zero(value, step):
    if value > step:
        return value - step
    if value < -step:
        return value + step
    return 0.0


def move_toward_value(current, target, step):
    if current < target - step:
        return current + step
    if current > target + step:
        return current - step
    return target


def apply_deadband(value, threshold):
    if abs(value) <= threshold:
        return 0.0
    return value


def read_key():
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1).lower()
    return None


def main():
    left_reader = MotorSpeedReader(PORT, 1)
    right_reader = MotorSpeedReader(PORTA, 1)
    distance_reader = DistanceReader()
    left_motor = HBridgeMotor("AB")
    right_motor = HBridgeMotor("CD")
    speed_pid = PIDController(kp=0.0030, ki=0.0008, kd=0.0, output_limit=0.28)
    sync_pid = PIDController(kp=0.0024, ki=0.0006, kd=0.0, output_limit=0.20)
    keyboard = KeyboardReader()
    command = " "
    left_target = 0.0
    right_target = 0.0
    commanded_left_target = 0.0
    commanded_right_target = 0.0
    filtered_avg_speed = 0.0
    filtered_base_duty = 0.0
    fallback_active_until = {}

    stop_all_pwm()
    left_reader.start()
    right_reader.start()
    distance_reader.start()
    keyboard.start()

    old_settings = termios.tcgetattr(sys.stdin.fileno())
    tty.setcbreak(sys.stdin.fileno())

    try:
        while True:
            fallback_key = read_key()
            active_keys, event_key, keyboard_available = keyboard.snapshot()
            key = event_key or fallback_key

            if key == "q" or fallback_key == "q":
                break

            now = time.time()
            if fallback_key in {"8", "4", "2", "6", "0"}:
                fallback_active_until[fallback_key] = now + FALLBACK_KEY_HOLD_TIMEOUT

            expired_keys = [
                k for k, expiry in fallback_active_until.items() if expiry <= now
            ]
            for expired_key in expired_keys:
                fallback_active_until.pop(expired_key, None)

            if not keyboard_available:
                active_keys = set(fallback_active_until.keys())
            else:
                active_keys |= {
                    k for k, expiry in fallback_active_until.items() if expiry > now
                }

            if "0" in active_keys:
                command = " "
                left_target = 0.0
                right_target = 0.0
                commanded_left_target = 0.0
                commanded_right_target = 0.0
                speed_pid.reset()
                sync_pid.reset()
                left_motor.stop()
                right_motor.stop()

            left = left_reader.snapshot()
            right = right_reader.snapshot()
            distance = distance_reader.snapshot()
            left_fresh = now - left["last_update"] < 1.0
            right_fresh = now - right["last_update"] < 1.0
            distance_fresh = now - distance["last_update"] < 1.0
            w_blocked = (
                distance_fresh
                and distance["distance"] is not None
                and distance["distance"] < 200
            )

            motion_keys = [key for key in ("8", "4", "2", "6") if key in active_keys]
            if w_blocked:
                motion_keys = [key for key in motion_keys if key != "8"]
            if motion_keys:
                commanded_left_target, commanded_right_target = combine_command_targets(motion_keys)
                command = "+".join(motion_keys)
            else:
                command = " "
                commanded_left_target = move_toward_zero(commanded_left_target, TARGET_DECAY_STEP)
                commanded_right_target = move_toward_zero(commanded_right_target, TARGET_DECAY_STEP)

            left_target = move_toward_value(
                left_target,
                commanded_left_target,
                TARGET_RAMP_STEP,
            )
            right_target = move_toward_value(
                right_target,
                commanded_right_target,
                TARGET_RAMP_STEP,
            )

            if left_fresh and right_fresh:
                if abs(left_target) < 5 and abs(right_target) < 5:
                    speed_pid.reset()
                    sync_pid.reset()
                    left_motor.stop()
                    right_motor.stop()
                    base_duty = 0.0
                    sync_duty = 0.0
                    left_duty = 0.0
                    right_duty = 0.0
                    filtered_avg_speed = 0.0
                    filtered_base_duty = 0.0
                else:
                    left_mag = abs(left["filtered_speed"])
                    right_mag = abs(right["filtered_speed"])
                    target_speed = (abs(left_target) + abs(right_target)) / 1.5
                    avg_speed = (left_mag + right_mag) / 1.5
                    filtered_avg_speed = (
                        (1.0 - AVG_SPEED_FILTER_ALPHA) * filtered_avg_speed
                        + (AVG_SPEED_FILTER_ALPHA * avg_speed)
                    )
                    speed_error = apply_deadband(
                        target_speed - filtered_avg_speed,
                        SPEED_ERROR_DEADBAND,
                    )
                    sync_error = apply_deadband(
                        left_mag - right_mag,
                        SYNC_ERROR_DEADBAND,
                    )

                    requested_base_duty = max(
                        0.0,
                        min(1.0, target_speed_to_duty(target_speed) + speed_pid.update(speed_error, now)),
                    )
                    filtered_base_duty = (
                        (1.0 - BASE_DUTY_FILTER_ALPHA) * filtered_base_duty
                        + (BASE_DUTY_FILTER_ALPHA * requested_base_duty)
                    )
                    base_duty = filtered_base_duty
                    sync_duty = sync_pid.update(sync_error, now)

                    left_sign = 1.0 if left_target > 0 else -1.0
                    right_sign = 1.0 if right_target > 0 else -1.0
                    left_target_ratio = abs(left_target) / max(target_speed, 1.0)
                    right_target_ratio = abs(right_target) / max(target_speed, 1.0)

                    left_duty = left_sign * max(
                        0.0,
                        min(1.0, (base_duty - sync_duty) * left_target_ratio),
                    )
                    right_duty = right_sign * max(
                        0.0,
                        min(1.0, (base_duty + sync_duty) * right_target_ratio),
                    )
                    left_motor.set_output(left_duty)
                    right_motor.set_output(right_duty)
                    left_duty = left_motor.current_duty
                    right_duty = right_motor.current_duty
            else:
                base_duty = 0.0
                sync_duty = 0.0
                speed_pid.reset()
                sync_pid.reset()
                left_motor.stop()
                right_motor.stop()
                left_duty = 0.0
                right_duty = 0.0

            print(
                (
                    f"\rcmd:{command or ' '} "
                    f"| AMA0 {round(left['filtered_speed']):>4}/{round(left_target):>4} pwm {left_duty:+.3f} "
                    f"| AMA2 {round(right['filtered_speed']):>4}/{round(right_target):>4} pwm {right_duty:+.3f} "
                    f"| DIST {str(distance['distance']):>4} "
                    f"| avg {round(filtered_avg_speed):>4} base {base_duty:+.3f} sync {sync_duty:+.3f} "
                    f"| {left['status']} / {right['status']}   "
                ),
                end="",
                flush=True,
            )
            time.sleep(0.02)
    finally:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_settings)
        left_motor.stop()
        right_motor.stop()
        stop_all_pwm()
        keyboard.stop()
        left_reader.stop()
        right_reader.stop()
        distance_reader.stop()
        keyboard.join(timeout=1.0)
        left_reader.join(timeout=1.0)
        right_reader.join(timeout=1.0)
        distance_reader.join(timeout=1.0)
        print()


if __name__ == "__main__":
    main()
