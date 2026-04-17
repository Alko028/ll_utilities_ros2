import threading
import time

from ColorV2 import SensorUART as ColorSensorUART
from MotorV2 import MotorUART, PORT, PORTA
from shared_pwm import PWM_A, PWM_B, PWM_C, PWM_D, stop_all_pwm


PWM_PAIRS = {
    "AB": (PWM_C, PWM_D),
    "CD": (PWM_A, PWM_B),
}

MOTOR_DEVICE_IDS = {48, 49, 65}
SENSOR_PORT = "/dev/ttyAMA3"
SENSOR_MODE = 1
IDLE_TIMEOUT = 2.0
LIGHT_SENSOR_TIMEOUT = 0.02
MAX_DUTY_STEP = 0.05
SPEED_FILTER_ALPHA = 0.12

# One-sensor line following:
# current rule is threshold-based rather than edge-target-based.
RIGHT_TURN_THRESHOLD = 70

BASE_FORWARD_DUTY = 0.2
LEFT_TURN_STRENGTH = 0.09
RIGHT_TURN_STRENGTH = 0.13
SEARCH_DUTY = 0.20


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
        ser = probe.open_serial(2400, 0.5)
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


class ReflectedLightReader(threading.Thread):
    def __init__(self, port=SENSOR_PORT, mode=SENSOR_MODE):
        super().__init__(daemon=True)
        self.port = port
        self.mode = mode
        self.reader = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.value = None
        self.status = "Starting..."
        self.last_update = 0.0

    def open_reader(self):
        self.reader = ColorSensorUART(self.port)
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
                            self.status = "Detecting reflected light..."
                        time.sleep(0.2)
                        continue

                last_valid_time = time.time()
                while not self.stop_event.is_set() and self.reader is not None:
                    data, value = self.reader.read_packet_and_data(self.mode)
                    now = time.time()
                    if data is not None:
                        last_valid_time = now
                        with self.lock:
                            self.value = int(value)
                            self.last_update = now
                            self.status = "Reading"
                        continue

                    if now - last_valid_time >= IDLE_TIMEOUT:
                        with self.lock:
                            self.status = "Reinitializing..."
                            self.value = None
                        self.close_reader()
                        time.sleep(0.1)
                        break
        finally:
            self.close_reader()

    def snapshot(self):
        with self.lock:
            return {
                "value": self.value,
                "status": self.status,
                "last_update": self.last_update,
            }

    def stop(self):
        self.stop_event.set()


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def line_control(reflected_light, last_seen_side):
    if reflected_light is None:
        return "waiting_light", 0.0, 0.0, last_seen_side

    if reflected_light < RIGHT_TURN_THRESHOLD:
        command = "turn_right"                                              
        last_seen_side = "right"
        left_duty = clamp(BASE_FORWARD_DUTY + RIGHT_TURN_STRENGTH, -1.0, 1.0)
        right_duty = 0.0    























































        
        return command, left_duty, right_duty, last_seen_side

    command = "turn_left"
    last_seen_side = "left"
    left_duty = 0.0
    right_duty = clamp(-(BASE_FORWARD_DUTY + LEFT_TURN_STRENGTH), -1.0, 1.0)
    return command, left_duty, right_duty, last_seen_side


def main():
    left_reader = MotorSpeedReader(PORT, 1)
    right_reader = MotorSpeedReader(PORTA, 1)
    light_reader = ReflectedLightReader()
    left_motor = HBridgeMotor("AB")
    right_motor = HBridgeMotor("CD")

    command = "forward"
    last_seen_side = "left"

    stop_all_pwm()
    left_reader.start()
    right_reader.start()
    light_reader.start()

    try:
        while True:
            now = time.time()
            left = left_reader.snapshot()
            right = right_reader.snapshot()
            light = light_reader.snapshot()

            left_fresh = now - left["last_update"] < 1.0
            right_fresh = now - right["last_update"] < 1.0
            light_fresh = now - light["last_update"] < 1.0

            if light_fresh:
                command, left_command_duty, right_command_duty, last_seen_side = line_control(
                    light["value"],
                    last_seen_side,
                )
            else:
                command, left_command_duty, right_command_duty, last_seen_side = line_control(
                    None,
                    last_seen_side,
                )

            if left_fresh and right_fresh:
                left_motor.set_output(left_command_duty)
                right_motor.set_output(right_command_duty)
                left_duty = left_motor.current_duty
                right_duty = right_motor.current_duty
            else:
                left_motor.stop()
                right_motor.stop()
                left_duty = 0.0
                right_duty = 0.0

            print(
                (
                    f"\rcmd:{command:<12} "
                    f"| light {str(light['value']):>4} thr {RIGHT_TURN_THRESHOLD:>4} "
                    f"| AMA0 {round(left['filtered_speed']):>4} pwm {left_duty:+.3f} "
                    f"| AMA2 {round(right['filtered_speed']):>4} pwm {right_duty:+.3f} "
                    f"| {left['status']} / {right['status']} / {light['status']}   "
                ),
                end="",
                flush=True,
            )
            time.sleep(0.02)
    finally:
        left_motor.stop()
        right_motor.stop()
        stop_all_pwm()
        left_reader.stop()
        right_reader.stop()
        light_reader.stop()
        left_reader.join(timeout=1.0)
        right_reader.join(timeout=1.0)
        light_reader.join(timeout=1.0)
        print()


if __name__ == "__main__":
    main()
