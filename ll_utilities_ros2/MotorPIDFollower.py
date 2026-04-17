import sys
import time
import threading

from MotorV2 import MotorUART, PORT, PORTA, PORTB
from shared_pwm import PWM_A, PWM_B, PWM_C, PWM_D, stop_all_pwm


PWM_PAIRS = {
    "AB": (PWM_C, PWM_D),
    "CD": (PWM_A, PWM_B),
}

PORT_NAMES = {
    "PORT": PORT,
    "PORTA": PORTA,
    "PORTB": PORTB,
}

MOTOR_DEVICE_IDS = {48, 49, 65}
IDLE_TIMEOUT = 2.0
MAX_MOTOR_SPEED = 125.0
FOLLOWER_SPEED_AT_FULL_DUTY = 300.0
MAX_DUTY_STEP = 0.02


def resolve_port(name):
    return PORT_NAMES.get(name.upper(), name)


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
        self.pair_name = pair_name
        self.current_duty = 0.0

    def set_output(self, duty):
        duty = max(-1.0, min(1.0, duty))
        delta = duty - self.current_duty
        if delta > MAX_DUTY_STEP:
            duty = self.current_duty + MAX_DUTY_STEP
        elif delta < -MAX_DUTY_STEP:
            duty = self.current_duty - MAX_DUTY_STEP

        self.current_duty = duty
        if self.current_duty >= 0:
            self.forward_pin.value = self.current_duty
            self.reverse_pin.value = 0
        else:
            self.forward_pin.value = 0
            self.reverse_pin.value = -self.current_duty

    def stop(self):
        self.forward_pin.value = 0
        self.reverse_pin.value = 0
        self.current_duty = 0.0


class MotorSpeedReader(threading.Thread):
    def __init__(self, name, port, mode=1):
        super().__init__(daemon=True)
        self.name = name
        self.port = port
        self.mode = mode
        self.reader = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.speed = 0
        self.device_id = None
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
        self.device_id = self.detect_motor()
        if self.device_id is None:
            with self.lock:
                self.status = "Detecting motor..."
            return False

        self.reader = MotorUART(self.port)
        self.reader.device_id = self.device_id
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
                "status": self.status,
                "device_id": self.device_id,
                "last_update": self.last_update,
            }

    def stop(self):
        self.stop_event.set()


def parse_args():
    leader_port = resolve_port(sys.argv[1]) if len(sys.argv) > 1 else PORT
    follower_port = resolve_port(sys.argv[2]) if len(sys.argv) > 2 else PORTA
    follower_pair = sys.argv[3].upper() if len(sys.argv) > 3 else "CD"

    if follower_pair not in PWM_PAIRS:
        raise SystemExit("PWM pair must be AB or CD")

    return leader_port, follower_port, follower_pair


def target_speed_to_duty(speed):
    magnitude = abs(int(speed))
    if magnitude < 5:
        return 0.0

    duty = min(magnitude / FOLLOWER_SPEED_AT_FULL_DUTY, 1.0)
    return duty if speed > 0 else -duty


def drive_follower(controller, pid, target_speed, measured_speed, now):
    error = target_speed - measured_speed

    if abs(target_speed) < 5:
        pid.reset()
        controller.stop()
        return 0.0

    target_duty = target_speed_to_duty(target_speed)
    correction = pid.update(error, now)
    duty = max(-1.0, min(1.0, target_duty + correction))
    if target_duty >= 0:
        duty = min(duty, target_duty)
    else:
        duty = max(duty, target_duty)
    controller.set_output(duty)
    return duty


def main():
    leader_port, follower_port, follower_pair = parse_args()

    stop_all_pwm()
    leader_reader = MotorSpeedReader("Leader", leader_port, 1)
    follower_reader = MotorSpeedReader("Follower", follower_port, 1)
    leader_pair = "AB" if follower_pair == "CD" else "CD"
    leader_motor = HBridgeMotor(leader_pair)
    follower_motor = HBridgeMotor(follower_pair)
    pid_leader_to_follower = PIDController()
    pid_follower_to_leader = PIDController()

    leader_reader.start()
    follower_reader.start()

    try:
        while True:
            now = time.time()
            leader = leader_reader.snapshot()
            follower = follower_reader.snapshot()

            leader_fresh = now - leader["last_update"] < 1.0
            follower_fresh = now - follower["last_update"] < 1.0

            if leader_fresh and follower_fresh:
                leader_speed = leader["speed"]
                follower_speed = follower["speed"]

                if abs(leader_speed) < 5 and abs(follower_speed) < 5:
                    pid_leader_to_follower.reset()
                    pid_follower_to_leader.reset()
                    leader_motor.stop()
                    follower_motor.stop()
                    active = "idle"
                    leader_duty = 0.0
                    follower_duty = 0.0
                else:
                    if abs(leader_speed) >= abs(follower_speed):
                        active = "AMA0->AMA2"
                        leader_motor.stop()
                        pid_follower_to_leader.reset()
                        leader_duty = 0.0
                        follower_duty = drive_follower(
                            follower_motor,
                            pid_leader_to_follower,
                            leader_speed,
                            follower_speed,
                            now,
                        )
                    else:
                        active = "AMA2->AMA0"
                        follower_motor.stop()
                        pid_leader_to_follower.reset()
                        follower_duty = 0.0
                        leader_duty = drive_follower(
                            leader_motor,
                            pid_follower_to_leader,
                            follower_speed,
                            leader_speed,
                            now,
                        )
            else:
                pid_leader_to_follower.reset()
                pid_follower_to_leader.reset()
                leader_motor.stop()
                follower_motor.stop()
                active = "waiting"
                leader_duty = 0.0
                follower_duty = 0.0

            print(
                (
                    f"\rAMA0 {leader_port}: {leader['speed']:>4} "
                    f"| AMA2 {follower_port}: {follower['speed']:>4} "
                    f"| PWM {leader_pair}: {leader_duty:+.3f} "
                    f"| PWM {follower_pair}: {follower_duty:+.3f} "
                    f"| {active} "
                    f"| {leader['status']} / {follower['status']}"
                ),
                end="",
                flush=True,
            )
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        leader_motor.stop()
        follower_motor.stop()
        stop_all_pwm()
        leader_reader.stop()
        follower_reader.stop()
        leader_reader.join(timeout=1.0)
        follower_reader.join(timeout=1.0)
        print()


if __name__ == "__main__":
    main()
