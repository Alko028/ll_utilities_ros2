import select
import sys
import termios
import time
import tty

from shared_pwm import (
    PWM_A,
    PWM_B,
    PWM_C,
    PWM_D,
    PWM_E,
    PWM_F,
    PWM_G,
    PWM_H,
    stop_all_pwm,
)


MOTOR_PAIRS = {
    1: (PWM_A, PWM_B),
    2: (PWM_C, PWM_D),
    3: (PWM_E, PWM_F),
    4: (PWM_G, PWM_H),
}

MAX_DUTY_STEP = 0.02
DEFAULT_DUTY = 0.45


class HBridgeMotor:
    def __init__(self, forward_pin, reverse_pin):
        self.forward_pin = forward_pin
        self.reverse_pin = reverse_pin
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


def read_key():
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1).lower()
    return None


def apply_command(command, motors):
    if command == "w":
        for motor in motors.values():
            motor.set_output(DEFAULT_DUTY)
    elif command == "s":
        for motor in motors.values():
            motor.set_output(-DEFAULT_DUTY)
    elif command == "a":
        motors[1].set_output(-DEFAULT_DUTY)
        motors[2].set_output(DEFAULT_DUTY)
        motors[3].set_output(-DEFAULT_DUTY)
        motors[4].set_output(DEFAULT_DUTY)
    elif command == "d":
        motors[1].set_output(DEFAULT_DUTY)
        motors[2].set_output(-DEFAULT_DUTY)
        motors[3].set_output(DEFAULT_DUTY)
        motors[4].set_output(-DEFAULT_DUTY)
    else:
        for motor in motors.values():
            motor.stop()


def main():
    motors = {
        index: HBridgeMotor(forward_pin, reverse_pin)
        for index, (forward_pin, reverse_pin) in MOTOR_PAIRS.items()
    }
    command = " "

    stop_all_pwm()
    old_settings = termios.tcgetattr(sys.stdin.fileno())
    tty.setcbreak(sys.stdin.fileno())

    try:
        while True:
            key = read_key()
            if key == "q":
                break
            if key in {"w", "a", "s", "d", " "}:
                command = key

            apply_command(command, motors)
            print(
                (
                    f"\rcmd:{command or ' '} "
                    f"| M1 {motors[1].current_duty:+.2f} "
                    f"| M2 {motors[2].current_duty:+.2f} "
                    f"| M3 {motors[3].current_duty:+.2f} "
                    f"| M4 {motors[4].current_duty:+.2f}   "
                ),
                end="",
                flush=True,
            )
            time.sleep(0.02)
    finally:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_settings)
        stop_all_pwm()
        print()


if __name__ == "__main__":
    main()
