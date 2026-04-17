import time
import serial

try:
    from .shared_pwm import PWM_A, PWM_B, PWM_C, PWM_D, PWM_E, PWM_F, PWM_G, PWM_H, PWM_LEVEL
except ImportError:
    from shared_pwm import PWM_A, PWM_B, PWM_C, PWM_D, PWM_E, PWM_F, PWM_G, PWM_H, PWM_LEVEL


PORT = "/dev/ttyAMA0"
PORTC = "/dev/ttyAMA1"
PORTA = "/dev/ttyAMA2"
PORTB = "/dev/ttyAMA3"


class SensorUART:
    def __init__(self, port=PORTA):
        self.port = port
        self.device_id = None
        self.ser = None
        self.mode = None

    def open_serial(self, baudrate, timeout, port=None):
        if port is not None:
            self.port = port
        return serial.Serial(
            self.port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
        )

    def initialize(self, port=None):
        self.ser = self.open_serial(2400, 0.2, port)
        self.ser.reset_input_buffer()

        seconds = 5
        t0 = time.time()

        while time.time() - t0 < seconds:
            data = self.ser.read(64)
            if data and int(data[0]) == 64:
                self.device_id = int(data[1])

        self.ser.write(b"\x04")
        self.ser.flush()

        self.ser = self.open_serial(115200, 0.05, port)
        self.ser.reset_input_buffer()

    def pwm_pair(self):
        if self.port == PORT:
            return PWM_C, PWM_D
        if self.port == PORTC:
            return PWM_G, PWM_H
        if self.port == PORTA:
            return PWM_A, PWM_B
        if self.port == PORTB:
            return PWM_E, PWM_F
        return PWM_A, PWM_B

    def mode_selection(self, mode):
        self.mode = int(mode)
        match self.mode:
            case 0:
                self.ser.write(b"\x02")
            case 1:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x01\xbd")
            case 2:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x02\xbe")
            case 3:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x03\xbf")
            case 4:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x04\xb8")

    def read_packet_from_header(self, header_byte, packet_size):
        idle_count = 0
        while True:
            data = self.ser.read(64)
            if not data:
                idle_count += 1
                if idle_count >= 50:
                    return None
                continue

            header_index = data.find(bytes([header_byte]))
            if header_index != -1 and len(data) >= header_index + packet_size:
                return data[header_index:header_index + packet_size]
            idle_count += 1
            if idle_count >= 50:
                return None

    def set_pwm(self):
        forward_pin, reverse_pin = self.pwm_pair()
        forward_pin.value = PWM_LEVEL
        reverse_pin.value = 0

    def stop_pwm(self):
        forward_pin, reverse_pin = self.pwm_pair()
        forward_pin.value = 0
        reverse_pin.value = 0

    def format_reading(self, mode, data, value):
        mode = int(mode)
        if data[4] == 0xFF and data[5] == 0xFF:
            return "out of range"

        match mode:
            case 0:
                if 2000 > value > 40:
                    return f"distance {value}"
                return "out of range"
            case 1:
                if 300 > value > 40:
                    return f"fast distance {value}"
                return "out of range"
        return None

    def read_packet_and_data(self, mode):
        mode = int(mode)
        self.mode_selection(mode)
        self.set_pwm()

        match mode:
            case 0 | 1:
                data = self.read_packet_from_header(0x46, 7)
                if data is None:
                    self.stop_pwm()
                    return None, None
                distance = int(data[4]) + (int(data[5]) * (16 ** 2))
                return data, distance

        self.stop_pwm()
        return None, None

    def close(self):
        self.stop_pwm()
        if self.ser is not None:
            self.ser.close()
            self.ser = None
