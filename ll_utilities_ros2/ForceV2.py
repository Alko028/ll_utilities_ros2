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

        seconds = 2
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
        match mode:
            case 0:
                return f"force {value} N"
            case 1:
                if value == 1:
                    return "detected"
                return "not detected"
        return None

    def read_packet_and_data(self, mode):
        mode = int(mode)
        self.mode_selection(mode)
        self.set_pwm()

        match mode:
            case 0:
                data = self.read_packet_from_header(0xC0, 3)
                if data is None:
                    self.stop_pwm()
                    return None, None
                value = int(data[1]) / 10
                return data, value
            case 1:
                data = self.read_packet_from_header(0xC1, 3)
                if data is None:
                    self.stop_pwm()
                    return None, None
                value = int(data[1])
                return data, value

        self.stop_pwm()
        return None, None

    def close(self):
        self.stop_pwm()
        if self.ser is not None:
            self.ser.close()
            self.ser = None
