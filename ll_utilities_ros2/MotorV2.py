import time
import serial


PORT = "/dev/ttyAMA0"
PORTC = "/dev/ttyAMA1"
PORTA = "/dev/ttyAMA2"
PORTB = "/dev/ttyAMA3"


class MotorUART:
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

        seconds = 3
        t0 = time.time()

        while time.time() - t0 < seconds:
            data = self.ser.read(64)
            if data and int(data[0]) == 64:
                self.device_id = int(data[1])

        self.ser.write(b"\x04")
        self.ser.flush()

        self.ser = self.open_serial(115200, 0.1, port)
        self.ser.reset_input_buffer()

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
            one_byte = self.ser.read(1)
            if not one_byte:
                idle_count += 1
                if idle_count >= 50:
                    return None
                continue

            if one_byte[0] != header_byte:
                idle_count += 1
                if idle_count >= 50:
                    return None
                continue

            remaining = self.ser.read(packet_size - 1)
            if len(remaining) != packet_size - 1:
                idle_count += 1
                if idle_count >= 50:
                    return None
                continue

            return one_byte + remaining

    def decode_mode1_speed(self, data):
        return data[1] - 256 if data[1] > 127 else data[1]

    def decode_mode2_degree(self, data):
        degree = (
            data[1]
            + (data[2] * 255)
            + (data[3] * (255 ** 2))
            + (data[4] * (255 ** 3))
        )

        if data[4] >= 128:
            degree -= 1 + 255 + (255 ** 2) + (255 ** 3) + (255 ** 4)

        return degree

    def decode_mode3_absdegree(self, data):
        value = data[1]
        sign = data[2]

        if sign == 0x00:
            return value
        if sign == 0xFF:
            return value - 256
        return value

    def format_reading(self, mode, data, value):
        mode = int(mode)
        match mode:
            case 1:
                return f"speed {value}"
            case 2:
                return f"degree {value}"
            case 3:
                return f"absdegree {value}"
        return None

    def read_packet_and_data(self, mode):
        mode = int(mode)
        for _ in range(3):
            self.mode_selection(mode)
            match mode:
                case 1:
                    data = self.read_packet_from_header(0xC1, 3)
                    if data is not None:
                        return data, self.decode_mode1_speed(data)
                case 2:
                    data = self.read_packet_from_header(0xD2, 6)
                    if data is not None:
                        return data, self.decode_mode2_degree(data)
                case 3:
                    data = self.read_packet_from_header(0xCB, 4)
                    if data is not None:
                        return data, self.decode_mode3_absdegree(data)
                case _:
                    return None, None
            time.sleep(0.02)
        return None, None

    def close(self):
        if self.ser is not None:
            self.ser.close()
            self.ser = None
