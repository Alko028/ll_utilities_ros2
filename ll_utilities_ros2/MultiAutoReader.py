import sys
import time
import threading
from collections import deque

from ColorV2 import SensorUART as ColorSensorV2Reader
from DistanceV2 import SensorUART as DistanceSensorV2Reader
from ForceV2 import SensorUART as ForceSensorV2Reader
from MotorV2 import MotorUART
from shared_pwm import stop_all_pwm


PORT = "/dev/ttyAMA0"
PORTC = "/dev/ttyAMA1"
PORTA = "/dev/ttyAMA2"
PORTB = "/dev/ttyAMA3"

KNOWN_DEVICE_IDS = {48, 49, 61, 62, 63, 65}
DEVICE_NAMES = {
    48: "Medium Motor",
    49: "Large Motor",
    65: "Small Motor",
    61: "Color Sensor",
    62: "Distance Sensor",
    63: "Force Sensor",
}
DEVICE_READERS = {
    48: MotorUART,
    49: MotorUART,
    61: ColorSensorV2Reader,
    62: DistanceSensorV2Reader,
    63: ForceSensorV2Reader,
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
    48: 2,
    49: 2,
    61: 2,
    62: 2,
    63: 2,
    65: 2,
}


ACTIVE_TIMEOUTS = {
    48: 0.1,
    49: 0.1,
    61: 0.1,
    62: 0.1,
    63: 0.05,
    65: 0.1,
}


class MultiPortState:
    def __init__(self, label, port, mode=None):
        self.label = label
        self.port = port
        self.mode = mode
        self.device_id = None
        self.device_name = "Waiting..."
        self.status = "Starting..."
        self.messages = deque(maxlen=4)
        self.lock = threading.Lock()

    def update_status(self, status):
        with self.lock:
            self.status = status

    def update_device(self, device_id):
        with self.lock:
            self.device_id = device_id
            self.device_name = DEVICE_NAMES.get(device_id, "Unknown Device")

    def update_mode(self, mode):
        with self.lock:
            self.mode = mode

    def push_message(self, message):
        with self.lock:
            self.messages.appendleft(message)
            self.status = "Reading"

    def snapshot(self):
        with self.lock:
            return {
                "label": self.label,
                "port": self.port,
                "mode": self.mode,
                "device_id": self.device_id,
                "device_name": self.device_name,
                "status": self.status,
                "messages": list(self.messages),
            }


class MultiPortReader(threading.Thread):
    def __init__(self, state, stop_event):
        super().__init__(daemon=True)
        self.state = state
        self.stop_event = stop_event
        self.reader = None

    def detect_device_id(self):
        while not self.stop_event.is_set():
            stop_all_pwm()
            probe = MotorUART(self.state.port)
            ser = probe.open_serial(2400, 0.2)
            ser.reset_input_buffer()

            self.state.update_status("Detecting device...")
            start_time = time.time()
            redo_handshake = False
            detected_id = None

            while time.time() - start_time < 5 and not self.stop_event.is_set():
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

            ser.write(b"\x04")
            ser.flush()
            time.sleep(0.1)
            ser.close()

            if detected_id is not None:
                self.state.update_device(detected_id)
                return detected_id

            time.sleep(0.1 if redo_handshake else 0.2)

        return None

    def initialize_detected_device(self, device_id):
        reader_class = DEVICE_READERS.get(device_id)
        if reader_class is None:
            return None

        if device_id in (48, 49, 65):
            stop_all_pwm()

        reader = reader_class(self.state.port)
        reader.device_id = device_id
        reader.ser = reader.open_serial(115200, ACTIVE_TIMEOUTS.get(device_id, 0.1))
        reader.ser.reset_input_buffer()
        self.state.update_status("Initialized")
        return reader

    def close_reader(self):
        if self.reader is not None:
            self.reader.close()
            self.reader = None
        stop_all_pwm()

    def run(self):
        try:
            while not self.stop_event.is_set():
                device_id = self.detect_device_id()
                if device_id is None:
                    break

                selected_mode = self.state.mode
                if selected_mode is None:
                    selected_mode = DEFAULT_MODES.get(device_id)
                    self.state.update_mode(selected_mode)

                self.reader = self.initialize_detected_device(device_id)
                if self.reader is None or selected_mode is None:
                    self.state.update_status("Unsupported device")
                    return

                last_valid_time = time.time()
                self.state.update_status("Reading")

                while not self.stop_event.is_set():
                    data, value = self.reader.read_packet_and_data(selected_mode)
                    if data:
                        last_valid_time = time.time()
                        message = None
                        if hasattr(self.reader, "format_reading"):
                            message = self.reader.format_reading(selected_mode, data, value)
                        if message is not None:
                            self.state.push_message(message)
                        continue

                    if time.time() - last_valid_time >= IDLE_TIMEOUTS.get(device_id, 2):
                        self.state.update_status("Reinitializing...")
                        self.close_reader()
                        break
        finally:
            self.close_reader()


def format_panel_lines(state):
    snapshot = state.snapshot()
    lines = [
        snapshot["label"],
        f"Port: {snapshot['port']}",
        f"Device: {snapshot['device_name']}",
        f"ID: {snapshot['device_id']}",
        f"Mode: {snapshot['mode']}",
        f"Status: {snapshot['status']}",
        "",
    ]

    messages = snapshot["messages"]
    if messages:
        lines.extend(messages)
    else:
        lines.append("RX HEX:")

    while len(lines) < 11:
        lines.append("")

    return lines


def render_display(states):
    column_width = 44
    panels = [format_panel_lines(state) for state in states]
    row_count = max(len(panel) for panel in panels)

    output_lines = []
    for row_index in range(row_count):
        row = []
        for panel in panels:
            text = panel[row_index] if row_index < len(panel) else ""
            row.append(text.ljust(column_width))
        output_lines.append(" | ".join(row).rstrip())

    sys.stdout.write("\x1b[H\x1b[J")
    sys.stdout.write("\n".join(output_lines))
    sys.stdout.write("\n")
    sys.stdout.flush()


def main():
    stop_event = threading.Event()
    states = [
        MultiPortState("PORT 1", PORT),
        MultiPortState("PORT 2", PORTC),
        MultiPortState("PORT 3", PORTA, 2),
        MultiPortState("PORT 4", PORTB, 1),
    ]
    workers = [MultiPortReader(state, stop_event) for state in states]

    for worker in workers:
        worker.start()

    sys.stdout.write("\x1b[2J")
    sys.stdout.flush()

    try:
        while True:
            render_display(states)
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        for worker in workers:
            worker.join(timeout=1.0)
        render_display(states)


if __name__ == "__main__":
    main()
