import time, serial, threading
from gpiozero import PWMOutputDevice
from time import sleep

PORT = "/dev/ttyAMA0"
PORTA = "/dev/ttyAMA2"
PORTB = "/dev/ttyAMA3"

class MotorController:
    def __init__(self):
        self.LF = PWMOutputDevice(6) #12
        self.LB = PWMOutputDevice(18)
        self.RF = PWMOutputDevice(16) #13
        self.RB = PWMOutputDevice(19)
        
    # -- Define Function for Motor-------

    def uart0(self, speed, duration):

        self.speed = speed
        self.duration = duration

        self.LF.value = speed
        # self.LB.value = speed
        self.RF.value = 0
        # self.RB.value = 0

        sleep(duration)

    def uart1(self, speed, duration):

        self.speed = speed
        self.duration = duration

        # self.LF.value = 0
        self.LB.value = 0
        # self.RF.value = speed
        self.RB.value = speed

        sleep(duration)
        
    def multiport(self, speed, duration):

        self.speed = speed
        self.duration = duration

        self.LF.value = speed
        self.LB.value = 0
        self.RF.value = 0
        self.RB.value = 0

        sleep(duration)


class SensorUART:
    def __init__(self):
        self.device_id = None
        self.ser = None
        self.motor = MotorController()
        
    
    def get_device_id(self):
        return self.device_id      

        
    def open_serial(self, baudrate, timeout, port):
        self.port = port
        return serial.Serial(
                self.port,
                baudrate=baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=timeout
            )
    # --- Step 1: Initialization stage (2400bps) ---    
    def initialize(self, port):
        self.ser = self.open_serial(2400, timeout = 0.2, port = port)
        self.ser.reset_input_buffer()
        
        seconds = 5
        t0 = time.time()        

        # While waiting for time to run out during Initialization, get the device ID
        while time.time() - t0 < seconds:
            data = self.ser.read(64)
            if data:
                print("HEX: ", data.hex(" "))
                if int(data[0]) == 64:
                    self.device_id = int(data[1])

        self.ser.write(b"\x04") # Acknowledge Byte (More details found on websites that will be provided)
        self.ser.flush()
        
        # --- Step 2: Switch to normal communication (115200bps) ---
        self.ser = self.open_serial(115200, timeout = 0.05, port = port)
        self.ser.reset_input_buffer()


    # Mode selection in UART
    def mode_selection(self, mode):
        self.mode = int(mode)
        match mode:
            case 0:
                self.ser.write(b"\x02") # Watchdog function NACK Byte to keep the connection alive
            case 1:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x01\xbd") # Mode 1 selection command
            case 2:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x02\xbe") # Mode 2 selection command 
            case 3:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x03\xbf") # Mode 3 selection command
            case 4:
                self.ser.write(b"\x02")
                self.ser.write(b"\x43\x04\xb8")

    def print_hex_packet(self, packet_size, checksum_byte):
        data = b""
        while True:
            one_byte = self.ser.read(1)
            if one_byte:
                data += one_byte
                if len(data) > packet_size:
                    data = data[-packet_size:]
                if int(one_byte[0]) == checksum_byte:
                    print("HEX: ", data.hex(" "))
                    break
        return data
    
    def print_hex_header(self, packet_size, header_byte):
        data = None
        while True:
            one_byte = self.ser.read(1)
            if one_byte:
                if int(one_byte[0]) == header_byte:
                    remaining_data = self.ser.read(packet_size - 1)
                    if remaining_data:
                        data = one_byte + remaining_data
                        print("HEX: ", data.hex(" "))
                        break

        return data


    # Lego SPIKE Prime Force Sensor Modes 
    def force_sensor(self, s):
        formode = self.mode
        data = None
        match formode:
            case 0:
                data = self.print_hex_header(3, 0xC0)
                if data:
                    s = "Force\t"
                    self.motor.multiport(1, 0.001)
                    formodecheck = int(data[0])
                    if formodecheck == 192:
                        s += str(int(data[1]))

            case 1:
                data = self.print_hex_header(3, 0xC1)
                if data:
                    s = "Force\t"
                    self.motor.multiport(1, 0.001)
                    formodecheck = int(data[0])
                    if formodecheck == 193:
                        force = int(data[1]) 
                        match force:
                            case 0:
                                s += "force not detected"        

                            case 1:
                                s += "force detected!"
        if data:
            s += "\t" + data.hex(" ")
            print(s) 

    # Lego SPIKE Prime Color Sensor Modes    
    def color_sensor(self, s):
        colmode = self.mode
        data = None
        match colmode:
                case 0:
                    data = self.print_hex_header(6, 0x46)
                    if data:
                        s = "Color\t"
                        # Take this as a motor spinning at full speed, with a 0.01s of refresh rate
                        self.motor.uart0(1, 0.001)
                        colormodecheck = int(data[3])
                        if colormodecheck == 192:
                            color = int(data[4])
                            # Indexes below are found as a specific table, (due to original source not found anymore), will be creating it somehow
                            match color:
                                case 0:
                                    s += "Black"
                                case 1:
                                    s += "Violet"
                                case 3:
                                    s += "Blue"
                                case 4:
                                    s += "Light Blue"
                                case 5:
                                    s += "Green"
                                case 7:
                                    s += "Yellow"
                                case 9:
                                    s += "Red"
                                case 10:
                                    s += "White"
                                case 255:
                                    s += "Color not detected" 
                            
                case 1:
                    data = self.print_hex_header(6, 0x46)
                    if data:
                        s = "Color\t"
                        # Take this as a motor spinning at full speed, with a 0.01s of refresh rate
                        self.motor.multiport(1, 0.001)
                        colormodecheck = int(data[3])
                        if colormodecheck == 193:
                            rfl = int(data[4])
                            s += "Reflected Light Intensity\t" + str(rfl)

                case 2:
                    data = self.print_hex_header(6, 0x46)
                    if data:
                        s = "Color\t"
                        # Take this as a motor spinning at full speed, with a 0.01s of refresh rate
                        self.motor.multiport(1, 0.001)
                        colormodecheck = int(data[3])
                        if colormodecheck == 194:
                            abl = int(data[4])
                            s += "Ambient Light Intensity\t" + str(abl) 
        if data:
            s += "\t" + data.hex(" ")
            print(s)  
 
    
    # Lego SPIKE Prime Distance Sensor (2 modes discovered)
    def distance_sensor(self, s):
        distmode = self.mode 
        data = None
        match distmode:
                case 0:
                    data = self.print_hex_header(6, 0x46)
                    if data:
                        s = "Distance\t"
                        self.motor.multiport(1, 0.001)
                        distmodecheck = int(data[3])
                        if distmodecheck == 200:  
                            distance = int(data[4])
                            if distance == 255:
                                s += "Unable to determine distance"
                            else:
                                s += str(distance) + " mm"
                    
                case 1:    
                    data = self.print_hex_header(6, 0x46)
                    if data:
                        s = "Distance\t"
                        self.motor.multiport(1, 0.001)
                        distmodecheck = int(data[3])
                        if distmodecheck == 201:  
                            distance = int(data[4])
                            if distance == 255:
                                s += "Unable to determine distance"
                            else:
                                s += str(distance) + " mm"
        if data:
            s += "\t" + data.hex(" ")
            print(s)  

    # Lego SPIKE Prime Motor (Applies to all 3 motor sizing)    
    def motor_sensor(self, s):
        data = None
        motmode = self.mode
        match motmode:
                case 0:
                    self.motor.multiport(0.4, 0.02)
                    '''
                case 1:
                    data = self.print_hex_header(3, 0xC1)
                    if data:
                        s = "Motor\t"
                        motmodecheck = int(data[0])
                        if motmodecheck == 193:
                            self.motor.multiport(0.4, 0.02)
                            speed_data = int(data[1]) - 256 
                            if data[1] > 127:
                                
                            else: 
                                data[1]
                            s += "Speed\t" + str(speed_data)
                    '''
                case 2:
                    data = self.print_hex_header(6, 0xd2)
                    if data:
                        s = "Motor\t"                     
                        motmodecheck = int(data[0])
                        if motmodecheck == 210:
                            self.motor.multiport(0.4, 0.02)
                            two_bytes = data[1:4]
                            final_value = int.from_bytes(two_bytes, byteorder='little', signed=True)
                            s += "Position\t" + str(final_value)
                
                case 3:
                    data = self.print_hex_header(4, 0xcb)
                    if data:
                        s = "Motor\t"
                        motmodecheck = int(data[0])
                        if motmodecheck == 203:
                            self.motor.multiport(0.4, 0.02)
                            det = int(data[2])
                            if det == 0:
                                posang = int(data[1])
                                s += "Angular Position\t" + str(posang) + " deg\t"
                            elif det == 255:
                                negang = (int(data[1])-255)
                                s += "Angular Position\t" + str(negang) + " deg\t"
        if data:
            s += "\t" + data.hex(" ")
            print(s) 

    # Full Function Code here
    def main(self, dmode, port):
        self.initialize(port)
        device_id = self.get_device_id()
        self.dmode = dmode
        print("Start polling (expect non-zero bytes from sensor)")
        while True:
            match dmode:
                case 0:
                    self.mode_selection(0)
                case 1:
                    self.mode_selection(1)
                case 2:
                    self.mode_selection(2)
                case 3:
                    self.mode_selection(3)
                case 4:
                    self.mode_selection(4)

            match device_id:
                case 61:
                    self.color_sensor(s = " ")
                case 62:
                    self.distance_sensor(s = " ")
                case 63:
                    self.force_sensor(s = " ")
                case 48 | 49 | 65:
                    self.motor_sensor(s = " ")
    

    
if __name__ == "__main__":
    t1 = threading.Thread(target=SensorUART().main(1,PORTB))
    # t2 = threading.Thread(target=SensorUART().main(0,PORTA))

    t1.start()
    # t2.start()

    t1.join()
    # t2.join() 