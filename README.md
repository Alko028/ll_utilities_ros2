[README.md](https://github.com/user-attachments/files/26812099/README.md)
# ll_utilities_ros2

ROS 2 package for the LL utilities project.

Current scope:
- auto-detect sensor node per UART port
- 4-port sensor launch
- motor driver node
- keyboard speed command node
- motor speed feedback topic

## Workspace Setup

Build:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Desktop/ros2_ws
colcon build --packages-select ll_utilities_ros2
source ~/Desktop/ros2_ws/install/setup.bash
```

For every new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Desktop/ros2_ws/install/setup.bash
```

## Port Mapping

Current naming used in ROS2:
- `PORT 1` -> `AMA0` -> `/dev/ttyAMA0`
- `PORT 2` -> `AMA1` -> `/dev/ttyAMA1`
- `PORT 3` -> `AMA2` -> `/dev/ttyAMA2`
- `PORT 4` -> `AMA3` -> `/dev/ttyAMA3`

PWM mapping paired to each UART port:
- `PORT 1` / `AMA0` -> `GPIO18 / GPIO19`
- `PORT 2` / `AMA1` -> `GPIO20 / GPIO21`
- `PORT 3` / `AMA2` -> `GPIO12 / GPIO13`
- `PORT 4` / `AMA3` -> `GPIO6 / GPIO16`

Supported sensor types:
- motor
- color sensor
- distance sensor
- force sensor

## Main Nodes

Fixed known sensor node:

```bash
ros2 run ll_utilities_ros2 sensor_node
```

Single-port auto-detect node:

```bash
ros2 run ll_utilities_ros2 port_sensor_node
```

Motor driver:

```bash
ros2 run ll_utilities_ros2 motor_driver_node
```

Keyboard speed command node:

```bash
ros2 run ll_utilities_ros2 keyboard_speed_node
```

## Multi-Port Sensor Launch

Run sensor auto-detection on all 4 ports:

```bash
ros2 launch ll_utilities_ros2 multi_port_sensors.launch.py
```

This starts:
- one `port_sensor_node` for `PORT 1`
- one `port_sensor_node` for `PORT 2`
- one `port_sensor_node` for `PORT 3`
- one `port_sensor_node` for `PORT 4`

Published topics:
- `/port/port1/sensor_data`
- `/port/port2/sensor_data`
- `/port/port3/sensor_data`
- `/port/port4/sensor_data`

Read them with:

```bash
ros2 topic echo /port/port1/sensor_data
```

```bash
ros2 topic echo /port/port2/sensor_data
```

```bash
ros2 topic echo /port/port3/sensor_data
```

```bash
ros2 topic echo /port/port4/sensor_data
```

## Single Port Auto-Detect Example

Example: auto-detect whatever is connected on `PORT 3` (`AMA2`):

```bash
ros2 run ll_utilities_ros2 port_sensor_node --ros-args -p port:=/dev/ttyAMA2 -p mode_override:=-1 -p publish_hz:=10.0 -p verbose:=true
```

Parameters:
- `port`
- `mode_override`
- `publish_hz`
- `verbose`

`mode_override := -1` means use the default mode for the detected device.

## Sensor Data Topic Format

Topic type:

```bash
std_msgs/msg/Int64MultiArray
```

With `verbose:=true`:
- `[sensor_type_id, mode, device_id, value]`

With `verbose:=false`:
- `[sensor_type_id, mode, device_id, raw_byte_0, raw_byte_1, ...]`

Sensor type ids:
- `motor = 1`
- `color = 2`
- `distance = 3`
- `force = 4`

## Motor Control

The ROS2 motor control path is:

- `keyboard_speed_node` publishes `/motor_command`
- `motor_driver_node` subscribes to `/motor_command`
- `motor_driver_node` drives the PWM outputs
- `motor_driver_node` reads motor speed feedback
- `motor_driver_node` publishes `/motor_speed`

### Keyboard Control

Run:

```bash
ros2 run ll_utilities_ros2 keyboard_speed_node
```

Keys:
- `w` increase both motors
- `s` decrease both motors
- `a` steer left
- `d` steer right
- `space` stop
- `q` quit

Published topic:

```bash
/motor_command
```

Message type:

```bash
std_msgs/msg/Int64MultiArray
```

Payload:
- `[left_target_speed, right_target_speed]`

### Motor Driver

Run:

```bash
ros2 run ll_utilities_ros2 motor_driver_node
```

Useful parameters:
- `left_motor_port`
- `right_motor_port`
- `max_speed_target`
- `max_duty`
- `max_duty_step`
- `command_timeout`
- `control_hz`
- `speed_at_full_duty`
- `speed_kp`
- `speed_ki`
- `speed_kd`
- `speed_output_limit`
- `sync_kp`
- `sync_ki`
- `sync_kd`
- `sync_output_limit`

Example:

```bash
ros2 run ll_utilities_ros2 motor_driver_node --ros-args -p left_motor_port:=/dev/ttyAMA0 -p right_motor_port:=/dev/ttyAMA2
```

The node supports any UART motor port pair as long as the UART-to-PWM mapping above is used.

### Motor Speed Feedback

Topic:

```bash
/motor_speed
```

Message type:

```bash
std_msgs/msg/Int64MultiArray
```

Payload:
- `data[0]` = left raw speed
- `data[1]` = right raw speed
- `data[2]` = left filtered speed
- `data[3]` = right filtered speed

Read it with:

```bash
ros2 topic echo /motor_speed
```

## Typical Motor Test

Terminal 1:

```bash
ros2 run ll_utilities_ros2 motor_driver_node --ros-args -p left_motor_port:=/dev/ttyAMA0 -p right_motor_port:=/dev/ttyAMA2
```

Terminal 2:

```bash
ros2 run ll_utilities_ros2 keyboard_speed_node
```

Terminal 3:

```bash
ros2 topic echo /motor_speed
```

## Standalone Python Scripts

The project also includes direct Python control scripts outside ROS 2 in:

```bash
~/Desktop/utilities/Control/
```

These are useful for hardware testing, tuning, and comparing behavior with the ROS 2 nodes.

### MultiAutoReader

File:

```bash
~/Desktop/utilities/Control/MultiAutoReader.py
```

What it does:
- scans the UART ports
- detects connected devices
- reads sensor or motor data continuously
- shows live terminal panels for each port

Run:

```bash
python3 ~/Desktop/utilities/Control/MultiAutoReader.py
```

### MotorWASDControl

File:

```bash
~/Desktop/utilities/Control/MotorWASDControl.py
```

What it does:
- drives the motors from keyboard input
- reads motor speed feedback
- applies closed-loop speed and sync PID control
- reads the distance sensor for forward blocking logic

Current fixed hardware mapping:
- motors: `AMA0` and `AMA2`
- distance sensor: `AMA1`

Run:

```bash
python3 ~/Desktop/utilities/Control/MotorWASDControl.py
```

### Linetracer

File:

```bash
~/Desktop/utilities/Control/Linetracer.py
```

What it does:
- runs the line-tracing controller
- reads motor speed feedback
- reads the color sensor in reflected-light mode
- drives the motors directly from the line-follow logic

Current fixed hardware mapping:
- motors: `AMA0` and `AMA2`
- light sensor: `AMA3`

Run:

```bash
python3 ~/Desktop/utilities/Control/Linetracer.py
```

### Other Direct Python Utilities

Additional utilities in the same folder:
- `MotorPIDFollower.py`
- `FourMotorControl.py`

Examples:

```bash
python3 ~/Desktop/utilities/Control/MotorPIDFollower.py
```

```bash
python3 ~/Desktop/utilities/Control/FourMotorControl.py
```

## Notes

- `port_sensor_node` is the recommended sensor node when the device type is not fixed in advance.
- `sensor_node` is still useful when the sensor type and mode are known ahead of time.
- `multi_port_sensors.launch.py` is the main entrypoint for 4-port sensor auto-detect.
- The sensor processes use lazy PWM objects in ROS 2 so multiple port nodes can run together without claiming every GPIO pin at import time.

## Relevant Files

- [port_sensor_node.py](/home/rpi3/Desktop/ros2_ws/src/ll_utilities_ros2/ll_utilities_ros2/port_sensor_node.py)
- [sensor_node.py](/home/rpi3/Desktop/ros2_ws/src/ll_utilities_ros2/ll_utilities_ros2/sensor_node.py)
- [motor_driver_node.py](/home/rpi3/Desktop/ros2_ws/src/ll_utilities_ros2/ll_utilities_ros2/motor_driver_node.py)
- [keyboard_speed_node.py](/home/rpi3/Desktop/ros2_ws/src/ll_utilities_ros2/ll_utilities_ros2/keyboard_speed_node.py)
- [multi_port_sensors.launch.py](/home/rpi3/Desktop/ros2_ws/src/ll_utilities_ros2/launch/multi_port_sensors.launch.py)
