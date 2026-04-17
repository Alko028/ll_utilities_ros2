import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int64MultiArray


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


class KeyboardSpeedNode(Node):
    def __init__(self):
        super().__init__("keyboard_speed_node")

        self.declare_parameter("step", 10)
        self.declare_parameter("turn_step", 10)
        self.declare_parameter("max_speed", 100)
        self.declare_parameter("publish_hz", 10.0)

        self.step = int(self.get_parameter("step").value)
        self.turn_step = int(self.get_parameter("turn_step").value)
        self.max_speed = int(self.get_parameter("max_speed").value)
        self.publish_hz = float(self.get_parameter("publish_hz").value)

        self.left_target = 0
        self.right_target = 0
        self.publisher_ = self.create_publisher(Int64MultiArray, "motor_command", 10)

        timer_period = 1.0 / self.publish_hz if self.publish_hz > 0 else 0.1
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.stdin_fd = sys.stdin.fileno()
        self.old_term = termios.tcgetattr(self.stdin_fd)
        tty.setcbreak(self.stdin_fd)

        self.get_logger().info(
            "Started keyboard_speed_node "
            "keys: w forward, s backward, a left, d right, space stop, q quit"
        )

    def read_key(self):
        ready, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not ready:
            return None
        return sys.stdin.read(1)

    def apply_key(self, key):
        if key == "w":
            self.left_target = clamp(self.left_target + self.step, -self.max_speed, self.max_speed)
            self.right_target = clamp(self.right_target + self.step, -self.max_speed, self.max_speed)
        elif key == "s":
            self.left_target = clamp(self.left_target - self.step, -self.max_speed, self.max_speed)
            self.right_target = clamp(self.right_target - self.step, -self.max_speed, self.max_speed)
        elif key == "a":
            self.left_target = clamp(self.left_target - self.turn_step, -self.max_speed, self.max_speed)
            self.right_target = clamp(self.right_target + self.turn_step, -self.max_speed, self.max_speed)
        elif key == "d":
            self.left_target = clamp(self.left_target + self.turn_step, -self.max_speed, self.max_speed)
            self.right_target = clamp(self.right_target - self.turn_step, -self.max_speed, self.max_speed)
        elif key == " ":
            self.left_target = 0
            self.right_target = 0
        elif key == "q":
            raise KeyboardInterrupt

    def timer_callback(self):
        key = self.read_key()
        if key is not None:
            self.apply_key(key)

        msg = Int64MultiArray()
        msg.data = [int(self.left_target), int(self.right_target)]
        self.publisher_.publish(msg)

        sys.stdout.write(
            f"\rleft_target={self.left_target:>4} right_target={self.right_target:>4}   "
        )
        sys.stdout.flush()

    def destroy_node(self):
        try:
            termios.tcsetattr(self.stdin_fd, termios.TCSADRAIN, self.old_term)
        except Exception:
            pass
        sys.stdout.write("\n")
        sys.stdout.flush()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardSpeedNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
