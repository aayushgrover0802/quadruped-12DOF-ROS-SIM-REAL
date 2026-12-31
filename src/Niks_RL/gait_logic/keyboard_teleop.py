"""Simple keyboard teleoperation node for the quadruped.

This node publishes body velocity commands on /cmd_vel.  It does not know
anything about legs, IK, or joint names; gait_node.py consumes /cmd_vel and
publishes /joint_command.

Run this node in a terminal that has keyboard focus.  A key press sets the
command, and the command automatically becomes zero if no key is received for
key_timeout seconds.
"""

import select
import sys
import termios
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop")

        self.declare_parameter("linear_speed", 0.02)
        self.declare_parameter("lateral_speed", 0.015)
        self.declare_parameter("angular_speed", 0.12)
        self.declare_parameter("key_timeout", 0.30)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.lateral_speed = float(self.get_parameter("lateral_speed").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)
        self.key_timeout = float(self.get_parameter("key_timeout").value)

        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.command = Twist()
        self.last_key_time = time.monotonic()
        self.old_terminal_settings = None
        self.terminal_ready = False
        self.last_display = None

        if sys.stdin.isatty():
            self.old_terminal_settings = termios.tcgetattr(sys.stdin)
            new_settings = termios.tcgetattr(sys.stdin)
            new_settings[3] &= ~(termios.ICANON | termios.ECHO)
            new_settings[6][termios.VMIN] = 0
            new_settings[6][termios.VTIME] = 0
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, new_settings)
            self.terminal_ready = True
        else:
            self.get_logger().error(
                "stdin is not a terminal; run keyboard_teleop in a normal terminal"
            )

        period = 1.0 / float(self.get_parameter("publish_rate_hz").value)
        self.timer = self.create_timer(period, self.tick)
        self.get_logger().info(
            "keyboard_teleop started; terminal keyboard control is active"
        )
        self.print_help()

    def set_command_for_key(self, key):
        command = Twist()

        if key == "w":
            command.linear.x = self.linear_speed
        elif key == "s":
            command.linear.x = -self.linear_speed
        elif key == "a":
            command.linear.y = self.lateral_speed
        elif key == "d":
            command.linear.y = -self.lateral_speed
        elif key == "q":
            command.angular.z = self.angular_speed
        elif key == "e":
            command.angular.z = -self.angular_speed
        elif key in (" ", "x"):
            command = Twist()
        else:
            return

        self.command = command
        self.last_key_time = time.monotonic()

    def read_keys(self):
        if not self.terminal_ready:
            return

        while select.select([sys.stdin], [], [], 0.0)[0]:
            key = sys.stdin.read(1).lower()
            self.set_command_for_key(key)

    def tick(self):
        self.read_keys()

        if time.monotonic() - self.last_key_time > self.key_timeout:
            self.command = Twist()

        self.publisher.publish(self.command)
        self.print_status()

    def command_label(self):
        vx = self.command.linear.x
        vy = self.command.linear.y
        wz = self.command.angular.z

        if abs(vx) < 1e-9 and abs(vy) < 1e-9 and abs(wz) < 1e-9:
            return "STOPPED"
        if vx > 0:
            return "FORWARD"
        if vx < 0:
            return "BACKWARD"
        if vy > 0:
            return "LEFT"
        if vy < 0:
            return "RIGHT"
        if wz > 0:
            return "TURNING COUNTER-CLOCKWISE"
        return "TURNING CLOCKWISE"

    def print_help(self):
        if not self.terminal_ready:
            return
        sys.stdout.write("\033[2J\033[H")
        sys.stdout.write("QUADRUPED KEYBOARD TELEOP\n")
        sys.stdout.write("--------------------------\n")
        sys.stdout.write("  W       forward       S       backward\n")
        sys.stdout.write("  A       left          D       right\n")
        sys.stdout.write("  Q       turn CCW      E       turn CW\n")
        sys.stdout.write("  SPACE/X stop          CTRL-C  quit\n")
        sys.stdout.write("\nHold a movement key. It stops automatically when the key times out.\n")
        sys.stdout.flush()

    def print_status(self):
        if not self.terminal_ready:
            return

        status = (
            self.command_label(),
            round(self.command.linear.x, 4),
            round(self.command.linear.y, 4),
            round(self.command.angular.z, 4),
        )
        if status == self.last_display:
            return
        self.last_display = status
        label, vx, vy, wz = status
        line = "Status: %-27s | vx=%+.3f  vy=%+.3f  wz=%+.3f" % (
            label,
            vx,
            vy,
            wz,
        )
        sys.stdout.write("\033[2K\r" + line)
        sys.stdout.flush()

    def stop_and_restore_terminal(self):
        self.command = Twist()
        self.publisher.publish(self.command)
        if self.terminal_ready:
            sys.stdout.write("\033[2K\rStopped.\n")
            sys.stdout.flush()
        if self.terminal_ready and self.old_terminal_settings is not None:
            termios.tcsetattr(
                sys.stdin, termios.TCSADRAIN, self.old_terminal_settings
            )


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_and_restore_terminal()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
