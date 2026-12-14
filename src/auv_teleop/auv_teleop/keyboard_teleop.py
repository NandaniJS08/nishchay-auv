"""
Keyboard teleop for the AUV.

Reads keys from the terminal, turns them into a body effort
(surge, sway, heave, yaw), mixes that into one command per thruster
and publishes it on /thrusters/cmd (std_msgs/Float32MultiArray, -1..1).
"""

import os
import select
import sys
import termios
import time

from auv_teleop.teleop_logic import KeyTracker, mix, parse_matrix
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

# Used when no params file is given. Same as config/teleop.yaml.
# One row per thruster: [surge, sway, heave, yaw]
DEFAULT_MATRIX = [
    1.0, -1.0, 0.0, -1.0,  # T1 front-left  (horizontal, 45 deg)
    1.0, 1.0, 0.0, 1.0,    # T2 front-right (horizontal, 45 deg)
    1.0, 1.0, 0.0, -1.0,   # T3 rear-left   (horizontal, 45 deg)
    1.0, -1.0, 0.0, 1.0,   # T4 rear-right  (horizontal, 45 deg)
    0.0, 0.0, 1.0, 0.0,    # T5 vertical left
    0.0, 0.0, 1.0, 0.0,    # T6 vertical right
]

HELP = """
AUV keyboard teleop  (hold a key to move, let go to stop)
  w / s : forward / back        q / e : strafe left / right
  a / d : turn left / right     r / f : up / down
  1 .. 9 : power 10% .. 90%     space : stop all
  x or Ctrl-C : quit (sends zeros first)
Note: a terminal only repeats the last key, so one move at a time.
"""


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')
        self.declare_parameter('num_thrusters', 6)
        self.declare_parameter('mixing_matrix', DEFAULT_MATRIX)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('power', 0.3)
        self.declare_parameter('first_press_timeout', 0.7)
        self.declare_parameter('repeat_timeout', 0.15)

        num = self.get_parameter('num_thrusters').value
        self.matrix = parse_matrix(self.get_parameter('mixing_matrix').value, num)
        self.power = self.get_parameter('power').value
        self.keys = KeyTracker(
            self.get_parameter('first_press_timeout').value,
            self.get_parameter('repeat_timeout').value)

        self.thruster_pub = self.create_publisher(Float32MultiArray, '/thrusters/cmd', 10)
        self.effort_pub = self.create_publisher(Twist, '/teleop/effort', 10)

        self.quit_requested = False
        self._last_status = ''
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.tick)

    def tick(self):
        now = time.monotonic()
        self._read_keys(now)
        effort = [e * self.power for e in self.keys.effort(now)]
        cmds = mix(effort, self.matrix)
        self._publish(effort, cmds)
        self._show_status(cmds)

    def _read_keys(self, now):
        fd = sys.stdin.fileno()
        while select.select([fd], [], [], 0)[0]:
            data = os.read(fd, 64)
            if not data:
                break
            for ch in data.decode(errors='ignore').lower():
                self._handle_key(ch, now)

    def _handle_key(self, ch, now):
        if ch in ('x', '\x03'):  # \x03 = Ctrl-C
            self.quit_requested = True
        elif ch == ' ':
            self.keys.clear()
        elif ch in '123456789':
            self.power = int(ch) / 10.0
        else:
            self.keys.press(ch, now)

    def _publish(self, effort, cmds):
        self.thruster_pub.publish(Float32MultiArray(data=[float(c) for c in cmds]))
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.linear.z = effort[0], effort[1], effort[2]
        twist.angular.z = effort[3]
        self.effort_pub.publish(twist)

    def _show_status(self, cmds):
        thr = ' '.join(f'T{i + 1}{c:+.2f}' for i, c in enumerate(cmds))
        status = f'power {self.power * 100:3.0f}% | {thr}'
        if status != self._last_status:
            sys.stdout.write('\r' + status + '   ')
            sys.stdout.flush()
            self._last_status = status

    def send_zeros(self):
        try:
            for _ in range(3):
                self.thruster_pub.publish(Float32MultiArray(data=[0.0] * len(self.matrix)))
                self.effort_pub.publish(Twist())
                time.sleep(0.02)
        except Exception:
            pass  # ROS already shut down; the MCU failsafe will stop the thrusters


def main(args=None):
    if not sys.stdin.isatty():
        print('keyboard_teleop needs a real terminal: use "ros2 run", not a launch file.')
        return 1

    rclpy.init(args=args)
    node = KeyboardTeleop()

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    new_settings = termios.tcgetattr(fd)
    # Keys arrive at once, are not echoed, and Ctrl-C comes in as a key
    # (so we can send zeros before quitting).
    new_settings[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG)

    print(HELP)
    try:
        termios.tcsetattr(fd, termios.TCSADRAIN, new_settings)
        while rclpy.ok() and not node.quit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_zeros()
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        print('\nTeleop stopped, zeros sent.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
