#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import sys
import select
import tty
import termios

LIN_VEL_STEP_SIZE = 0.5
ANG_VEL_STEP_SIZE = 0.2
MAX_LIN = 5.0
MAX_ANG = 1.0

class TeleopTwistStamped(Node):
    def __init__(self):
        super().__init__('teleop_twist_stamped')
        self.publisher = self.create_publisher(TwistStamped, '/ackermann_steering_controller/reference', 10)
        self.settings = termios.tcgetattr(sys.stdin)

        self.speed = 0.0
        self.turn = 0.0
        self.temp_speed = 0.0

        self.instructions = """
Control Your Ackermann Car
---------------------------
Moving:
   w
a  s  d

q : Stop all motion
Esc : Quit
        """

        print(self.instructions)

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        key = sys.stdin.read(1) if rlist else ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def run(self):
        try:
            while True:
                key = self.get_key()

                if key == '\x1b':  # ESC key
                    print("Exiting...")
                    break

                elif key == 'q':
                    self.speed = 0.0
                    self.turn = 0.0
                    self.temp_speed = 0.0
                    print("Stopping")

                elif key == 'w':
                    self.speed = self.temp_speed if self.temp_speed != 0.0 else self.speed + LIN_VEL_STEP_SIZE
                    self.speed = min(self.speed, MAX_LIN)
                    self.temp_speed = 0.0
                    print(f"Forward: {self.speed:.2f}")

                elif key == 's':
                    self.speed = self.temp_speed if self.temp_speed != 0.0 else self.speed - LIN_VEL_STEP_SIZE
                    self.speed = max(self.speed, -MAX_LIN)
                    self.temp_speed = 0.0
                    print(f"Backward: {self.speed:.2f}")

                elif key == 'a':
                    self.turn = min(self.turn + ANG_VEL_STEP_SIZE, MAX_ANG)
                    print(f"Steering Left: {self.turn:.2f}")

                elif key == 'd':
                    self.turn = max(self.turn - ANG_VEL_STEP_SIZE, -MAX_ANG)
                    print(f"Steering Right: {self.turn:.2f}")


                # Publish TwistStamped message
                msg = TwistStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.twist.linear.x = self.speed
                msg.twist.angular.z = self.turn if self.speed >= 0 else -self.turn  # flip steering when reversing
                self.publisher.publish(msg)

        except Exception as e:
            self.get_logger().error(f"Teleop error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = TeleopTwistStamped()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
