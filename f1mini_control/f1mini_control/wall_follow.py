
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import LaserScan
# from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Float32
from geometry_msgs.msg import TwistStamped

class WallFollow(Node):
    def __init__(self):
        super().__init__('wall_follow_node')

        self.lidar_sub = self.create_subscription(LaserScan, '/lidar', self.scan_callback, 10)

        self.throt_pub = self.create_publisher(TwistStamped, '/ackermann_steering_controller/reference', 10)
        

        # PID gains
        self.KP = 1.0
        self.KD = 0.8
        self.KI = 0.0

        print("WallFollowi in init. fuck this")
        # PID state
        self.prev_error = 0.0
        self.integral = 0.0

        # Desired distance to the wall (left side)
        self.DESIRED_DIST = 1.4

        # Lookahead for prediction (distance in meters the car travels)
        self.LOOKAHEAD_DIST = 2.0

        # angle at which b will be = 45degrees
        # 0.25 = resol of hukoyo lidar
        self.ind_b = int(45 / 0.25)
        
        # index of ray a (50 degrees angle with b)
        self.ind_a = int((45+50) / 0.25)


    def get_error(self, range_data, msg):
        """
        Estimate the future distance error to the left wall.
        """
        theta = np.radians(50)  # angle between a and b
        a = range_data[self.ind_a]
        b = range_data[self.ind_b]

        # print(f"Distance at a: {a}")
        print(f"Distance at b: {b}")


        # if np.isinf(a) or np.isinf(b):
        #     return 0.0

        # Calculate angle to the wall (alpha)
        num = a * np.cos(theta) - b
        den = a * np.sin(theta)
        if den == 0:
            alpha = 0
        else:
            alpha = np.arctan2(num, den)

        # Projected distance to the wall after lookahead
        Dt = b * np.cos(alpha)
        Dt1 = Dt + self.LOOKAHEAD_DIST * np.sin(alpha)

        error = self.DESIRED_DIST - Dt1
        return error

    def pid_control(self, error):
        """
        PID controller to compute steering angle.
        """
        self.integral += error
        derivative = error - self.prev_error
        control = self.KP * error + self.KD * derivative + self.KI * self.integral
        self.prev_error = error
        return control

    def compute_velocity(self, steering_angle):
        angle_deg = np.abs(np.degrees(steering_angle))
        if angle_deg < 10:
            return 10.0
        elif angle_deg < 20:
            return 10.0
        else:
            return 10.0

    def scan_callback(self, msg):
        error = self.get_error(msg.ranges, msg)
        # print(error)
        steering_angle = self.pid_control(error)
        print(steering_angle)
        speed = self.compute_velocity(steering_angle)

        # Publish message
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = speed
        msg.twist.angular.z = steering_angle

        # print(f"Steering Angle: {steering_angle:.2f}, Speed: {speed:.2f}, Error: {error:.2f}")

        # Publish the throttle and steering commands
        self.throt_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    wall_follow_node = WallFollow()
    print("WallFollowing Node Initialized")
    rclpy.spin(wall_follow_node)

    # wall_follow_node.destroy_node()
    # rclpy.shutdown()

if __name__ == '__main__':
    main()
