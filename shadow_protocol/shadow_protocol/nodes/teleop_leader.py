#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Bool
import sys, termios, tty, select, time

def get_key(timeout=0.05):
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        r, w, e = select.select([sys.stdin], [], [], timeout)
        if r:
            key = sys.stdin.read(1)
        else:
            key = ''
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    return key

class TeleopLeader(Node):
    def __init__(self):
        super().__init__('teleop_leader')
        self.max_speed = 1.0
        self.min_speed = 0.05
        self.speed_step = 0.05
        self.safe_distance_leader = 1.0
        self.safe_distance_followers = 0.8

        self.pub = self.create_publisher(Twist, '/leader/turtle1/cmd_vel', 10)
        self.pub_gap_leader = self.create_publisher(Float32, '/teleop/gap_leader', 10)
        self.pub_gap_followers = self.create_publisher(Float32, '/teleop/gap_followers', 10)
        self.pub_mode = self.create_publisher(Bool, '/teleop/mode_toggle', 10)
        self.pub_speed = self.create_publisher(Float32, '/teleop/max_speed', 10)

        self.get_logger().info('Teleop started. W/A/S/D to move. Q/E speed. Z/X gap leader. C/V gap follower. T toggle mode.')

        # publish initial values
        self.publish_gaps_and_speed()

        try:
            while rclpy.ok():
                key = get_key(0.05)
                twist = Twist()
                linear = 0.0
                angular = 0.0

                if key.lower() == 'w':
                    linear = self.max_speed
                elif key.lower() == 's':
                    linear = -self.max_speed
                elif key.lower() == 'a':
                    angular = self.max_speed
                elif key.lower() == 'd':
                    angular = -self.max_speed
                elif key.lower() == 'q':
                    self.max_speed = min(2.0, self.max_speed + self.speed_step)
                    self.get_logger().info(f'Max speed: {self.max_speed:.2f}')
                    self.publish_gaps_and_speed()
                elif key.lower() == 'e':
                    self.max_speed = max(self.min_speed, self.max_speed - self.speed_step)
                    self.get_logger().info(f'Max speed: {self.max_speed:.2f}')
                    self.publish_gaps_and_speed()
                elif key.lower() == 'z':
                    self.safe_distance_leader = min(5.0, self.safe_distance_leader + 0.05)
                    self.get_logger().info(f'Leader gap: {self.safe_distance_leader:.2f}')
                    self.publish_gaps_and_speed()
                elif key.lower() == 'x':
                    self.safe_distance_leader = max(0.1, self.safe_distance_leader - 0.05)
                    self.get_logger().info(f'Leader gap: {self.safe_distance_leader:.2f}')
                    self.publish_gaps_and_speed()
                elif key.lower() == 'c':
                    self.safe_distance_followers = min(5.0, self.safe_distance_followers + 0.05)
                    self.get_logger().info(f'Follower gap: {self.safe_distance_followers:.2f}')
                    self.publish_gaps_and_speed()
                elif key.lower() == 'v':
                    self.safe_distance_followers = max(0.1, self.safe_distance_followers - 0.05)
                    self.get_logger().info(f'Follower gap: {self.safe_distance_followers:.2f}')
                    self.publish_gaps_and_speed()
                elif key.lower() == 't':
                    self.get_logger().info('Mode toggle pressed')
                    self.pub_mode.publish(Bool(data=True))
                elif key == '\x03':
                    break

                twist.linear.x = linear
                twist.angular.z = angular
                self.pub.publish(twist)

                rclpy.spin_once(self, timeout_sec=0.01)
                time.sleep(0.01)

        except KeyboardInterrupt:
            pass
        finally:
            self.pub.publish(Twist())

    def publish_gaps_and_speed(self):
        self.pub_gap_leader.publish(Float32(data=float(self.safe_distance_leader)))
        self.pub_gap_followers.publish(Float32(data=float(self.safe_distance_followers)))
        self.pub_speed.publish(Float32(data=float(self.max_speed)))

def main(args=None):
    rclpy.init(args=args)
    node = TeleopLeader()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
