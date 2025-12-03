import rclpy
from rclpy.node import Node

from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
import sys


class Move(Node):

    def __init__(self,a,b):
        super().__init__('move_turtle_logic2')
        self.publisher_ = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        self.subscription = self.create_subscription(
            Pose,
            'turtle1/pose',
            self.pose_callback,
            10)
        self.goal_x=a
        self.goal_y=b
 

    def pose_callback(self,pose):
        msg = Twist()
        self.get_logger().info('Current Pose: %f %f' % (pose.x, pose.y))
        if (pose.x - self.goal_x) > 0.01:
            msg.linear.x=-0.3
        elif (pose.x - self.goal_x) < -0.01:
            msg.linear.x=0.3
        self.publisher_.publish(msg)
        if (pose.y - self.goal_y) > 0.01:
            msg.linear.y=-0.3
        elif (pose.y - self.goal_y) < -0.01:
            msg.linear.y=0.3
        self.publisher_.publish(msg)



def main(args=None):
    rclpy.init()

    move_turtle = Move(float(sys.argv[1]), float(sys.argv[2]))

    rclpy.spin(move_turtle)

 
    minimal_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()