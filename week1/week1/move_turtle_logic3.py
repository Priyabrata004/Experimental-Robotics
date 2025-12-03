import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
import math
import sys

class MoveTurtle(Node):
    def __init__(self,a, b):
        super().__init__('move_turtle_logic3')
        self.pose_sub = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        
        self.goal_x = a
        self.goal_y = b
        self.pose = None
        self.timer = self.create_timer(0.1, self.move_turtle)

    def pose_callback(self, msg):
        self.pose = msg

    def move_turtle(self):
        if self.pose is None:
            return
        self.get_logger().info('Current Pose: %f %f' % (self.pose.x, self.pose.y))
        dx = self.goal_x - self.pose.x
        dy = self.goal_y - self.pose.y
        distance = math.sqrt(dx**2 + dy**2)
        
        if distance < 0.01:
            self.cmd_pub.publish(Twist())  
            return

        angle_to_goal = math.atan2(dy, dx)
        angular_error = angle_to_goal - self.pose.theta
        
        cmd = Twist()
        cmd.linear.x = 1.0 * distance  
        cmd.angular.z = 4.0 * angular_error
        self.cmd_pub.publish(cmd)

def main():
    rclpy.init()

    move_turtle = MoveTurtle(float(sys.argv[1]), float(sys.argv[2]))
    
    rclpy.spin(move_turtle)
    

    move_turtle.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
