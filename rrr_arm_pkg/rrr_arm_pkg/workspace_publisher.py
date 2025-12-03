'''#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import numpy as np
import random

def fk_xyz_np(q1, q2, q3, L1, L2, L3):
    r = L1 + L2 * np.cos(q2) + L3 * np.cos(q2 + q3)
    x = r * np.cos(q1)
    y = r * np.sin(q1)
    z = - (L2 * np.sin(q2) + L3 * np.sin(q2 + q3))
    return x, y, z

class WorkspacePublisher(Node):
    def __init__(self):
        super().__init__('workspace_publisher')
        self.declare_parameter('L1', 0.26666)
        self.declare_parameter('L2', 0.26666)
        self.declare_parameter('L3', 0.26666)
        self.declare_parameter('n_points', 4000)

        self.L1 = float(self.get_parameter('L1').value)
        self.L2 = float(self.get_parameter('L2').value)
        self.L3 = float(self.get_parameter('L3').value)
        self.n_points = int(self.get_parameter('n_points').value)

        self.pub = self.create_publisher(Marker, '/workspace_marker', 10)

        # joint limits -- set to the limits chosen
        self.q1_min, self.q1_max = -np.pi, np.pi
        self.q2_min, self.q2_max = -np.pi/2, np.pi/2
        self.q3_min, self.q3_max = -5*np.pi/6, 5*np.pi/6

        # publish once after small wait
        self.create_timer(1.0, self.timer_cb)
        self.published = False
        self.get_logger().info('Workspace publisher ready: publishing %d points' % (self.n_points))

    def timer_cb(self):
        if self.published:
            return
        pts = []
        for i in range(self.n_points):
            q1 = random.uniform(self.q1_min, self.q1_max)
            q2 = random.uniform(self.q2_min, self.q2_max)
            q3 = random.uniform(self.q3_min, self.q3_max)
            x,y,z = fk_xyz_np(q1,q2,q3,self.L1,self.L2,self.L3)
            pt = Point()
            pt.x = float(x); pt.y = float(y); pt.z = float(z)
            pts.append(pt)

        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'workspace'
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.01  # point size
        marker.scale.y = 0.01
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.8
        marker.points = pts

        self.pub.publish(marker)
        self.get_logger().info('Published workspace marker with %d points' % (len(pts)))
        self.published = True

def main(args=None):
    rclpy.init(args=args)
    node = WorkspacePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()'''

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import numpy as np
import random

# Forward kinematics function
def fk_xyz_np(q1, q2, q3, L1, L2, L3):
    r = L1 + L2 * np.cos(q2) + L3 * np.cos(q2 + q3)
    x = r * np.cos(q1)
    y = r * np.sin(q1)
    z = - (L2 * np.sin(q2) + L3 * np.sin(q2 + q3))
    return x, y, z

class WorkspacePublisher(Node):
    def __init__(self):
        super().__init__('workspace_publisher')
        # Parameters
        self.declare_parameter('L1', 0.26666)
        self.declare_parameter('L2', 0.26666)
        self.declare_parameter('L3', 0.26666)
        self.declare_parameter('n_points', 4000)
        self.declare_parameter('batch_size', 100)      # points per timer tick
        self.declare_parameter('timer_period', 0.1)    # seconds between batches

        # Load parameters
        self.L1 = float(self.get_parameter('L1').value)
        self.L2 = float(self.get_parameter('L2').value)
        self.L3 = float(self.get_parameter('L3').value)
        self.n_points = int(self.get_parameter('n_points').value)
        self.batch_size = int(self.get_parameter('batch_size').value)
        self.timer_period = float(self.get_parameter('timer_period').value)

        # Publisher
        self.pub = self.create_publisher(Marker, '/workspace_marker', 10)

        # Joint limits
        self.q1_min, self.q1_max = -np.pi, np.pi
        self.q2_min, self.q2_max = -np.pi/2, np.pi/2
        self.q3_min, self.q3_max = -5*np.pi/6, 5*np.pi/6

        # Storage for points
        self.pts = []
        self.generated_points = 0

        # Timer for incremental publishing
        self.create_timer(self.timer_period, self.timer_cb)

        self.get_logger().info(f'Workspace publisher ready: publishing {self.n_points} points in batches of {self.batch_size}')

    def timer_cb(self):
        if self.generated_points >= self.n_points:
            return  # all points published

        # Generate batch of points
        batch_count = min(self.batch_size, self.n_points - self.generated_points)
        for _ in range(batch_count):
            q1 = random.uniform(self.q1_min, self.q1_max)
            q2 = random.uniform(self.q2_min, self.q2_max)
            q3 = random.uniform(self.q3_min, self.q3_max)
            x, y, z = fk_xyz_np(q1, q2, q3, self.L1, self.L2, self.L3)
            pt = Point()
            pt.x, pt.y, pt.z = x, y, z
            self.pts.append(pt)

        self.generated_points += batch_count

        # Publish Marker
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'workspace'
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.01
        marker.scale.y = 0.01
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.8
        marker.points = self.pts

        self.pub.publish(marker)
        self.get_logger().info(f'Published {self.generated_points}/{self.n_points} points')

def main(args=None):
    rclpy.init(args=args)
    node = WorkspacePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
