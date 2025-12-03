#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose as Tpose
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Float32
from geometry_msgs.msg import Point

class Markers(Node):
    def __init__(self):
        super().__init__('markers')
        self.leader = None; self.f1 = None; self.f2 = None
        self.gap1 = 1.0; self.gap2 = 0.8
        self.sub_l = self.create_subscription(Tpose, '/leader/turtle/pose', self.cb_leader, 10)
        self.sub_f1 = self.create_subscription(Tpose, '/follower1/turtle/pose', self.cb_f1, 10)
        self.sub_f2 = self.create_subscription(Tpose, '/follower2/turtle/pose', self.cb_f2, 10)
        self.sub_gap1 = self.create_subscription(Float32, '/teleop/gap_leader', self.cb_gap1, 10)
        self.sub_gap2 = self.create_subscription(Float32, '/teleop/gap_followers', self.cb_gap2, 10)
        self.pub = self.create_publisher(MarkerArray, 'shadow_protocol/markers', 10)
        self.create_timer(0.1, self.publish_markers)

    def cb_leader(self,m): self.leader = m
    def cb_f1(self,m): self.f1 = m
    def cb_f2(self,m): self.f2 = m
    def cb_gap1(self,m): self.gap1 = float(m.data)
    def cb_gap2(self,m): self.gap2 = float(m.data)

    def publish_markers(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        if self.f1:
            m=Marker(); m.header.frame_id='map'; m.header.stamp=now; m.ns='safe'; m.id=1; m.type=Marker.CYLINDER; m.action=Marker.ADD
            m.pose.position.x=self.f1.x; m.pose.position.y=self.f1.y; m.pose.position.z=0.0; m.pose.orientation.w=1.0
            m.scale.x=self.gap1*2.0; m.scale.y=self.gap1*2.0; m.scale.z=0.01
            m.color.r=0.0; m.color.g=0.6; m.color.b=1.0; m.color.a=0.2
            ma.markers.append(m)
        if self.f2:
            m2=Marker(); m2.header.frame_id='map'; m2.header.stamp=now; m2.ns='safe'; m2.id=2; m2.type=Marker.CYLINDER; m2.action=Marker.ADD
            m2.pose.position.x=self.f2.x; m2.pose.position.y=self.f2.y; m2.pose.position.z=0.0; m2.pose.orientation.w=1.0
            m2.scale.x=self.gap2*2.0; m2.scale.y=self.gap2*2.0; m2.scale.z=0.01
            m2.color.r=0.0; m2.color.g=1.0; m2.color.b=0.0; m2.color.a=0.2
            ma.markers.append(m2)
        if self.leader and self.f1:
            line=Marker(); line.header.frame_id='map'; line.header.stamp=now; line.ns='tethers'; line.id=10; line.type=Marker.LINE_STRIP; line.action=Marker.ADD
            p1=Point(x=self.leader.x,y=self.leader.y,z=0.0); p2=Point(x=self.f1.x,y=self.f1.y,z=0.0)
            line.points=[p1,p2]; line.scale.x=0.03; line.color.r=1.0; line.color.g=1.0; line.color.b=0.0; line.color.a=0.9
            ma.markers.append(line)
        if self.f1 and self.f2:
            line2=Marker(); line2.header.frame_id='map'; line2.header.stamp=now; line2.ns='tethers'; line2.id=11; line2.type=Marker.LINE_STRIP; line2.action=Marker.ADD
            p1=Point(x=self.f1.x,y=self.f1.y,z=0.0); p2=Point(x=self.f2.x,y=self.f2.y,z=0.0)
            line2.points=[p1,p2]; line2.scale.x=0.03; line2.color.r=1.0; line2.color.g=0.0; line2.color.b=1.0; line2.color.a=0.9
            ma.markers.append(line2)

        if ma.markers:
            self.pub.publish(ma)

def main(args=None):
    rclpy.init(args=args)
    node = Markers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
