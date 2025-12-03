'''import rclpy
from rclpy.node import Node
#from geometry_msgs.msg import Pose
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
import math

L1, L2 = 0.13, 0.124  # link length of shoulder and elbow link.

class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.sub = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)

    def callback(self, msg):
        x, y, z = msg.x, msg.y, msg.z
        phi = msg.phi  

        # theta1
        theta1 = math.atan2(y, x)

        # planar distance
        r = math.sqrt(x**2 + y**2)
        d = math.sqrt(r**2 + z**2)

        # theta3 (elbow)
        cos_theta3 = (d**2 - L1**2 - L2**2) / (2*L1*L2)
        theta3 = math.acos(cos_theta3)

        # theta2 (shoulder)
        theta2 = math.atan2(z, r) - math.atan2(L2*math.sin(theta3), L1 + L2*math.cos(theta3))

        # theta4 (wrist)
        theta4 = phi - theta2 - theta3

        # publish
        joints = Float64MultiArray()
        joints.data = [theta1, theta2, theta3, theta4]
        self.pub.publish(joints)
        self.get_logger().info(f'IK solution: {joints.data}')

def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()'''

'''import rclpy
from rclpy.node import Node
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
import math

L1, L2 = 0.13, 0.124  # link lengths (shoulder & elbow)

class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.sub = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)

    def callback(self, msg):
        x, y, z = msg.x, msg.y, msg.z
        phi = msg.phi  

        # base rotation
        theta1 = math.atan2(y, x)

        # planar reduction
        r = math.sqrt(x**2 + y**2)
        d = math.sqrt(r**2 + z**2)

        # check reachability
        cos_theta3 = (d**2 - L1**2 - L2**2) / (2*L1*L2)
        if cos_theta3 < -1.0 or cos_theta3 > 1.0:
            self.get_logger().warn("Target is unreachable")
            return

        # two elbow options
        theta3_options = [math.acos(cos_theta3), -math.acos(cos_theta3)]

        all_solutions = []
        for theta3 in theta3_options:
            # shoulder
            theta2 = math.atan2(z, r) - math.atan2(L2*math.sin(theta3),
                                                   L1 + L2*math.cos(theta3))
            # wrist
            theta4 = phi - theta2 - theta3

            # wrap to [-pi, pi]
            def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi
            sol = [wrap(theta1), wrap(theta2), wrap(theta3), wrap(theta4)]
            all_solutions.extend(sol)  # flatten into one array

        # publish both solutions
        joints = Float64MultiArray()
        joints.data = all_solutions
        self.pub.publish(joints)
        self.get_logger().info(f'IK solutions (θ1,θ2,θ3,θ4 | elbow-up & elbow-down): {joints.data}')

def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()'''


'''import rclpy
from rclpy.node import Node
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
import math

a2, a3, a4 = 0.13, 0.124, 0.126  # include L3 (0.126 m) as forearm/tool link
d1 = 0.077

class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.sub = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)

    def callback(self, msg):
        x, y, z = msg.x, msg.y, msg.z
        phi = msg.phi

        # base
        theta1 = math.atan2(y, x)

        # projected radius
        r = math.sqrt(x**2 + y**2)

        r3=r
        z3=z-d1

        # compute wrist-center by subtracting L3 along end-effector direction (phi)
        r2 = r3 - a4 * math.cos(phi)
        z2 = z3 - a4 * math.sin(phi)

        # distance from shoulder to wrist-center
        d = math.sqrt(r_wc**2 + z_wc**2)

        # law of cosines
        denom = 2 * L1 * L2
        cos_theta3 = (d**2 - L1**2 - L2**2) / denom

        # clamp numerical noise
        if cos_theta3 > 1.0 + 1e-9 or cos_theta3 < -1.0 - 1e-9:
            self.get_logger().warn(f"Target unreachable (cos_theta3={cos_theta3:.6f}, d={d:.6f})")
            return

        cos_theta3 = max(min(cos_theta3, 1.0), -1.0)

        # two elbow solutions (elbow-down, elbow-up)
        theta3_opts = [math.acos(cos_theta3), -math.acos(cos_theta3)]

        solutions = []
        for theta3 in theta3_opts:
            # shoulder angle using wrist-center
            k1 = L1 + L2 * math.cos(theta3)
            k2 = L2 * math.sin(theta3)
            theta2 = math.atan2(z_wc, r_wc) - math.atan2(k2, k1)

            # wrist to match phi
            theta4 = phi - theta2 - theta3

            # wrap
            def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi
            sol = [wrap(theta1), wrap(theta2), wrap(theta3), wrap(theta4)]
            solutions.extend(sol)

        # publish both solutions flattened: [s1(4), s2(4)]
        joints = Float64MultiArray()
        joints.data = solutions
        self.pub.publish(joints)
        self.get_logger().info(f'IK solutions published: {joints.data}')

def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()'''

'''#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
import math


# a2, a3, a4 are link lengths in meters
a2 = 0.130   # a2
a3 = 0.135   # a3
a4 = 0.126   # a4 (end effector offset)
d1 = 0.077   # base offset (d1)

# offset angle theta0 between joint2 and joint3 (tan^-1(0.024/0.128) ≈ 11°)
theta0 = math.atan2(0.024, 0.128)   # in radians

def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi

class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics')
        self.sub = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)
        self.get_logger().info('inverse_kinematics node started.')

    def callback(self, msg: IKinput):
        # Input pose
        px, py, pz = float(msg.x), float(msg.y), float(msg.z)
        phi = float(msg.phi)   # phi = theta2 + theta3 + theta4

        #base angle (theta1)
        theta1 = math.atan2(py, px)

        #r3 and z3 (project to r-z plane)
        pr = math.hypot(px, py)           
        r3 = pr                           
        z3 = pz - d1                      

        #wrist-center (r2, z2) by subtracting a4 along phi
        r2 = r3 - a4 * math.cos(phi)
        z2 = z3 - a4 * math.sin(phi)

        # debug log
        self.get_logger().debug(f"pr={pr:.6f}, r3={r3:.6f}, z3={z3:.6f}, r2={r2:.6f}, z2={z2:.6f}")

        #distance squared for cosine check
        denom = 2.0 * a2 * a3
        num = (r2**2 + z2**2) - (a2**2 + a3**2)
        cos_t3 = num / denom

        # reachability check + clamp due to numerics
        if cos_t3 < -1.0  or cos_t3 > 1.0:
            self.get_logger().warn(f"Target unreachable (cos(theta3)={cos_t3:.6f}, r2={r2:.6f}, z2={z2:.6f})")
            # Optionally publish NaNs or empty; here we return without publishing
            return
        cos_t3 = max(min(cos_t3, 1.0), -1.0)

        #two possible theta3 (elbow up / down)
        t3_pos = math.acos(cos_t3)
        t3_neg = -t3_pos
        theta3_opts = [t3_pos, t3_neg]

        solutions = []
        for theta3 in theta3_opts:
            #compute theta2
            #compute helpful terms: (a2 + a3 cos t3) and (a3 sin t3)
            A = a2 + a3 * math.cos(theta3)
            B = a3 * math.sin(theta3)

            denom_rz = (r2**2 + z2**2)
            # avoid division by zero 
            if denom_rz == 0.0:
                self.get_logger().warn("degenerate r2,z2 (zero), skipping this branch")
                continue

            cos_t2 = (A * r2 + B * z2) / denom_rz   
            sin_t2 = (A * z2 + B * r2) / denom_rz   
            # note: eq.26 in paper appears with +; algebraic sign can vary depending on frame orientation.
            # Using A*z2 - B*r2 yields consistent results with atan2(sin,cos). If your robot uses different frame
            # convention, you may need to flip sign of B term. Test and adjust if necessary.

            # numeric clamping of cos/sin to [-1,1] isn't strictly necessary for atan2 but keep them reasonable
            # compute theta2 as atan2(sin, cos)
            theta2 = math.atan2(sin_t2, cos_t2)  

            #theta4 from phi (eq.28)
            theta4 = phi - (theta2 + theta3)

            # apply joint offset theta0 to actuator angles as per paper's DH table:
            # Paper indicates an offset between joint2 and joint3 (theta0). The DH table uses modified joint vars:
            # We convert computed theta2/theta3 (geometric) into actuator angles:
            #   actuator_theta2 = theta2 - theta0
            #   actuator_theta3 = theta3 + theta0
            #
            # This mapping follows the paper's Table I where joint-2 and joint-3 frames include the offset.
            actuator_theta1 = wrap(theta1)
            actuator_theta2 = wrap(theta2 - theta0)
            actuator_theta3 = wrap(theta3 + theta0)
            actuator_theta4 = wrap(theta4)   # wrist usually no offset in paper's table

            # add solution
            solutions.append([actuator_theta1, actuator_theta2, actuator_theta3, actuator_theta4])

        if not solutions:
            self.get_logger().warn("No valid IK solutions computed.")
            return

        # flatten and publish both solutions (if only one solution present, duplicate it)
        if len(solutions) == 1:
            sols_flat = solutions[0] + solutions[0]
        else:
            sols_flat = solutions[0] + solutions[1]

        joints = Float64MultiArray()
        joints.data = [float(v) for v in sols_flat]
        self.pub.publish(joints)
        self.get_logger().info(f'Published {len(solutions)} IK solution(s) (actuator angles rad): {joints.data}')


def main(args=None):
    rclpy.init(args=args)
    node = IKNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()'''


'''#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
import math
import numpy as np

# --- Link lengths and offsets from your FK node ---
d1 = 0.077       # base height
a2 = 0.130       # shoulder-to-elbow
a3 = 0.124       # elbow-to-wrist
a4 = 0.126       # wrist-to-tool
th0 = np.pi/2-math.atan2(0.024, 0.128)   # ~79 deg offset

def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi

class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.sub = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)
        self.get_logger().info('IK node (consistent with FK DH) started.')

    def callback(self, msg):
        px, py, pz = msg.x, msg.y, msg.z
        phi = msg.phi   # EE orientation angle (as in FK)

        # base angle
        theta1 = math.atan2(py, px)

        # project into r-z plane
        pr = math.hypot(px, py)
        r3 = pr
        z3 = pz - d1

        # wrist center (subtract tool offset along phi)
        r2 = r3 - a4 * math.cos(phi)
        z2 = z3 - a4 * math.sin(phi)

        # law of cosines for elbow
        num = r2**2 + z2**2 - a2**2 - a3**2
        denom = 2 * a2 * a3
        cos_t3 = num / denom

        if cos_t3 < -1.0 - 1e-9 or cos_t3 > 1.0 + 1e-9:
            self.get_logger().warn("Target unreachable")
            return

        cos_t3 = max(min(cos_t3, 1.0), -1.0)

        # two possible elbow solutions
        theta3_opts = [math.acos(cos_t3), -math.acos(cos_t3)]

        all_solutions = []
        for theta3 in theta3_opts:
            A = a2 + a3 * math.cos(theta3)
            B = a3 * math.sin(theta3)

            denom_rz = r2**2 + z2**2
            if denom_rz == 0.0:
                continue

            cos_t2 = (A * r2 + B * z2) / denom_rz
            sin_t2 = (A * z2 - B * r2) / denom_rz
            theta2 = math.atan2(sin_t2, cos_t2)

            theta2=math.atan2(z2,r2)-math.atan2(a3*math.sin(theta3),(a2+a3*math.cos(theta3)))

            # wrist
            theta4 = phi - (theta2 + theta3)

            # Apply DH offsets to match FK
            th1 = wrap(theta1)
            th2 = wrap(theta2)
            th3 = wrap(theta3)
            th4 = wrap(theta4)

            all_solutions.extend([th1, th2, th3, th4])

        # publish both solutions
        if all_solutions:
            joints = Float64MultiArray()
            joints.data = all_solutions
            self.pub.publish(joints)
            self.get_logger().info(f"IK solutions: {all_solutions}")
        else:
            self.get_logger().warn("No valid IK solutions found.")

def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()'''

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import math
import numpy as np

# --- Link lengths and offsets from FK node ---
d1 = 0.077
a2 = 0.130
a3 = 0.124
a4 = 0.126
th0 =  math.pi/2 - math.atan2(0.024, 0.128)   # ~79°

def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi

class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.sub_goal = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.sub_state = self.create_subscription(JointState, '/joint_states', self.state_callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)

        self.current_joints = [0.0, 0.0, 0.0, 0.0]  # default until we hear /joint_states
        self.get_logger().info('IK node with branch selection started.')

    def state_callback(self, msg: JointState):
        if len(msg.position) >= 4:
            self.current_joints = list(msg.position[:4])

    def callback(self, msg: IKinput):
        px, py, pz = float(msg.x), float(msg.y), float(msg.z)
        phi = float(msg.phi)

        # base angle
        theta1 = math.atan2(py, px)
        print(f"theta1: {theta1} rad")
        print(f"theta1: {theta1*180/math.pi} deg")

        # project into r-z plane
        pr = math.hypot(px, py)
        r3 = pr
        z3 = pz - d1
        print(f"r3={r3},z3={z3}")

        # wrist center
        r2 = r3 - a4 * math.cos(phi)
        z2 = z3 + a4 * math.sin(phi)
        print(f"r2={r2},z2={z2}")

        # law of cosines
        num = r2**2 + z2**2 - a2**2 - a3**2
        denom = 2 * a2 * a3
        if abs(denom) < 1e-12:
            self.get_logger().error("Denominator zero in law of cosines")
            return

        cos_t3 = num / denom
        if cos_t3 < -1.0 - 1e-9 or cos_t3 > 1.0 + 1e-9:
            self.get_logger().warn("Target unreachable")
            print(f"{cos_t3},{num},{denom}")
            return
        cos_t3 = max(min(cos_t3, 1.0), -1.0)

        theta3_opts = [math.acos(cos_t3), -math.acos(cos_t3)]
        print(f"theta3: {theta3_opts} rad")
        print(f"theta3: {[theta3*180/math.pi for theta3 in theta3_opts]} deg")
        all_solutions = []

        for theta3 in theta3_opts:
            theta2 = math.atan2(z2, r2) - math.atan2(a3 * math.sin(theta3), (a2 + a3 * math.cos(theta3)))
            print(f"theta2: {theta2}")
            print(f"theta2: {theta2*180/math.pi} deg")
            theta4 = phi - (theta2 + theta3)
            print(f"theta4: {theta4}")
            print(f"theta4: {theta4*180/math.pi} deg")

            th1 = wrap(theta1)
            th2 = wrap(theta2)-th0
            th3 = wrap(theta3)+th0
            th4 = wrap(theta4)

            all_solutions.extend([th1, th2, th3, th4])
            #all_solutions.extend([th1*180/math.pi, th2*180/math.pi, th3*180/math.pi, th4*180/math.pi])

        if not all_solutions:
            self.get_logger().warn("No valid IK solutions found.")
            return

        # pick the closest solution to current_joints
        '''diffs = [np.linalg.norm(np.array(sol) - np.array(self.current_joints)) for sol in all_solutions]
        best_solution = all_solutions[int(np.argmin(diffs))]'''

        # publish
        print([th*180/math.pi for th in all_solutions])
        joints = Float64MultiArray()
        joints.data = all_solutions
        self.pub.publish(joints)
        self.get_logger().info(f"IK solution chosen: {all_solutions}")

def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()





