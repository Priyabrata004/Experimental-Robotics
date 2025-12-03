#!/usr/bin/env python3
# ibvs_node.py
# ROS2 Python node implementing IBVS for 4 point features (image-space)
# Requires: rclpy, cv_bridge, opencv-python, numpy

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np
import yaml
import os
import time

class IBVSNode(Node):
    def __init__(self):
        super().__init__('ibvs_node')
        self.declare_parameter('focal', 825.0)
        self.declare_parameter('Z_desired', 1.0)      # desired depth (m)
        self.declare_parameter('lambda_gain', 0.6)
        self.declare_parameter('use_diff_drive', True)
        self.declare_parameter('desired_features_file', 'desired_features.yaml')
        self.declare_parameter('output_video', '/tmp/ibvs_out.avi')
        self.f = self.get_parameter('focal').get_parameter_value().double_value
        self.Zd = self.get_parameter('Z_desired').get_parameter_value().double_value
        self.lam = self.get_parameter('lambda_gain').get_parameter_value().double_value
        self.use_diff = self.get_parameter('use_diff_drive').get_parameter_value().bool_value
        self.bridge = CvBridge()
        self.img_sub = self.create_subscription(Image, '/camera/image_raw', self.image_cb, 1)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.features_pub = self.create_publisher(Float32MultiArray, '/features/current', 10)
        self.annot_pub = self.create_publisher(Image, '/visualservo/image_annotated', 5)
        # load desired features if exists
        self.s_des = None
        desfile = self.get_parameter('desired_features_file').get_parameter_value().string_value
        if os.path.exists(desfile):
            with open(desfile, 'r') as fh:
                data = yaml.safe_load(fh)
                # Expect data['features'] = [u1,v1,u2,v2,...] length 8
                self.s_des = np.array(data['features'], dtype=float)
                self.get_logger().info(f'Loaded desired features from {desfile}')
        else:
            self.get_logger().warning(f'Desired features file not found: {desfile}. You must record desired features first.')

        # video writer setup (optional)
        out_file = self.get_parameter('output_video').get_parameter_value().string_value
        self.video_writer = None
        self.last_time = time.time()

        # camera principal point (assume center; override if known)
        self.cx = None
        self.cy = None

        # small safety limits
        self.max_lin = 0.4   # m/s
        self.max_ang = 1.0   # rad/s

    def image_cb(self, msg: Image):
        # convert image
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = cv_img.shape[:2]
        if self.cx is None:
            self.cx = w / 2.0
            self.cy = h / 2.0

        # detect 4 colored circles => return list of 4 (u,v). If detection fails, don't send cmd.
        pts = self.detect_circles(cv_img)
        if pts is None or len(pts) != 4:
            # still publish annotated image showing failure
            annotated = cv_img.copy()
            cv2.putText(annotated, "Need 4 circles detected", (20,30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,0,255),2)
            self.publish_annotated(annotated)
            return

        # form s (pixel coords relative to principal point)
        s = []
        for (u,v) in pts:
            # pixel coordinates -> centered image coordinates (u_c, v_c)
            uc = (u - self.cx)
            vc = (v - self.cy)
            s += [uc, vc]
        s = np.array(s, dtype=float)   # shape (8,)

        # if desired not set, allow saving current as desired if a file path provided (first run)
        if self.s_des is None:
            # save current as desired and continue (you may prefer manual capture)
            self.s_des = s.copy()
            # save YAML
            with open('desired_features.yaml', 'w') as fh:
                yaml.safe_dump({'features': s.tolist()}, fh)
            self.get_logger().info('Saved current features as desired -> desired_features.yaml')

        # compute error
        e = s - self.s_des  # shape (8,)

        err_norm = np.linalg.norm(e)

        # STOP IF ERROR IS SMALL
        stop_threshold = 15.0
        if err_norm < stop_threshold:
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.cmd_pub.publish(twist)

            self.get_logger().info(f"Goal reached! Error = {err_norm:.2f}. Robot stopped.")

            annotated = cv_img.copy()
            cv2.putText(annotated, f'Goal reached! err={err_norm:.2f}',
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,0), 2)
            self.publish_annotated(annotated)
            return

        # construct L_red (8 x 3) for each point using same Zd (assignment says use desired depth)
        L = []
        for i in range(0, len(s), 2):
            u = s[i]
            v = s[i+1]
            Z = self.Zd
            # per-point full L:
            # L_point = [ [-f/Z, 0, u/Z, u*v/self.f, -(self.f + u*u/self.f), v],
            #             [0, -f/Z, v/Z, (self.f + v*v/self.f), -u*v/self.f, -u] ]
            # pick cols 0,1,5 -> vx, vy, wz
            Lp = np.array([
                [-self.f / Z, 0.0, v],
                [0.0, -self.f / Z, -u]
            ], dtype=float)
            L.append(Lp)
        L_total = np.vstack(L)   # shape 8x3

        # compute camera velocity xi (3x1) via pseudoinverse
        try:
            L_pinv = np.linalg.pinv(L_total)   # 3x8
            xi = - self.lam * (L_pinv @ e)     # shape (3,)
        except Exception as ex:
            self.get_logger().error(f'Pseudo-inverse failed: {ex}')
            return

        # map to robot command
        if self.use_diff:
            #while np.linalg.norm(e)>25:
            # simple mapping: linear.x = xi[0] (forward), angular.z = xi[2]
            lin = float(np.clip(xi[0], -self.max_lin, self.max_lin))
            ang = float(np.clip(xi[2], -self.max_ang, self.max_ang))
            twist = Twist()
            twist.linear.x = lin
            twist.angular.z = ang
            self.cmd_pub.publish(twist)
            
        else:
            # holonomic: use vx, vy, wz (not standard Twist fields for lateral)
            twist = Twist()
            twist.linear.x = float(np.clip(xi[0], -self.max_lin, self.max_lin))
            twist.linear.y = float(np.clip(xi[1], -self.max_lin, self.max_lin))
            twist.angular.z = float(np.clip(xi[2], -self.max_ang, self.max_ang))
            self.cmd_pub.publish(twist)

        # publish features as Float32MultiArray for the controller/visualizer
        fa = Float32MultiArray() 
        fa.data = s.tolist()
        self.features_pub.publish(fa)

        # annotated image for visualization
        annotated = cv_img.copy()
        # draw detected points and desired points (map back to image pixels)
        for i,(u,v) in enumerate(pts):
            cv2.circle(annotated, (int(u), int(v)), 6, (0,255,0), -1)   # current: green
        # desired points need to be mapped back: s_des are centered coords
        for i in range(0, len(self.s_des), 2):
            uc = self.s_des[i]; vc = self.s_des[i+1]
            up = int(uc + self.cx); vp = int(vc + self.cy)
            cv2.circle(annotated, (up, vp), 5, (0,0,255), 2)  # desired: red circle outline
        # show error magnitude
        err_norm = np.linalg.norm(e)
        cv2.putText(annotated, f'err_norm={err_norm:.1f}', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255,255,255), 2)
        self.publish_annotated(annotated)

        # optionally write video
        self.write_video_frame(annotated)

    def detect_circles(self, img_bgr):
        # Lightweight color segmentation assuming 4 colored circles with unique colors.
        # Strategy: threshold HSV ranges for expected colors (e.g., red, green, blue, yellow).
        # Fallback: HoughCircles on grayscale with contour filtering.
        hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
        h,w = img_bgr.shape[:2]

        # define candidate HSV masks (tweak these per your circles' colors)
        ranges = [
            ((0, 90, 90),(10,255,255)),    # red low range
            ((50, 100, 100),(80,255,255)), # green
            ((100,100,100),(130,255,255)), # blue
            ((15,100,100),(35,255,255))    # yellow/orange
        ]
        centers = []
        for lo,hi in ranges:
            lo = np.array(lo); hi = np.array(hi)
            mask = cv2.inRange(hsv, lo, hi)
            # morphological cleanup
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5,5), np.uint8))
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if len(cnts) == 0:
                continue
            # largest contour
            c = max(cnts, key=cv2.contourArea)
            area = cv2.contourArea(c)
            if area < 30:   # ignore tiny
                continue
            M = cv2.moments(c)
            if M['m00'] == 0:
                continue
            cx = int(M['m10']/M['m00']); cy = int(M['m01']/M['m00'])
            centers.append((cx, cy))
        # If we detected all 4 centers via HSV, return them
        if len(centers) >= 4:
            # if more than 4, pick four largest by proximity / area not implemented -> just pick first 4
            return centers[:4]

        # Fallback to HoughCircles
        gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.medianBlur(gray, 5)
        circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1.2, minDist=30,
                                   param1=50, param2=30, minRadius=6, maxRadius=60)
        if circles is not None:
            circles = np.uint16(np.around(circles))
            centers = []
            for c in circles[0, :]:
                centers.append((int(c[0]), int(c[1])))
            if len(centers) >= 4:
                return centers[:4]

        return None

    def publish_annotated(self, img):
        msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        self.annot_pub.publish(msg)

    def write_video_frame(self, frame):
        if self.video_writer is None:
            h,w = frame.shape[:2]
            fourcc = cv2.VideoWriter_fourcc(*'XVID')
            self.video_writer = cv2.VideoWriter(self.get_parameter('output_video').get_parameter_value().string_value, fourcc, 10.0, (w,h))
            self.get_logger().info('Video writer opened')
        self.video_writer.write(frame)

def main(args=None):
    rclpy.init(args=args)
    node = IBVSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.video_writer is not None:
            node.video_writer.release()
        node.destroy_node()
        rclpy.shutdown()
