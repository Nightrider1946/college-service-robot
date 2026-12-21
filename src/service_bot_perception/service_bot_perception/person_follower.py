#!/usr/bin/env python3
"""Follow a person seen by the camera, using the lidar for distance and safety.

Subscribes: camera/image_raw (sensor_msgs/Image), scan (sensor_msgs/LaserScan)
Publishes : cmd_vel (geometry_msgs/Twist)
            person_follower/debug_image (sensor_msgs/Image), boxes drawn on
            the camera image, view it with rqt_image_view
Services  : person_follower/enable (std_srvs/SetBool), start / pause following

How it works:
  1. The detector finds people in the image. The tracker locks on to the
     closest one (biggest box) and keeps following that same person.
  2. Turn: the box's left/right position gives the angle to the person,
     the robot turns to keep them in the middle.
  3. Drive: the lidar range in that direction gives the distance (falls
     back to the box size if the lidar has nothing there). The robot drives
     to keep ``follow_distance`` metres away.
  4. Safety: it never drives forward if the lidar sees anything closer than
     ``stop_distance`` in front, and stops when the person or the camera is
     lost.
"""
import math

import cv2
import numpy as np
import rclpy
import rclpy.time
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from .detectors import make_detector
from .follow_logic import (FollowParams, TargetTracker, bearing_from_box,
                           distance_from_box, follow_command, ramp,
                           scan_range_at, wrap_angle)


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')
        d = self.declare_parameter
        d('detector', 'yolo')            # 'yolo' or 'hog'
        d('yolo_model', 'yolov8n.pt')    # downloaded automatically the first time
        d('yolo_imgsz', 416)
        d('device', 'cpu')               # 'cpu', or '0' for an NVIDIA GPU
        d('confidence', 0.4)
        d('enabled', True)
        d('follow_distance', 1.0)
        d('distance_deadband', 0.15)
        d('angle_deadband_deg', 3.0)
        d('k_linear', 0.6)
        d('k_angular', 1.5)
        d('max_linear', 0.22)
        d('max_reverse', 0.0)
        d('max_angular', 0.6)
        d('max_accel', 0.5)              # m/s^2
        d('max_ang_accel', 2.0)          # rad/s^2
        d('camera_hfov_deg', 65.0)       # horizontal field of view of the phone camera
        d('person_height', 1.7)          # m, for the camera-only distance guess
        d('use_scan', True)
        d('scan_yaw_from_tf', True)      # read the lidar's yaw from TF (base_frame -> scan frame)
        d('base_frame', 'base_footprint')
        d('scan_yaw_offset', 1.5708)     # used only if TF is off / missing; = lidar_yaw
        d('scan_window_deg', 4.0)
        d('stop_distance', 0.4)          # m, nothing may be closer than this in front
        d('safety_angle_deg', 25.0)
        d('lost_timeout', 2.0)           # s, then lock on to someone else
        d('hold_time', 1.0)              # s, keep following the last seen spot if frames miss
        d('camera_latency', 0.25)        # s, phone stream delay, corrected with odometry
        d('use_odom', True)              # correct for the robot's turn since the frame was taken
        d('odom_frame', 'odom')
        d('distance_filter', 0.5)        # 0 = no smoothing, 0.9 = heavy smoothing
        d('search_angular', 0.0)         # rad/s, >0 turns to look for a lost person
        d('image_timeout', 1.0)          # s without images -> stop
        d('rate', 10.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.enabled = bool(g('enabled'))
        self.p = FollowParams(
            follow_distance=float(g('follow_distance')),
            distance_deadband=float(g('distance_deadband')),
            angle_deadband=math.radians(float(g('angle_deadband_deg'))),
            k_linear=float(g('k_linear')),
            k_angular=float(g('k_angular')),
            max_linear=float(g('max_linear')),
            max_reverse=float(g('max_reverse')),
            max_angular=float(g('max_angular')),
            hfov=math.radians(float(g('camera_hfov_deg'))),
        )
        self.person_height = float(g('person_height'))
        self.use_scan = bool(g('use_scan'))
        self.scan_yaw_offset = float(g('scan_yaw_offset'))
        self.scan_yaw_from_tf = bool(g('scan_yaw_from_tf'))
        self.scan_yaw_known = not self.scan_yaw_from_tf
        self.base_frame = str(g('base_frame'))
        self.hold_time = float(g('hold_time'))
        self.camera_latency = float(g('camera_latency'))
        self.use_odom = bool(g('use_odom'))
        self.odom_frame = str(g('odom_frame'))
        self.distance_filter = float(g('distance_filter'))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan_window = math.radians(float(g('scan_window_deg')))
        self.stop_distance = float(g('stop_distance'))
        self.safety_angle = math.radians(float(g('safety_angle_deg')))
        self.search_angular = float(g('search_angular'))
        self.image_timeout = float(g('image_timeout'))
        self.rate = float(g('rate'))
        self.max_dv = float(g('max_accel')) / self.rate
        self.max_dw = float(g('max_ang_accel')) / self.rate

        self.get_logger().info(
            f"Loading detector '{g('detector')}' (YOLO downloads its model the first "
            'time, this can take a minute)...')
        self.detector = make_detector(
            g('detector'), model=g('yolo_model'), imgsz=int(g('yolo_imgsz')),
            conf=float(g('confidence')), device=str(g('device')))
        self.tracker = TargetTracker(lost_timeout=float(g('lost_timeout')))

        # Latest results, written by the image callback, read by the control loop
        self.target_bearing = None
        self.target_cam_dist = None
        self.target_time = None      # when the person was last seen
        self.target_yaw = None       # robot heading (odom) when that frame was taken
        self.dist_f = None
        self.last_image_time = None
        self.last_bearing_sign = 1.0
        self.scan = None
        self.cmd = (0.0, 0.0)
        self.was_moving = False
        self.status = 'waiting for camera'
        self.n_people = 0
        self.n_frames = 0

        # Detection is slow, give it its own thread so control keeps running.
        det_group = MutuallyExclusiveCallbackGroup()
        ctl_group = MutuallyExclusiveCallbackGroup()
        latest_only = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, 'camera/image_raw', self.image_cb,
                                 latest_only, callback_group=det_group)
        self.create_subscription(LaserScan, 'scan', self.scan_cb,
                                 qos_profile_sensor_data, callback_group=ctl_group)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.debug_pub = self.create_publisher(Image, 'person_follower/debug_image', 1)
        self.create_service(SetBool, 'person_follower/enable', self.enable_cb,
                            callback_group=ctl_group)
        self.create_timer(1.0 / self.rate, self.control, callback_group=ctl_group)
        self.create_timer(2.0, self.log_status, callback_group=ctl_group)
        self.get_logger().info(
            f"Detector loaded. Following is {'ON' if self.enabled else 'OFF'}. Toggle with: "
            "ros2 service call /person_follower/enable std_srvs/srv/SetBool "
            "\"{data: false}\"")

    # ---------------- callbacks ----------------
    def enable_cb(self, req, res):
        self.enabled = bool(req.data)
        self.tracker.reset()
        self.target_time = None
        res.success = True
        res.message = 'following ON' if self.enabled else 'following OFF'
        self.get_logger().info(res.message)
        return res

    def scan_cb(self, msg):
        if not self.scan_yaw_known:
            self.lookup_scan_yaw(msg.header.frame_id)
        self.scan = msg

    def lookup_scan_yaw(self, scan_frame):
        """Scan angles are in the lidar frame. Get its yaw on the robot from TF."""
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, scan_frame, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(
                f'No TF {self.base_frame} -> {scan_frame} yet ({e.__class__.__name__}), '
                f'using scan_yaw_offset {self.scan_yaw_offset:.3f}', throttle_duration_sec=5.0)
            return
        q = t.transform.rotation
        self.scan_yaw_offset = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.scan_yaw_known = True
        self.get_logger().info(
            f'Lidar yaw from TF: {math.degrees(self.scan_yaw_offset):.1f} deg')

    def image_cb(self, msg):
        if msg.encoding not in ('bgr8', 'rgb8'):
            self.get_logger().error(f'Unsupported image encoding {msg.encoding}',
                                    throttle_duration_sec=5.0)
            return
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.step // 3, 3)[:, :msg.width]
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        now = self.now_s()
        # Robot heading when this frame was taken (before the slow detector runs)
        yaw_at_frame = self.odom_yaw(now - self.camera_latency)
        try:
            boxes = self.detector.detect(frame)
        except Exception as e:  # keep running and say why, instead of dying
            self.get_logger().error(f'Detector failed: {e!r}', throttle_duration_sec=5.0)
            boxes = []
        target = self.tracker.update(boxes, now)
        self.n_people = len(boxes)
        self.n_frames += 1
        h, w = frame.shape[:2]
        if target is not None:
            self.target_bearing = bearing_from_box(target, w, self.p.hfov)
            self.target_cam_dist = distance_from_box(
                target, w, h, self.p.hfov, self.person_height)
            self.target_time = now
            self.target_yaw = yaw_at_frame
            if abs(self.target_bearing) > 0.05:
                self.last_bearing_sign = math.copysign(1.0, self.target_bearing)
        # A missed frame does not clear the target: control() keeps following
        # the last seen spot for hold_time seconds.
        self.last_image_time = now
        if self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(frame, boxes, target, msg.header)

    # ---------------- control loop ----------------
    def control(self):
        lin, ang = 0.0, 0.0
        now = self.now_s()
        if not self.enabled:
            self.status = 'paused'
        elif self.last_image_time is None or now - self.last_image_time > self.image_timeout:
            self.status = 'no camera images'
        elif self.target_time is None or now - self.target_time > self.hold_time:
            self.status = 'no person'
            self.dist_f = None
            if self.search_angular > 0 and self.tracker.target is None:
                self.status = 'searching'
                ang = self.last_bearing_sign * self.search_angular
        else:
            bearing = self.target_bearing
            # The image is old (stream + detector delay). Subtract how far the
            # robot has turned since then, or it over-turns and wobbles.
            yaw_now = self.odom_yaw()
            if yaw_now is not None and self.target_yaw is not None:
                bearing = wrap_angle(bearing - (yaw_now - self.target_yaw))
            dist, src = self.person_distance(bearing, self.target_cam_dist)
            if dist is not None:
                a = self.distance_filter if self.dist_f is not None else 0.0
                self.dist_f = a * self.dist_f + (1.0 - a) * dist if a else dist
                dist = self.dist_f
            lin, ang = follow_command(bearing, dist, self.p, moving=self.cmd[0] > 0.02)
            dtxt = f'{dist:.2f} m ({src})' if dist is not None else 'unknown'
            self.status = (f'following: angle {math.degrees(bearing):+.0f} deg, '
                           f'distance {dtxt}')

        front = self.front_clearance()
        if lin > 0 and front is not None and front < self.stop_distance:
            lin = 0.0
            self.status += f' | BLOCKED, obstacle at {front:.2f} m'

        lin = ramp(self.cmd[0], lin, self.max_dv)
        ang = ramp(self.cmd[1], ang, self.max_dw)
        if lin > 0 and front is not None and front < self.stop_distance:
            lin = 0.0  # no ramp-down into an obstacle
        self.cmd = (lin, ang)

        moving = abs(lin) > 1e-3 or abs(ang) > 1e-3
        # Publish while moving, plus one zero command when we stop. Staying
        # quiet when idle lets you still drive with teleop.
        if moving or self.was_moving:
            t = Twist()
            t.linear.x = lin
            t.angular.z = ang
            self.cmd_pub.publish(t)
        self.was_moving = moving

    def person_distance(self, bearing, cam_dist):
        """Pick the lidar range in the person's direction if it makes sense."""
        lidar = None
        if self.use_scan and self.scan is not None:
            s = self.scan
            lidar = scan_range_at(s.ranges, s.angle_min, s.angle_increment,
                                  bearing - self.scan_yaw_offset, self.scan_window,
                                  s.range_min, s.range_max)
        if lidar is not None and (cam_dist is None or lidar < 1.5 * cam_dist):
            return lidar, 'lidar'
        if cam_dist is not None:
            return cam_dist, 'camera'
        return None, ''

    def front_clearance(self):
        if self.scan is None:
            return None
        s = self.scan
        return scan_range_at(s.ranges, s.angle_min, s.angle_increment,
                             -self.scan_yaw_offset, self.safety_angle,
                             s.range_min, s.range_max, rank=2)

    # ---------------- helpers ----------------
    def odom_yaw(self, at=None):
        """Robot heading in the odom frame (now, or at time ``at`` in seconds)."""
        if not self.use_odom:
            return None
        for t in ([at] if at is not None else []) + [None]:
            stamp = rclpy.time.Time() if t is None else rclpy.time.Time(
                nanoseconds=int(t * 1e9))
            try:
                tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, stamp)
            except Exception:
                continue
            q = tf.transform.rotation
            return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return None

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log_status(self):
        fps = self.n_frames / 2.0
        self.n_frames = 0
        self.get_logger().info(
            f'{self.status} | detector {fps:.1f} fps, {self.n_people} people in view'
            f' | cmd v={self.cmd[0]:.2f} w={self.cmd[1]:.2f}')

    def publish_debug(self, frame, boxes, target, header):
        img = frame.copy()
        for b in boxes:
            colour = (0, 220, 0) if b is target else (0, 140, 255)
            cv2.rectangle(img, (int(b.x1), int(b.y1)), (int(b.x2), int(b.y2)), colour, 2)
            label = f'id {b.track_id}' if b.track_id >= 0 else f'{b.score:.2f}'
            cv2.putText(img, label, (int(b.x1), max(15, int(b.y1) - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 2)
        cv2.putText(img, self.status[:70], (5, img.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        msg = Image()
        msg.header = header
        msg.height, msg.width = img.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = img.tobytes()
        self.debug_pub.publish(msg)

    def stop(self):
        self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = PersonFollower()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
