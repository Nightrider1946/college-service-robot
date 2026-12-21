#!/usr/bin/env python3
"""Follow a person seen by the camera, using the lidar for distance and safety.

Two modes (parameter ``mode``):

nav2 (default): the person's position on the map is sent to Nav2 as a goal
  that moves with them, so Nav2 plans a path to them around obstacles and
  drives. If the person disappears (e.g. turns a corner), the robot drives to
  where they should be by now, looks around towards the side they went, and
  locks on again to the person closest to that spot. Needs Nav2 running and
  localized (AMCL on a saved map, or SLAM).

direct: no Nav2. The robot turns and drives straight at the person itself
  (described below). Simple, but it can't steer around obstacles, it only
  stops in front of them.

Subscribes: camera/image_raw (sensor_msgs/Image), scan (sensor_msgs/LaserScan)
Publishes : cmd_vel (geometry_msgs/Twist), direct mode and nav2 search turn
            goal_update (geometry_msgs/PoseStamped), nav2 mode: moving goal
            person_follower/person_pose (geometry_msgs/PoseStamped), for RViz
            person_follower/debug_image (sensor_msgs/Image), boxes drawn on
            the camera image, view it with rqt_image_view
Actions   : navigate_to_pose (nav2_msgs/NavigateToPose), nav2 mode
Services  : person_follower/enable (std_srvs/SetBool), start / pause following

How direct mode works:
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
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from .detectors import make_detector
from .follow_logic import (FollowParams, PersonTrack, TargetTracker, approach_pose,
                           bearing_from_box, distance_from_box, follow_command,
                           ramp, scan_range_at, wrap_angle)


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')
        d = self.declare_parameter
        d('mode', 'nav2')                # 'nav2' (plans around obstacles) or 'direct'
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
        d('search_angular', 0.4)         # rad/s turning to look for a lost person, 0 = off
        # nav2 mode
        d('global_frame', 'map')         # frame Nav2 plans in
        d('follow_bt', '')               # behavior tree file, '' = the one in this package
        d('goal_rate', 2.0)              # Hz, how often the moving goal is updated
        d('predict_time', 1.0)           # s, when lost: go where the person should be after this
        d('predict_max_dist', 1.0)       # m, at most this far past where they were last seen
        # m, after losing them only accept a person this close to the predicted
        # spot, so it doesn't switch to someone else
        d('reacquire_radius', 1.5)
        d('reacquire_growth', 0.7)       # m/s, the radius grows while they are gone (they walk on)
        d('forget_time', 30.0)           # s, after this anyone may be followed again
        d('image_timeout', 1.0)          # s without images -> stop
        d('rate', 10.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.enabled = bool(g('enabled'))
        self.mode = str(g('mode'))
        if self.mode not in ('nav2', 'direct'):
            raise ValueError(f"mode must be 'nav2' or 'direct', not '{self.mode}'")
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
        self.global_frame = str(g('global_frame'))
        self.follow_bt = str(g('follow_bt')) or (
            get_package_share_directory('service_bot_perception')
            + '/behavior_trees/follow_person.xml')
        self.goal_period = 1.0 / float(g('goal_rate'))
        self.predict_time = float(g('predict_time'))
        self.predict_max_dist = float(g('predict_max_dist'))
        self.reacquire_radius = float(g('reacquire_radius'))
        self.forget_time = float(g('forget_time'))
        self.reacquire_growth = float(g('reacquire_growth'))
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
        # nav2 mode state
        self.track = PersonTrack()       # person positions in global_frame
        self.lost_time = None
        self.state = 'idle'              # idle / follow / go_last / search / lost
        self.goal_handle = None
        self.goal_kind = None            # 'follow' or 'go_last' while a goal is active
        self.goal_token = 0
        self.goal_done = True
        self.last_goal_send = -1e9
        self.last_goal_update = -1e9
        self.search_dir = 1.0
        self.search_turned = 0.0
        self.search_last_yaw = None
        self.track_rejects = 0
        self.go_tries = 0
        self.go_failed = False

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
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_update', 10)
        self.person_pub = self.create_publisher(PoseStamped, 'person_follower/person_pose', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                callback_group=ReentrantCallbackGroup())
        if self.mode == 'nav2':
            self.get_logger().info(
                f'Mode nav2: Nav2 drives, goals in {self.global_frame}, tree {self.follow_bt}')
        else:
            self.get_logger().info('Mode direct: no obstacle avoidance, only a safety stop')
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
        self.track.clear()
        self.lost_time = None
        if not self.enabled:
            self.cancel_goal()
            self.state = 'idle'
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
        choose = None
        if (self.mode == 'nav2' and self.track.last() is not None
                and self.lost_time is not None and now - self.lost_time < self.forget_time):
            choose = lambda bs: self.choose_near_prediction(bs, frame, yaw_at_frame, now)  # noqa
        target = self.tracker.update(boxes, now, choose=choose)
        self.n_people = len(boxes)
        self.n_frames += 1
        h, w = frame.shape[:2]
        if target is not None:
            self.target_bearing = bearing_from_box(target, w, self.p.hfov)
            self.target_cam_dist = distance_from_box(
                target, w, h, self.p.hfov, self.person_height)
            self.target_time = now
            self.target_yaw = yaw_at_frame
            self.lost_time = None
            if self.mode == 'nav2':
                pos = self.person_global(self.target_bearing, yaw_at_frame,
                                         self.target_cam_dist)
                if pos is not None:
                    self.add_to_track(now, pos)
            if abs(self.target_bearing) > 0.05:
                self.last_bearing_sign = math.copysign(1.0, self.target_bearing)
        # A missed frame does not clear the target: control() keeps following
        # the last seen spot for hold_time seconds.
        self.last_image_time = now
        if self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(frame, boxes, target, msg.header)

    # ---------------- control loop ----------------
    def control(self):
        if self.mode == 'nav2':
            self.control_nav2()
        else:
            self.control_direct()

    def control_direct(self):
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

    # ---------------- nav2 mode ----------------
    def control_nav2(self):
        now = self.now_s()
        if not self.enabled:
            self.status = 'paused'
            return
        if self.last_image_time is None or now - self.last_image_time > self.image_timeout:
            self.status = 'no camera images'
            if self.state == 'search':
                self.send_twist(0.0, 0.0)
            return
        seen = self.target_time is not None and now - self.target_time <= self.hold_time
        robot = self.lookup_pose(self.global_frame)
        if robot is None:
            self.status = (f'no TF {self.global_frame} -> {self.base_frame}: '
                           'is Nav2 localized (2D Pose Estimate) or SLAM running?')
            return

        if seen and self.track.last() is not None:
            if self.state == 'search':
                self.send_twist(0.0, 0.0)
            if self.state != 'follow' and self.goal_kind == 'go_last':
                self.cancel_goal()
            self.state = 'follow'
            px, py = self.track.predict(now + 0.3, 0.5)  # small lead, the data is a bit old
            self.publish_person(px, py)
            gx, gy, gyaw = approach_pose(robot[0], robot[1], px, py, self.p.follow_distance)
            if self.goal_kind == 'follow' and not self.goal_done:
                if now - self.last_goal_update >= self.goal_period:
                    self.goal_pub.publish(self.make_pose(gx, gy, gyaw))
                    self.last_goal_update = now
            elif now - self.last_goal_send > 1.0:
                self.send_goal(gx, gy, gyaw, 'follow')
            d = math.hypot(px - robot[0], py - robot[1])
            self.status = f'following with Nav2, person {d:.2f} m away'
            return

        if self.state == 'follow':
            # Just lost them: head for where they should be by now.
            self.lost_time = self.target_time or now
            last = self.track.last()
            if last is None:
                self.state = 'idle'
                return
            pred = self.track.predict(last[0] + self.predict_time, self.predict_max_dist)
            vx, vy = self.track.velocity()
            if math.hypot(vx, vy) > 0.15:
                heading = math.atan2(vy, vx)
                # turn the way they were going, relative to the robot
                cross = math.cos(robot[2]) * vy - math.sin(robot[2]) * vx
                self.search_dir = 1.0 if cross >= 0 else -1.0
            else:
                heading = math.atan2(pred[1] - robot[1], pred[0] - robot[0])
                self.search_dir = self.last_bearing_sign
            self.cancel_goal()
            self.send_goal(pred[0], pred[1], heading, 'go_last')
            self.go_start = now
            self.go_tries = 1
            self.go_heading = heading
            self.state = 'go_last'
            self.get_logger().info(
                f'Person lost, going to where they should be ({pred[0]:.2f}, {pred[1]:.2f})')
        elif self.state == 'go_last':
            self.status = 'person lost, going to where they were heading'
            if (self.goal_done and now - self.last_goal_send > 1.0) or now - self.go_start > 30:
                last = self.track.last()
                if self.go_failed and self.go_tries == 1 and last is not None:
                    # predicted spot unreachable (e.g. inside a wall): go to the last seen spot
                    self.go_tries = 2
                    self.send_goal(last[1], last[2], self.go_heading, 'go_last')
                else:
                    self.cancel_goal()
                    self.start_search()
        elif self.state == 'search':
            yaw = self.odom_yaw()
            if yaw is not None and self.search_last_yaw is not None:
                self.search_turned += abs(wrap_angle(yaw - self.search_last_yaw))
            self.search_last_yaw = yaw
            if self.search_angular <= 0 or self.search_turned >= 2 * math.pi:
                self.send_twist(0.0, 0.0)
                self.state = 'lost'
                self.get_logger().info('Person not found. Waiting for them to come back.')
            else:
                self.send_twist(0.0, self.search_dir * self.search_angular)
                self.status = (f'looking around for the person '
                               f'({math.degrees(self.search_turned):.0f} deg turned)')
        elif self.state == 'lost':
            self.status = 'person lost, waiting (stand in front of the camera)'
        else:
            self.status = 'no person'

    def add_to_track(self, now, pos):
        """Add a person position, ignoring single jumps that can't be walking."""
        last = self.track.last()
        if last is not None:
            pred = self.track.predict(now, 5.0)
            jump = math.hypot(pos[0] - pred[0], pos[1] - pred[1])
            if jump > 0.7 + 2.0 * (now - last[0]):
                self.track_rejects += 1
                if self.track_rejects < 3:
                    return
                self.track.clear()   # 3 in a row: the person really is there
        self.track_rejects = 0
        self.track.add(now, pos[0], pos[1])

    def start_search(self):
        self.state = 'search'
        self.search_turned = 0.0
        self.search_last_yaw = self.odom_yaw()

    def choose_near_prediction(self, boxes, frame, yaw_at_frame, now):
        """After losing the person, accept only someone near where they should be."""
        last = self.track.last()
        pred = self.track.predict(min(now, last[0] + self.predict_time), self.predict_max_dist)
        h, w = frame.shape[:2]
        radius = self.reacquire_radius + self.reacquire_growth * max(0.0, now - self.lost_time)
        best, best_d = None, radius
        for b in boxes:
            pos = self.person_global(bearing_from_box(b, w, self.p.hfov), yaw_at_frame,
                                     distance_from_box(b, w, h, self.p.hfov,
                                                       self.person_height))
            if pos is None:
                continue
            dd = math.hypot(pos[0] - pred[0], pos[1] - pred[1])
            if dd < best_d:
                best, best_d = b, dd
        return best

    def person_global(self, bearing, yaw_at_frame, cam_dist):
        """Person position (x, y) in global_frame from a detection."""
        robot = self.lookup_pose(self.global_frame)
        if robot is None:
            return None
        yaw_now = self.odom_yaw()
        if yaw_now is not None and yaw_at_frame is not None:
            bearing = wrap_angle(bearing - (yaw_now - yaw_at_frame))
        dist, _ = self.person_distance(bearing, cam_dist)
        if dist is None:
            return None
        a = robot[2] + bearing
        return robot[0] + dist * math.cos(a), robot[1] + dist * math.sin(a)

    def make_pose(self, x, y, yaw):
        m = PoseStamped()
        m.header.frame_id = self.global_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        return m

    def publish_person(self, x, y):
        self.person_pub.publish(self.make_pose(x, y, 0.0))

    def send_goal(self, x, y, yaw, kind):
        self.last_goal_send = self.now_s()
        if not self.nav.server_is_ready():
            self.get_logger().warn('Nav2 is not running (no navigate_to_pose action server)',
                                   throttle_duration_sec=5.0)
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(x, y, yaw)
        goal.behavior_tree = self.follow_bt if kind == 'follow' else ''
        self.goal_token += 1
        token = self.goal_token
        self.goal_kind = kind
        self.goal_done = False
        self.go_failed = False
        self.last_goal_update = self.last_goal_send
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_goal_response(f, token))

    def on_goal_response(self, fut, token):
        handle = fut.result()
        if token != self.goal_token:      # an old goal: we moved on already
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().warn('Nav2 rejected the goal')
            self.goal_done = True
            self.go_failed = True
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_goal_result(f, token))

    def on_goal_result(self, fut, token):
        if token != self.goal_token:
            return
        status = fut.result().status
        self.go_failed = status != GoalStatus.STATUS_SUCCEEDED
        if status != GoalStatus.STATUS_SUCCEEDED and self.goal_kind == 'follow':
            self.get_logger().warn(
                f'Nav2 stopped following (status {status}), e.g. no path to the person. '
                'Retrying.', throttle_duration_sec=5.0)
        self.goal_done = True
        self.goal_handle = None

    def cancel_goal(self):
        self.goal_token += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.goal_kind = None
        self.goal_done = True

    def send_twist(self, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.cmd_pub.publish(t)
        self.cmd = (lin, ang)

    def person_distance(self, bearing, cam_dist):
        """Pick the lidar range in the person's direction if it makes sense."""
        lidar = None
        if self.use_scan and self.scan is not None:
            s = self.scan
            lidar = scan_range_at(s.ranges, s.angle_min, s.angle_increment,
                                  bearing - self.scan_yaw_offset, self.scan_window,
                                  s.range_min, s.range_max)
        # The lidar is exact but may hit something else in that direction (a chair
        # in front of the person, a wall behind a gap between the legs), so it
        # must roughly agree with the camera's guess from the box size.
        if lidar is not None and (cam_dist is None or 0.45 * cam_dist < lidar < 1.6 * cam_dist):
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
        pose = self.lookup_pose(self.odom_frame, at)
        return None if pose is None else pose[2]

    def lookup_pose(self, frame, at=None):
        """Robot (x, y, yaw) in ``frame``, now or at time ``at`` (falls back to latest)."""
        for t in ([at] if at is not None else []) + [None]:
            stamp = rclpy.time.Time() if t is None else rclpy.time.Time(
                nanoseconds=int(t * 1e9))
            try:
                tf = self.tf_buffer.lookup_transform(frame, self.base_frame, stamp)
            except Exception:
                continue
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return tf.transform.translation.x, tf.transform.translation.y, yaw
        return None

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log_status(self):
        fps = self.n_frames / 2.0
        self.n_frames = 0
        self.get_logger().info(
            f'{self.status} | detector {fps:.1f} fps, {self.n_people} people in view'
            + (f' | cmd v={self.cmd[0]:.2f} w={self.cmd[1]:.2f}' if self.mode == 'direct'
               else ''))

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
        self.cancel_goal()
        self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = PersonFollower()
    executor = MultiThreadedExecutor(num_threads=3)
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
