#!/usr/bin/env python3
"""ESP32 serial bridge with wheel odometry.

Talks to the ESP32 sketch over USB serial:
  laptop -> ESP32 : "M <left_pwm> <right_pwm>\n"
  ESP32 -> laptop : "E <countL> <countR> <rpmL> <rpmR>\n" every 100 ms

Subscribes: cmd_vel (geometry_msgs/Twist)
Publishes : odom (nav_msgs/Odometry), TF odom -> base_footprint,
            joint_states for the two drive wheels (so robot_state_publisher
            can place the wheel links).
"""
import math

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class OdomBridge(Node):
    def __init__(self):
        super().__init__('odom_bridge')

        p = self.declare_parameter
        p('port', '/dev/ttyACM0')
        p('baud', 115200)
        # Geometry: defaults are the URDF values. Calibrate on the real bot.
        p('wheel_radius', 0.075)        # m
        p('wheel_separation', 0.56)     # m, centre of left tyre to centre of right tyre
        p('counts_per_rev', 12532.0)    # encoder counts per OUTPUT shaft revolution
        p('invert_left_encoder', False)
        p('invert_right_encoder', False)
        # Open-loop cmd_vel -> PWM mapping (same as motor_test.py)
        p('max_lin', 0.5)
        p('max_ang', 1.0)
        p('max_pwm', 80)
        p('cmd_timeout', 0.5)           # s, stop resending cmd after this
        # Frames / output
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('publish_tf', True)
        p('left_wheel_joint', 'base_front_left_wheel_joint')
        p('right_wheel_joint', 'base_front_right_wheel_joint')

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.r = float(g('wheel_radius'))
        self.sep = float(g('wheel_separation'))
        self.cpr = float(g('counts_per_rev'))
        self.inv_l = bool(g('invert_left_encoder'))
        self.inv_r = bool(g('invert_right_encoder'))
        self.max_lin = float(g('max_lin'))
        self.max_ang = float(g('max_ang'))
        self.max_pwm = int(g('max_pwm'))
        self.cmd_timeout = float(g('cmd_timeout'))
        self.odom_frame = g('odom_frame')
        self.base_frame = g('base_frame')
        self.publish_tf = bool(g('publish_tf'))
        self.joint_names = [g('left_wheel_joint'), g('right_wheel_joint')]

        self.ser = serial.Serial(g('port'), int(g('baud')), timeout=0.0)
        self.get_logger().info(
            f"Opened {g('port')}. r={self.r} m, sep={self.sep} m, CPR={self.cpr}")

        # Odometry state
        self.x = self.y = self.th = 0.0
        self.th_total = 0.0      # unwrapped heading, for calibration
        self.dist_total = 0.0    # signed distance travelled, for calibration
        self.last_counts = None
        self.last_stamp = None
        self.wheel_pos = [0.0, 0.0]
        self.buf = b''

        # Command state
        self.cmd = (0, 0)
        self.cmd_time = None

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_br = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_cb, 10)
        self.create_timer(0.01, self.read_serial)
        self.create_timer(0.1, self.send_cmd)
        self.create_timer(2.0, self.log_calib)

    # ---------------- commands ----------------
    def cmd_cb(self, msg):
        lin = msg.linear.x / self.max_lin
        ang = msg.angular.z / self.max_ang
        left, right = lin - ang, lin + ang
        m = max(abs(left), abs(right), 1.0)
        self.cmd = (int(left / m * self.max_pwm), int(right / m * self.max_pwm))
        self.cmd_time = self.get_clock().now()
        self.write_cmd()

    def send_cmd(self):
        # Re-send the last command at 10 Hz so the ESP32's 800 ms watchdog
        # doesn't stop the motors while a key is held; stop after cmd_timeout.
        if self.cmd_time is None:
            return
        age = (self.get_clock().now() - self.cmd_time).nanoseconds * 1e-9
        if age > self.cmd_timeout:
            self.cmd = (0, 0)
            self.cmd_time = None
        self.write_cmd()

    def write_cmd(self):
        try:
            self.ser.write(f"M {self.cmd[0]} {self.cmd[1]}\n".encode())
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write failed: {e}', throttle_duration_sec=2.0)

    # ---------------- encoders / odometry ----------------
    def read_serial(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except serial.SerialException as e:
            self.get_logger().error(f'Serial read failed: {e}', throttle_duration_sec=2.0)
            return
        while b'\n' in self.buf:
            line, self.buf = self.buf.split(b'\n', 1)
            parts = line.decode(errors='ignore').split()
            if len(parts) == 5 and parts[0] == 'E':
                try:
                    cl, cr = int(parts[1]), int(parts[2])
                except ValueError:
                    continue
                self.update(cl, cr)

    def update(self, cl, cr):
        if self.inv_l:
            cl = -cl
        if self.inv_r:
            cr = -cr
        now = self.get_clock().now()

        if self.last_counts is None:
            self.last_counts = (cl, cr)
            self.last_stamp = now
            return

        dcl = cl - self.last_counts[0]
        dcr = cr - self.last_counts[1]
        dt = (now - self.last_stamp).nanoseconds * 1e-9
        self.last_counts = (cl, cr)
        self.last_stamp = now

        # A jump of more than ~2 output revolutions in one 100 ms sample means
        # the ESP32 reset (counts went back to 0). Re-baseline, don't integrate.
        if abs(dcl) > 2 * self.cpr or abs(dcr) > 2 * self.cpr:
            self.get_logger().warn('Encoder jump detected (ESP32 reset?). Re-baselining.')
            return

        rad_per_count = 2.0 * math.pi / self.cpr
        dphl, dphr = dcl * rad_per_count, dcr * rad_per_count
        self.wheel_pos[0] += dphl
        self.wheel_pos[1] += dphr

        dl, dr = dphl * self.r, dphr * self.r
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.sep

        # Midpoint integration
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        self.th_total += dth
        self.dist_total += ds

        vx = ds / dt if dt > 1e-4 else 0.0
        wz = dth / dt if dt > 1e-4 else 0.0
        self.publish(now, vx, wz)

    def publish(self, now, vx, wz):
        stamp = now.to_msg()
        q = yaw_to_quat(self.th)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.01      # x, y
        pc[14] = pc[21] = pc[28] = 1e6  # z, roll, pitch (unused)
        pc[35] = 0.05             # yaw
        odom.pose.covariance = pc
        tc = [0.0] * 36
        tc[0] = 0.01
        tc[7] = tc[14] = tc[21] = tc[28] = 1e6
        tc[35] = 0.05
        odom.twist.covariance = tc
        self.odom_pub.publish(odom)

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf_br.sendTransform(t)

        js = JointState()
        js.header.stamp = stamp
        js.name = self.joint_names
        js.position = list(self.wheel_pos)
        self.js_pub.publish(js)

    def log_calib(self):
        self.get_logger().info(
            f'odom x={self.x:.3f} y={self.y:.3f} yaw={math.degrees(self.th):.1f}deg | '
            f'total dist={self.dist_total:.3f} m, total turn={math.degrees(self.th_total):.1f}deg')

    def destroy_node(self):
        try:
            self.ser.write(b'M 0 0\n')
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = OdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
