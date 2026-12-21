#!/usr/bin/env python3
"""Publish a phone camera (or any video URL / USB camera) as a ROS image.

Use an IP-camera app on the phone, e.g. "IP Webcam" on Android: it shows a
URL like http://192.168.1.23:8080 ; the video is at  <that URL>/video .
The phone and the robot laptop must be on the same Wi-Fi (or the laptop on
the phone's hotspot).

Publishes: camera/image_raw (sensor_msgs/Image, bgr8)

Parameters:
  url        video URL, e.g. http://192.168.1.23:8080/video .
             A number such as "0" opens a USB webcam instead.
  width      resize frames to this width (0 = keep). Smaller = faster.
  fps        publish rate.
  rotate     0, 90, 180 or 270 degrees clockwise, for how the phone is mounted.
  frame_id   TF frame of the image (camera_link in the URDF).
"""
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

ROTATE = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
          270: cv2.ROTATE_90_COUNTERCLOCKWISE}


class PhoneCamera(Node):
    def __init__(self):
        super().__init__('phone_camera')
        self.url = str(self.declare_parameter('url', 'http://192.168.1.23:8080/video').value)
        self.width = int(self.declare_parameter('width', 640).value)
        fps = float(self.declare_parameter('fps', 15.0).value)
        self.rotate = int(self.declare_parameter('rotate', 0).value)
        self.frame_id = str(self.declare_parameter('frame_id', 'camera_link').value)

        self.pub = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.lock = threading.Lock()
        self.frame = None
        self.frame_seq = 0
        self.sent_seq = 0
        self.running = True
        # A reader thread always keeps only the newest frame. Without this,
        # OpenCV buffers the network stream and the image lags seconds behind.
        self.thread = threading.Thread(target=self.reader, daemon=True)
        self.thread.start()
        self.create_timer(1.0 / fps, self.publish)
        self.get_logger().info(f'Opening camera {self.url}')

    def open(self):
        src = int(self.url) if self.url.isdigit() else self.url
        cap = cv2.VideoCapture(src)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def reader(self):
        cap = None
        while self.running:
            if cap is None or not cap.isOpened():
                cap = self.open()
                if not cap.isOpened():
                    self.get_logger().warn(
                        f'Cannot open {self.url}. Is the IP camera app running and '
                        'the phone on the same Wi-Fi? Retrying...',
                        throttle_duration_sec=5.0)
                    time.sleep(1.0)
                    continue
                self.get_logger().info('Camera connected')
            ok, frame = cap.read()
            if not ok:
                self.get_logger().warn('Camera stream dropped, reconnecting')
                cap.release()
                cap = None
                time.sleep(0.5)
                continue
            with self.lock:
                self.frame = frame
                self.frame_seq += 1
        if cap is not None:
            cap.release()

    def publish(self):
        with self.lock:
            if self.frame is None or self.frame_seq == self.sent_seq:
                return
            frame = self.frame
            self.sent_seq = self.frame_seq
        if self.rotate in ROTATE:
            frame = cv2.rotate(frame, ROTATE[self.rotate])
        if self.width > 0 and frame.shape[1] != self.width:
            s = self.width / float(frame.shape[1])
            frame = cv2.resize(frame, (self.width, int(round(frame.shape[0] * s))))
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self.pub.publish(msg)

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main():
    rclpy.init()
    node = PhoneCamera()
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
