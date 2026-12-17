"""Control the robot from a web page (phone or laptop browser).

Run it on the robot computer while Nav2 is running on the real map:

  ros2 run service_bot_navigation web_control
  # then open  http://<robot-ip>:8080  on a phone/laptop on the same Wi-Fi

The page shows one button per saved location (from locations.yaml), a big
STOP button, the navigation status and the robot's position on the map.

Only the Python standard library is used for the web server, so nothing extra
has to be installed (no rosbridge, no internet needed on the phone).

Options:
  --port 8080            web port
  --file PATH            locations YAML (default ~/service_bot/locations.yaml)
  --base-frame NAME      robot frame for the position (default base_footprint)
  --timeout S            cancel a goal that takes longer than this (default 300)
"""

import argparse
import base64
import json
import math
import os
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from service_bot_navigation import locations


def parse_args(argv):
    p = argparse.ArgumentParser(
        prog='web_control',
        description='Web page to send the robot to named locations.')
    p.add_argument('--port', type=int, default=8080, help='web port (default 8080)')
    p.add_argument('--host', default='0.0.0.0',
                   help='address to listen on (default 0.0.0.0 = all)')
    p.add_argument('--file', default=None,
                   help=f'locations YAML (default: ${locations.ENV_VAR} or '
                        f'{locations.DEFAULT_FILE})')
    p.add_argument('--base-frame', default='base_footprint',
                   help='robot frame used for the position (default base_footprint)')
    p.add_argument('--map-frame', default='map', help='map frame (default map)')
    p.add_argument('--timeout', type=float, default=300.0,
                   help='cancel a goal after this many seconds (default 300)')
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    return p.parse_args(argv)


def page_path():
    """Find index.html: installed share/ folder first, then next to the source."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('service_bot_navigation'),
                            'web', 'index.html')
        if os.path.exists(path):
            return path
    except Exception:  # noqa: BLE001  not installed / no ament index
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(os.path.dirname(here), 'web', 'index.html')


def location_list(path):
    """Saved locations as a JSON-friendly list, in file order."""
    data = locations.load(path)
    out = []
    for name, loc in (data.get('locations') or {}).items():
        try:
            x, y, yaw = locations.get(data, name)
        except (KeyError, TypeError, ValueError):
            continue
        out.append({'name': str(name), 'x': x, 'y': y, 'yaw': yaw,
                    # 0, 0, 0 is the placeholder in locations_example.yaml
                    'unset': x == 0.0 and y == 0.0 and yaw == 0.0})
    return data.get('map'), out


# --------------------------------------------------------------------------
# ROS side: one worker thread owns the Nav2 BasicNavigator (it is not thread
# safe), a second node spins in the background for TF and the /map topic.
# --------------------------------------------------------------------------

class RosBackend:

    def __init__(self, args):
        import rclpy
        from geometry_msgs.msg import Twist
        from nav2_simple_commander.robot_navigator import BasicNavigator
        from nav_msgs.msg import OccupancyGrid
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from tf2_ros import Buffer, TransformListener

        self.args = args
        self.loc_file = args.file or locations.default_path()
        self._lock = threading.Lock()
        self._cmds = queue.Queue()
        self._running = True
        self._status = {'state': 'starting', 'target': None,
                        'message': 'Starting...', 'distance': None,
                        'nav_time': None, 'ready': False}
        self._map = None
        self._map_version = 0

        self.nav = BasicNavigator(node_name='web_control_nav')
        self.node = rclpy.create_node('web_control')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(OccupancyGrid, 'map', self._map_cb, map_qos)
        self.cmd_pub = self.node.create_publisher(Twist, 'cmd_vel', 10)
        self._Twist = Twist

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        self._worker = threading.Thread(target=self._work, daemon=True)
        self._worker.start()

    # ---- called from the web server threads ----

    def status(self):
        with self._lock:
            st = dict(self._status)
            st['map_version'] = self._map_version
        st['pose'] = self._pose()
        st['map_name'], st['locations'] = location_list(self.loc_file)
        return st

    def map_json(self):
        with self._lock:
            return self._map

    def go(self, name):
        _, locs = location_list(self.loc_file)
        loc = next((l for l in locs if l['name'] == name), None)
        if loc is None:
            return False, f"Unknown location '{name}'"
        with self._lock:
            if not self._status['ready']:
                return False, 'Nav2 is not active yet'
        self._cmds.put(('go', loc))
        return True, f'Going to {name}'

    def stop(self):
        self._cmds.put(('stop', None))
        return True, 'Stopping'

    def set_pose(self, name):
        _, locs = location_list(self.loc_file)
        loc = next((l for l in locs if l['name'] == name), None)
        if loc is None:
            return False, f"Unknown location '{name}'"
        self._cmds.put(('pose', loc))
        return True, f'Told the robot it is at {name}'

    def shutdown(self):
        self._running = False
        self._worker.join(timeout=5.0)
        self.executor.shutdown(timeout_sec=1.0)

    # ---- internals ----

    def _set(self, **kw):
        with self._lock:
            self._status.update(kw)

    def _pose(self):
        from rclpy.time import Time
        try:
            t = self.tf_buffer.lookup_transform(
                self.args.map_frame, self.args.base_frame, Time())
        except Exception:  # noqa: BLE001  not localized yet
            return None
        q = t.transform.rotation
        return {'x': t.transform.translation.x, 'y': t.transform.translation.y,
                'yaw': locations.quaternion_to_yaw(q.x, q.y, q.z, q.w)}

    def _map_cb(self, msg):
        import array
        info = msg.info
        o = info.origin
        # int8 cells: -1 (unknown) becomes 255, 0..100 stay as they are.
        raw = array.array('b', msg.data).tobytes()
        m = {'width': info.width, 'height': info.height,
             'resolution': info.resolution,
             'origin': [o.position.x, o.position.y,
                        locations.quaternion_to_yaw(o.orientation.x, o.orientation.y,
                                                    o.orientation.z, o.orientation.w)],
             'data': base64.b64encode(raw).decode('ascii')}
        with self._lock:
            self._map_version += 1
            m['version'] = self._map_version
            self._map = json.dumps(m)

    def _make_pose(self, loc):
        from geometry_msgs.msg import PoseStamped
        pose = PoseStamped()
        pose.header.frame_id = self.args.map_frame
        pose.header.stamp = self.nav.get_clock().now().to_msg()
        pose.pose.position.x = loc['x']
        pose.pose.position.y = loc['y']
        qx, qy, qz, qw = locations.yaw_to_quaternion(loc['yaw'])
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def _work(self):
        import rclpy
        self._set(state='waiting', message='Waiting for Nav2 to become active...')
        # Same as go_to: don't use waitUntilNav2Active(), it would re-publish a
        # (0, 0) initial pose with AMCL and undo a 2D Pose Estimate.
        try:
            self.nav._waitForNodeToActivate('bt_navigator')
        except Exception as e:  # noqa: BLE001  shutting down
            self._set(state='failed', message=f'Nav2 wait failed: {e}')
            return
        self._set(state='idle', ready=True, message='Ready. Pick a location.')
        active = None   # dict of the location we are driving to
        started = 0.0
        while self._running and rclpy.ok():
            try:
                cmd, arg = self._cmds.get(timeout=0.05)
            except queue.Empty:
                cmd = None
            try:
                if cmd == 'go':
                    if active is not None:
                        self.nav.cancelTask()
                    if self.nav.goToPose(self._make_pose(arg)):
                        active, started = arg, time.monotonic()
                        self._set(state='navigating', target=arg['name'],
                                  distance=None, nav_time=0.0,
                                  message=f"Going to {arg['name']}")
                    else:
                        active = None
                        self._set(state='failed', target=arg['name'],
                                  message='Nav2 rejected the goal')
                elif cmd == 'stop':
                    if active is not None:
                        self.nav.cancelTask()
                    self.cmd_pub.publish(self._Twist())  # zero speed, to be safe
                    if active is None:
                        self._set(state='idle', message='Stopped')
                elif cmd == 'pose':
                    self.nav.setInitialPose(self._make_pose(arg))
                    self._set(message=f"Initial pose set to {arg['name']}")

                if active is not None:
                    active = self._poll(active, started)
                else:
                    rclpy.spin_once(self.nav, timeout_sec=0.0)
            except Exception as e:  # noqa: BLE001  keep the web page alive
                self.nav.error(f'web_control: {e}')
                self._set(state='failed', message=str(e))
                active = None
        if active is not None:
            try:
                self.nav.cancelTask()
            except Exception:  # noqa: BLE001
                pass

    def _poll(self, active, started):
        """Check the running goal. Returns the active location or None when done."""
        from nav2_simple_commander.robot_navigator import TaskResult
        name = active['name']
        if not self.nav.isTaskComplete():
            fb = self.nav.getFeedback()
            dist = getattr(fb, 'distance_remaining', None) if fb else None
            elapsed = time.monotonic() - started
            self._set(distance=dist, nav_time=elapsed)
            if elapsed > self.args.timeout:
                self.nav.warn(f'{name}: took longer than {self.args.timeout:.0f}s, '
                              'cancelling.')
                self.nav.cancelTask()
            return active
        result = self.nav.getResult()
        if result == TaskResult.SUCCEEDED:
            self._set(state='arrived', distance=0.0, message=f'Arrived at {name}')
        elif result == TaskResult.CANCELED:
            self._set(state='cancelled', message=f'Stopped before {name}')
        else:
            self._set(state='failed', message=f'Nav2 could not reach {name}')
        return None


# --------------------------------------------------------------------------
# Web server (standard library only)
# --------------------------------------------------------------------------

def make_handler(backend, html_path):

    class Handler(BaseHTTPRequestHandler):
        server_version = 'ServiceBotWeb/1.0'

        def log_message(self, fmt, *a):  # keep the terminal quiet
            pass

        def _send(self, code, body, ctype='application/json'):
            if isinstance(body, str):
                body = body.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, json.dumps(obj))

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if path in ('/', '/index.html'):
                with open(html_path, 'rb') as f:
                    self._send(200, f.read(), 'text/html; charset=utf-8')
            elif path == '/api/status':
                self._json(200, backend.status())
            elif path == '/api/map':
                m = backend.map_json()
                if m is None:
                    self._json(404, {'error': 'no map received yet'})
                else:
                    self._send(200, m)
            else:
                self._json(404, {'error': 'not found'})

        def do_POST(self):
            path = self.path.split('?', 1)[0]
            try:
                n = int(self.headers.get('Content-Length') or 0)
                body = json.loads(self.rfile.read(n) or b'{}') if n else {}
            except ValueError:
                return self._json(400, {'ok': False, 'message': 'bad JSON'})
            name = str(body.get('name', ''))
            if path == '/api/go':
                ok, msg = backend.go(name)
            elif path == '/api/stop':
                ok, msg = backend.stop()
            elif path == '/api/set_pose':
                ok, msg = backend.set_pose(name)
            else:
                return self._json(404, {'ok': False, 'message': 'not found'})
            self._json(200 if ok else 400, {'ok': ok, 'message': msg})

    return Handler


def local_ips():
    """Best guess at this computer's LAN addresses, to print a clickable URL."""
    import socket
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.255.255.255', 1))  # no packet is sent
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith('127.')) or ['localhost']


def serve(backend, args):
    server = ThreadingHTTPServer((args.host, args.port),
                                 make_handler(backend, page_path()))
    server.daemon_threads = True
    print('Service bot web control is running. Open on your phone/laptop:')
    for ip in local_ips():
        print(f'   http://{ip}:{args.port}')
    print('Ctrl+C here stops the web page (and cancels any running goal).')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    import rclpy
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    backend = RosBackend(args)
    try:
        serve(backend, args)
    finally:
        backend.shutdown()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
