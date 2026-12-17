"""Save a named location to the locations YAML file.

Usage (run while Nav2/AMCL or slam_toolbox is running):

  # Save where the robot is right now (map -> base_footprint TF):
  ros2 run service_bot_navigation save_location office

  # Save a spot you click in RViz with the "Publish Point" tool:
  ros2 run service_bot_navigation save_location library --click --yaw 90

  # Save a pixel of the map image (column, row from the top-left), no ROS needed:
  ros2 run service_bot_navigation save_location lift --pixel 433 1199 \
      --map-yaml ~/service_bot/maps/real_map2.yaml --yaw 0

  # Show or delete saved locations:
  ros2 run service_bot_navigation save_location --list
  ros2 run service_bot_navigation save_location --remove gate
"""

import argparse
import math
import sys

from service_bot_navigation import locations


def parse_args(argv):
    p = argparse.ArgumentParser(
        prog='save_location',
        description='Save a named location (map frame) to a YAML file.')
    p.add_argument('name', nargs='?', help='location name, e.g. office')
    p.add_argument('--file', default=None,
                   help=f'YAML file (default: ${locations.ENV_VAR} or '
                        f'{locations.DEFAULT_FILE})')
    p.add_argument('--click', action='store_true',
                   help='wait for a point clicked in RViz (Publish Point tool, '
                        '/clicked_point) instead of using the robot pose')
    p.add_argument('--pixel', nargs=2, type=float, metavar=('COL', 'ROW'),
                   help='save a pixel of the map image instead (needs --map-yaml)')
    p.add_argument('--map-yaml', default=None,
                   help='map_server YAML of the map, used with --pixel')
    p.add_argument('--yaw', type=float, default=None,
                   help='heading in DEGREES to store (default: robot heading, '
                        'or 0 with --click)')
    p.add_argument('--map-name', default=None,
                   help='map name to note in the file, e.g. real_map2')
    p.add_argument('--map-frame', default='map')
    p.add_argument('--base-frame', default='base_footprint')
    p.add_argument('--timeout', type=float, default=10.0,
                   help='seconds to wait for TF (ignored with --click)')
    p.add_argument('--list', action='store_true', help='list saved locations')
    p.add_argument('--remove', metavar='NAME', help='delete a saved location')
    # ros2 run may append --ros-args ...; drop those before parsing.
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    return p.parse_args(argv)


def print_list(path):
    data = locations.load(path)
    locs = data['locations']
    print(f'{path}' + (f"  (map: {data['map']})" if data.get('map') else ''))
    if not locs:
        print('  (no locations saved yet)')
    for name, v in locs.items():
        print(f"  {name:<15} x={v['x']:8.3f}  y={v['y']:8.3f}  "
              f"yaw={math.degrees(v.get('yaw', 0.0)):7.1f} deg")


def pose_from_tf(node, map_frame, base_frame, timeout):
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    buf = Buffer()
    TransformListener(buf, node)
    end = node.get_clock().now() + Duration(seconds=timeout)
    while rclpy.ok() and node.get_clock().now() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if buf.can_transform(map_frame, base_frame, Time()):
            t = buf.lookup_transform(map_frame, base_frame, Time()).transform
            q = t.rotation
            yaw = locations.quaternion_to_yaw(q.x, q.y, q.z, q.w)
            return t.translation.x, t.translation.y, yaw
    raise RuntimeError(
        f'No TF {map_frame} -> {base_frame} after {timeout:.0f}s. Is Nav2 (AMCL) '
        f'or slam_toolbox running, and did you set the 2D Pose Estimate in RViz?')


def point_from_click(node):
    import rclpy
    from geometry_msgs.msg import PointStamped

    got = {}

    def cb(msg):
        got['p'] = msg

    node.create_subscription(PointStamped, '/clicked_point', cb, 10)
    print('In RViz pick the "Publish Point" tool (top toolbar) and click the '
          'spot on the map...')
    while rclpy.ok() and 'p' not in got:
        rclpy.spin_once(node, timeout_sec=0.1)
    msg = got['p']
    if msg.header.frame_id and msg.header.frame_id != 'map':
        node.get_logger().warn(
            f"Clicked point is in frame '{msg.header.frame_id}', not 'map'. "
            f"Set RViz Fixed Frame to 'map'.")
    return msg.point.x, msg.point.y


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    path = args.file or locations.default_path()

    if args.list:
        print_list(path)
        return 0
    if args.remove:
        if locations.remove_location(path, args.remove):
            print(f"Removed '{args.remove}' from {path}")
            return 0
        print(f"No location called '{args.remove}' in {path}")
        return 1
    if not args.name:
        print('Give a name, e.g.: ros2 run service_bot_navigation '
              'save_location office   (or --list)')
        return 1

    if args.pixel:
        if not args.map_yaml:
            print('--pixel needs --map-yaml <your map .yaml>')
            return 1
        x, y = locations.pixel_to_map(args.map_yaml, *args.pixel)
        yaw = math.radians(args.yaw) if args.yaw is not None else 0.0
        return store(path, args, x, y, yaw)

    import rclpy
    rclpy.init()
    node = rclpy.create_node('save_location')
    try:
        if args.click:
            x, y = point_from_click(node)
            yaw = math.radians(args.yaw) if args.yaw is not None else 0.0
        else:
            x, y, yaw = pose_from_tf(node, args.map_frame, args.base_frame,
                                     args.timeout)
            if args.yaw is not None:
                yaw = math.radians(args.yaw)
    except (RuntimeError, KeyboardInterrupt) as e:
        print(f'Not saved: {e}' if str(e) else 'Cancelled, nothing saved.')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    return store(path, args, x, y, yaw)


def store(path, args, x, y, yaw):
    replaced = locations.set_location(path, args.name, x, y, yaw, args.map_name)
    verb = 'Updated' if replaced else 'Saved'
    print(f"{verb} '{args.name}': x={x:.3f} y={y:.3f} "
          f"yaw={math.degrees(yaw):.1f} deg  ->  {path}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
