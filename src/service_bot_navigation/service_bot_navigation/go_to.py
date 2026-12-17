"""Send the robot to one named location, or a sequence of them, with Nav2.

Usage (Nav2 must already be running on the real map):

  ros2 run service_bot_navigation go_to office
  ros2 run service_bot_navigation go_to office library gate --wait 5
  ros2 run service_bot_navigation go_to library gate --loop
  ros2 run service_bot_navigation go_to office library --through
  ros2 run service_bot_navigation go_to office --initial-pose home
  ros2 run service_bot_navigation go_to --list

Ctrl+C cancels the current goal and stops the robot.
"""

import argparse
import math
import sys
import time

from service_bot_navigation import locations


def parse_args(argv):
    p = argparse.ArgumentParser(
        prog='go_to',
        description='Send the robot to named locations with Nav2.')
    p.add_argument('names', nargs='*', help='one or more location names, in order')
    p.add_argument('--file', default=None,
                   help=f'YAML file (default: ${locations.ENV_VAR} or '
                        f'{locations.DEFAULT_FILE})')
    p.add_argument('--wait', type=float, default=0.0,
                   help='seconds to pause at each stop (default 0)')
    p.add_argument('--loop', action='store_true',
                   help='repeat the sequence until Ctrl+C')
    p.add_argument('--through', action='store_true',
                   help='drive through all points without stopping '
                        '(NavigateThroughPoses); only the last heading counts')
    p.add_argument('--timeout', type=float, default=300.0,
                   help='give up on one leg after this many seconds (default 300)')
    p.add_argument('--keep-going', action='store_true',
                   help='if one location fails, skip it and continue')
    p.add_argument('--initial-pose', metavar='NAME',
                   help='tell AMCL the robot is standing at this saved location '
                        'before starting (instead of 2D Pose Estimate in RViz)')
    p.add_argument('--localizer', choices=['amcl', 'slam'], default='amcl',
                   help='amcl (default, saved map) or slam (slam_toolbox running)')
    p.add_argument('--list', action='store_true', help='list saved locations')
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    return p.parse_args(argv)


def make_pose(nav, x, y, yaw):
    from geometry_msgs.msg import PoseStamped
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    qx, qy, qz, qw = locations.yaw_to_quaternion(yaw)
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def wait_for_nav2(nav, args, initial):
    import rclpy
    # Note: BasicNavigator.waitUntilNav2Active() with AMCL re-publishes an
    # initial pose at (0, 0) until it hears /amcl_pose, which would undo a
    # 2D Pose Estimate set in RViz. So wait for the nodes ourselves.
    nav._waitForNodeToActivate('bt_navigator')
    if args.localizer != 'amcl':
        return
    nav._waitForNodeToActivate('amcl')
    if initial is not None:
        nav.setInitialPose(initial)
    last_hint = 0.0
    while rclpy.ok() and not nav.initial_pose_received:
        if initial is not None:
            nav.setInitialPose(initial)
        elif time.monotonic() - last_hint > 5.0:
            nav.warn('Waiting for AMCL pose. Set "2D Pose Estimate" in RViz '
                     '(or pass --initial-pose <name>).')
            last_hint = time.monotonic()
        rclpy.spin_once(nav, timeout_sec=1.0)
    nav.info('Localized, Nav2 is ready.')


def run_task(nav, label, timeout):
    """Block until the current Nav2 task ends. Returns True on success."""
    from nav2_simple_commander.robot_navigator import TaskResult
    from rclpy.duration import Duration

    last_print = 0.0
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb is None:
            continue
        if time.monotonic() - last_print > 2.0:
            dist = getattr(fb, 'distance_remaining', None)
            if dist is not None:
                nav.info(f'{label}: {dist:.2f} m to go')
            last_print = time.monotonic()
        if Duration.from_msg(fb.navigation_time) > Duration(seconds=timeout):
            nav.warn(f'{label}: took longer than {timeout:.0f}s, cancelling.')
            nav.cancelTask()

    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        nav.info(f'Arrived at {label}.')
        return True
    if result == TaskResult.CANCELED:
        nav.warn(f'{label}: cancelled.')
    else:
        nav.error(f'{label}: Nav2 could not get there (FAILED).')
    return False


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    path = args.file or locations.default_path()
    data = locations.load(path)

    if args.list or not args.names:
        from service_bot_navigation.save_location import print_list
        print_list(path)
        if not args.names and not args.list:
            print('\nUsage: ros2 run service_bot_navigation go_to <name> [<name> ...]')
        return 0

    # Check every name before moving anything.
    try:
        targets = [(n, locations.get(data, n)) for n in args.names]
        start = locations.get(data, args.initial_pose) if args.initial_pose else None
    except KeyError as e:
        print(e.args[0])
        return 1

    import rclpy
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    from nav2_simple_commander.robot_navigator import BasicNavigator
    nav = BasicNavigator(node_name='go_to_location')

    ok = True
    try:
        initial = make_pose(nav, *start) if start else None
        wait_for_nav2(nav, args, initial)

        while True:
            if args.through:
                poses = [make_pose(nav, *xyz) for _, xyz in targets]
                label = ' -> '.join(args.names)
                nav.info(f'Going through {label}')
                ok = nav.goThroughPoses(poses) and run_task(nav, label, args.timeout)
                if ok and args.wait > 0:
                    time.sleep(args.wait)
            else:
                for i, (name, (x, y, yaw)) in enumerate(targets, 1):
                    nav.info(f'[{i}/{len(targets)}] Going to {name} '
                             f'(x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.0f} deg)')
                    leg_ok = (nav.goToPose(make_pose(nav, x, y, yaw))
                              and run_task(nav, name, args.timeout))
                    if not leg_ok:
                        ok = False
                        if not args.keep_going:
                            break
                    elif args.wait > 0 and (i < len(targets) or args.loop):
                        nav.info(f'Waiting {args.wait:.0f}s at {name}')
                        time.sleep(args.wait)
            if not args.loop or (not ok and not args.keep_going):
                break
            nav.info('Sequence done, starting again (--loop). Ctrl+C to stop.')
    except KeyboardInterrupt:
        nav.warn('Ctrl+C: cancelling goal.')
        try:
            nav.cancelTask()
        except Exception:  # noqa: BLE001  context may already be shut down
            pass
        ok = False
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()

    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
