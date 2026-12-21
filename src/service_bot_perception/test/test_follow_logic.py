import math

from service_bot_perception.follow_logic import (
    Box, FollowParams, TargetTracker, bearing_from_box, distance_from_box,
    follow_command, ramp, scan_range_at)

W, H = 640, 480
HFOV = math.radians(65)


def test_bearing_left_is_positive():
    assert bearing_from_box(Box(0, 0, 100, 200), W, HFOV) > 0
    assert bearing_from_box(Box(540, 0, 640, 200), W, HFOV) < 0
    assert abs(bearing_from_box(Box(270, 0, 370, 200), W, HFOV)) < 1e-9


def test_bearing_at_edge_is_half_fov():
    b = Box(-1, 0, 1, 10)  # centre at x=0, the left edge
    assert math.isclose(bearing_from_box(b, W, HFOV), HFOV / 2)


def test_distance_from_box():
    near = distance_from_box(Box(300, 100, 340, 400), W, H, HFOV, 1.7)
    far = distance_from_box(Box(300, 200, 340, 300), W, H, HFOV, 1.7)
    assert near < far
    # cut off at top and bottom -> unknown
    assert distance_from_box(Box(300, 0, 340, 480), W, H, HFOV, 1.7) is None


def test_follow_command():
    p = FollowParams(hfov=HFOV)
    lin, ang = follow_command(0.0, 3.0, p)
    assert lin == p.max_linear and ang == 0.0
    lin, ang = follow_command(0.0, p.follow_distance, p)
    assert lin == 0.0
    lin, ang = follow_command(0.0, 0.3, p)       # too close, no reverse by default
    assert lin == 0.0
    lin, ang = follow_command(0.3, 2.0, p)       # person on the left
    assert ang > 0 and 0 < lin < p.max_linear
    lin, ang = follow_command(-0.3, None, p)     # unknown distance: only turn
    assert lin == 0.0 and ang < 0


def test_scan_range_at_wraps_and_ignores_invalid():
    n = 360
    inc = 2 * math.pi / n
    ranges = [5.0] * n
    ranges[0] = 1.2
    ranges[1] = 1.3
    ranges[359] = float('inf')
    ranges[358] = 1.25
    r = scan_range_at(ranges, 0.0, inc, 0.0, math.radians(3))
    assert r in (1.2, 1.25)
    # angle_min = -pi (rplidar style): bearing 0 sits in the middle
    r2 = scan_range_at(ranges, -math.pi, inc, 0.0, math.radians(3))
    assert r2 == 5.0
    assert scan_range_at([float('nan')] * n, 0.0, inc, 0.0, 0.1) is None


def test_tracker_keeps_same_person():
    t = TargetTracker(lost_timeout=1.0)
    a = Box(100, 100, 200, 400, track_id=1)   # biggest -> picked first
    b = Box(400, 200, 450, 300, track_id=2)
    assert t.update([a, b], 0.0) is a
    # person 2 walks closer and is now bigger, we still follow person 1
    a2 = Box(110, 100, 210, 400, track_id=1)
    b2 = Box(350, 0, 600, 480, track_id=2)
    assert t.update([b2, a2], 0.1) is a2
    # person 1 hidden for a moment: no target, no switching
    assert t.update([b2], 0.5) is None
    # still gone after the timeout -> switch to person 2
    assert t.update([b2], 1.7) is b2


def test_tracker_without_ids_uses_overlap():
    t = TargetTracker()
    a = Box(100, 100, 200, 400)
    t.update([a], 0.0)
    moved = Box(110, 100, 210, 400)
    other = Box(400, 50, 600, 480)
    assert t.update([other, moved], 0.1) is moved


def test_ramp():
    assert ramp(0.0, 1.0, 0.1) == 0.1
    assert ramp(0.5, 0.0, 0.1) == 0.4


def test_scan_rank_sees_thin_obstacle():
    n = 360
    inc = 2 * math.pi / n
    ranges = [5.0] * n
    ranges[0] = ranges[1] = ranges[2] = 0.3   # thin leg, 3 of 51 points
    assert scan_range_at(ranges, 0.0, inc, 0.0, math.radians(25)) == 5.0
    assert scan_range_at(ranges, 0.0, inc, 0.0, math.radians(25), rank=2) == 0.3
    ranges[1] = ranges[2] = 5.0               # single stray point is ignored
    assert scan_range_at(ranges, 0.0, inc, 0.0, math.radians(25), rank=2) == 5.0


def test_person_track_velocity_and_predict():
    from service_bot_perception.follow_logic import PersonTrack
    tr = PersonTrack(window=1.0)
    for i in range(11):
        t = i * 0.1
        tr.add(t, 1.0 + 0.5 * t, 2.0)        # walking +x at 0.5 m/s
    vx, vy = tr.velocity()
    assert abs(vx - 0.5) < 1e-6 and abs(vy) < 1e-6
    x, y = tr.predict(3.0, max_dist=5.0)     # 2 s after last fix
    assert abs(x - 2.5) < 1e-6 and abs(y - 2.0) < 1e-6
    x, y = tr.predict(10.0, max_dist=1.0)    # capped
    assert abs(x - 2.5) < 1e-6


def test_approach_pose():
    from service_bot_perception.follow_logic import approach_pose
    x, y, yaw = approach_pose(0, 0, 3, 0, 1.0)
    assert (round(x, 6), y, yaw) == (2.0, 0.0, 0.0)
    x, y, yaw = approach_pose(0, 0, 0, 0.5, 1.0)   # already close: stay, face person
    assert (x, y) == (0, 0) and abs(yaw - math.pi / 2) < 1e-9


def test_tracker_choose_on_reacquire():
    t = TargetTracker(lost_timeout=0.5)
    a = Box(100, 100, 200, 400, track_id=1)
    t.update([a], 0.0)
    big = Box(250, 0, 480, 480, track_id=5)
    small = Box(500, 200, 540, 300, track_id=6)
    # after losing, pick by the chooser (e.g. near the predicted spot), not size
    assert t.update([big, small], 1.0, choose=lambda bs: small) is small
    t.reset()
    assert t.update([big], 2.0, choose=lambda bs: None) is None
