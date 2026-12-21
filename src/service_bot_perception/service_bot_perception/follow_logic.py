"""Pure-Python logic for person following (no ROS imports, easy to test).

Conventions (ROS REP-103): x forward, angles positive to the LEFT, so a
positive angular.z turns the robot left.
"""
import math
from dataclasses import dataclass


@dataclass
class Box:
    """A detected person in pixel coordinates."""

    x1: float
    y1: float
    x2: float
    y2: float
    score: float = 1.0
    track_id: int = -1  # -1 when the detector gives no tracking id

    @property
    def cx(self):
        return 0.5 * (self.x1 + self.x2)

    @property
    def cy(self):
        return 0.5 * (self.y1 + self.y2)

    @property
    def w(self):
        return self.x2 - self.x1

    @property
    def h(self):
        return self.y2 - self.y1

    @property
    def area(self):
        return max(0.0, self.w) * max(0.0, self.h)


def iou(a, b):
    ix = max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1))
    iy = max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
    inter = ix * iy
    union = a.area + b.area - inter
    return inter / union if union > 0 else 0.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class TargetTracker:
    """Locks on to one person and keeps following that same person.

    The first person picked is the biggest box (the closest one). After that
    the tracker sticks to the same tracking id (YOLO) or, when there are no
    ids (HOG), to the box that overlaps the last one the most. If the target
    is missing for longer than ``lost_timeout`` seconds the lock is released
    and the next biggest person is picked.
    """

    def __init__(self, lost_timeout=2.0, min_iou=0.2):
        self.lost_timeout = lost_timeout
        self.min_iou = min_iou
        self.target = None
        self.last_seen = None

    def reset(self):
        self.target = None
        self.last_seen = None

    def update(self, boxes, now):
        """Return the target Box in this frame, or None."""
        match = None
        if self.target is not None and boxes:
            if self.target.track_id >= 0:
                same = [b for b in boxes if b.track_id == self.target.track_id]
                if same:
                    match = same[0]
            if match is None:
                best = max(boxes, key=lambda b: iou(b, self.target))
                if iou(best, self.target) >= self.min_iou:
                    match = best

        if match is None:
            lost = (self.last_seen is None
                    or now - self.last_seen > self.lost_timeout)
            if lost and boxes:
                match = max(boxes, key=lambda b: b.area)
            elif lost:
                self.reset()

        if match is not None:
            self.target = match
            self.last_seen = now
        return match


def bearing_from_box(box, image_width, hfov):
    """Horizontal angle (rad) from the camera axis to the box centre.

    Positive = person is to the left of the robot.
    """
    x_norm = (box.cx / image_width - 0.5) * 2.0  # -1 (left edge) .. 1 (right edge)
    return -math.atan(x_norm * math.tan(hfov / 2.0))


def distance_from_box(box, image_width, image_height, hfov, person_height):
    """Rough distance (m) from the box height with a pinhole camera model.

    Returns None when the box touches both the top and bottom of the image:
    then the person is cut off and the box height says nothing useful
    (they are very close).
    """
    if box.h <= 1:
        return None
    margin = 0.02 * image_height
    if box.y1 <= margin and box.y2 >= image_height - margin:
        return None
    focal_px = (image_width / 2.0) / math.tan(hfov / 2.0)
    return person_height * focal_px / box.h


def scan_range_at(ranges, angle_min, angle_increment, bearing, half_window,
                  range_min=0.05, range_max=12.0, rank=None):
    """Closest valid lidar range within +-half_window rad of ``bearing``.

    By default uses the 20th percentile instead of the minimum so one stray
    point does not count. With ``rank`` = k it returns the (k+1)-th closest
    point instead (used for the safety stop, so even a thin table leg counts).
    Returns None if there are no valid points.
    """
    if not ranges or angle_increment == 0:
        return None
    n = len(ranges)
    vals = []
    steps = int(math.ceil(half_window / abs(angle_increment)))
    centre = (bearing - angle_min) / angle_increment
    for k in range(int(round(centre)) - steps, int(round(centre)) + steps + 1):
        r = ranges[k % n]
        if math.isfinite(r) and range_min <= r <= range_max:
            vals.append(r)
    if not vals:
        return None
    vals.sort()
    if rank is not None:
        return vals[min(rank, len(vals) - 1)]
    return vals[int(0.2 * (len(vals) - 1))]


@dataclass
class FollowParams:
    follow_distance: float = 1.0   # m, keep this gap to the person
    distance_deadband: float = 0.15
    angle_deadband: float = 0.05   # rad
    k_linear: float = 0.6
    k_angular: float = 1.5
    max_linear: float = 0.22       # m/s, same as Nav2 on this robot
    max_reverse: float = 0.0       # m/s, >0 lets it back away if you come close
    max_angular: float = 0.6       # rad/s
    hfov: float = math.radians(65.0)


def follow_command(bearing, distance, p, moving=False):
    """(linear, angular) velocity to keep the person centred at follow_distance.

    ``distance`` may be None (unknown): then the robot only turns.
    ``moving``: the robot is already driving. It then keeps going until it is
    much closer to follow_distance (hysteresis), instead of stopping and
    starting again around the edge of the deadband.
    """
    ang = 0.0
    if abs(bearing) > p.angle_deadband:
        ang = clamp(p.k_angular * bearing, -p.max_angular, p.max_angular)

    lin = 0.0
    if distance is not None:
        err = distance - p.follow_distance
        deadband = p.distance_deadband * (0.3 if moving else 1.0)
        if abs(err) > deadband:
            lin = clamp(p.k_linear * err, -p.max_reverse, p.max_linear)
        # Person far off to the side (> 15 deg): drive slower so we turn first.
        free = math.radians(15.0)
        turn_factor = clamp(1.0 - (abs(bearing) - free) / (p.hfov / 2.0 - free), 0.0, 1.0)
        lin *= turn_factor
    return lin, ang


def ramp(current, target, max_step):
    """Limit how fast a velocity can change per control step."""
    return current + clamp(target - current, -max_step, max_step)


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))
