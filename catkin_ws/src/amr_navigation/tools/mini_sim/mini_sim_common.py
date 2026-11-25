"""Shared helpers for the XStack Mini sim test harness (tools/mini_sim/*.py). Python 3, rospy (container)."""
import csv
import math
import os
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, "..", ".."))
RESULTS = os.path.join(HERE, "results")
CONFIG = os.path.join(PKG, "config")


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def load_yaml(name):
    import yaml
    with open(os.path.join(CONFIG, name)) as f:
        return yaml.safe_load(f)


def result_line(test, **fields):
    """One machine-readable line: RESULT test=<name> k=v ... (floats with 4 decimals)."""
    parts = ["RESULT", "test=%s" % test]
    for k, v in fields.items():
        parts.append("%s=%s" % (k, ("%.4f" % v) if isinstance(v, float) else v))
    line = " ".join(parts)
    print(line, flush=True)
    return line


def append_csv(name, row):
    """Append a dict row to results/<name>.csv (header written once)."""
    os.makedirs(RESULTS, exist_ok=True)
    path = os.path.join(RESULTS, name)
    if os.path.exists(path):
        with open(path, newline="") as f:
            header = next(csv.reader(f), None)
        if header != list(row):   # columns changed (newer harness): keep the old file aside
            k = 1
            while os.path.exists("%s.old%d" % (path, k)):
                k += 1
            os.rename(path, "%s.old%d" % (path, k))
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow({k: ("%.5f" % v) if isinstance(v, float) else v for k, v in row.items()})
    return path


class PoseTracker:
    """Latest (x, y, yaw, stamp) from a nav_msgs/Odometry topic (e.g. /odom, /ground_truth/odom)."""

    def __init__(self, topic):
        import rospy
        from nav_msgs.msg import Odometry
        self.topic = topic
        self.lock = threading.Lock()
        self.pose = None
        self.count = 0
        self.sub = rospy.Subscriber(topic, Odometry, self._cb, queue_size=1)

    def _cb(self, msg):
        p = msg.pose.pose.position
        with self.lock:
            self.pose = (p.x, p.y, quat_yaw(msg.pose.pose.orientation), msg.header.stamp.to_sec())
            self.count += 1

    def get(self):
        with self.lock:
            return self.pose

    def wait(self, timeout, min_count=1):
        """Wait (wall clock) until min_count new messages arrived; returns the pose or None."""
        import rospy
        with self.lock:
            start = self.count
        t_end = time.monotonic() + timeout
        while not rospy.is_shutdown() and time.monotonic() < t_end:
            with self.lock:
                if self.count - start >= min_count and self.pose is not None:
                    return self.pose
            time.sleep(0.02)
        return None


class JsonTopic:
    """Latest std_msgs/String of a ground-truth JSON topic, parsed with parse(text) (see gt_json.py)."""

    def __init__(self, topic, parse):
        import rospy
        from std_msgs.msg import String
        self.topic, self.parse = topic, parse
        self.lock = threading.Lock()
        self.value, self.count = None, 0
        self.sub = rospy.Subscriber(topic, String, self._cb, queue_size=1)

    def _cb(self, msg):
        try:
            v = self.parse(msg.data)
        except (ValueError, KeyError, TypeError, IndexError):
            return
        with self.lock:
            self.value = v
            self.count += 1

    def fresh(self, timeout):
        """Wait (wall clock) for a message newer than now; returns its parsed value, or the last one / None."""
        with self.lock:
            start = self.count
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            with self.lock:
                if self.count > start:
                    return self.value
            time.sleep(0.02)
        with self.lock:
            return self.value


def pose_error(a, b):
    """(position error m, yaw error rad) between (x, y, yaw, ...) tuples."""
    return math.hypot(a[0] - b[0], a[1] - b[1]), norm_angle(a[2] - b[2])


def stop_robot(pub, n=10):
    from geometry_msgs.msg import Twist
    for _ in range(n):
        pub.publish(Twist())
        time.sleep(0.02)
