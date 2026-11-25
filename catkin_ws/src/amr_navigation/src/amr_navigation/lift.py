"""
Pallet Stacker Vertical Mast Elevation Library.
Provides smooth velocity-ramped mast elevation control.
"""
import math
import rospy
from std_msgs.msg import Float32

LIFT_STATE_TOL = 0.003  # m: /lift_state this close to the target counts as arrived


def lift_state_reached(state, target, tol=LIFT_STATE_TOL):
    """True when the measured lift height (m, None = nothing received yet) is within tol of target."""
    return state is not None and abs(float(state) - float(target)) <= tol


def wait_for_lift_state(get_state, target, tol, timeout, now, sleep, period=0.05, is_shutdown=lambda: False):
    """
    Poll get_state() until lift_state_reached() or timeout (s). Pure: clock and sleep are passed in.
    :return: True if reached, False on timeout or shutdown.
    """
    deadline = now() + timeout
    while not is_shutdown():
        if lift_state_reached(get_state(), target, tol):
            return True
        if now() >= deadline:
            return False
        sleep(period)
    return False


class LiftController:
    """
    Controller for commanding AMR pallet stacker lift height with smooth velocity ramping.
    """

    def __init__(self, topic="/lift_cmd", default_speed=0.08, initial_height=0.0):
        """
        :param topic: ROS topic name (default: /lift_cmd).
        :param default_speed: Vertical lift speed in meters per second (default: 0.08 m/s = 8 cm/s).
        :param initial_height: Assumed starting mast elevation in meters (default: 0.0m).
        """
        self.topic = topic
        self.default_speed = float(rospy.get_param("~lift_speed", default_speed))
        self.current_height = float(initial_height)
        self.pub = rospy.Publisher(topic, Float32, queue_size=10, latch=True)
        # Optional closed loop on the measured height (real lead-screw lift / mini sim publish /lift_state).
        self.wait_for_state = bool(rospy.get_param("~wait_for_state", False))
        self.state_timeout = float(rospy.get_param("~lift_state_timeout", 15.0))
        self.state_tol = float(rospy.get_param("~lift_state_tol", LIFT_STATE_TOL))
        self.measured_height = None
        if self.wait_for_state:
            rospy.Subscriber(rospy.get_param("~lift_state_topic", "/lift_state"), Float32, self._on_state, queue_size=1)

    def _on_state(self, msg):
        self.measured_height = float(msg.data)

    def set_height(self, target_height_m, speed=None, settling_time=0.3, wait_sec=None):
        """
        Smoothly ramps the mast elevation to target_height_m at the specified speed (m/s).

        :param target_height_m: Desired elevation in meters (e.g. 0.35m).
        :param speed: Speed in m/s (e.g. 0.05 to 0.08 m/s). If None, uses default_speed.
        :param settling_time: Duration to pause after reaching target for physical settling (seconds).
        :param wait_sec: Alias for settling_time.
        :return: True if target was reached, False if aborted (or, with ~wait_for_state, /lift_state did not
                 reach the target within ~lift_state_timeout).
        """
        if wait_sec is not None:
            settling_time = float(wait_sec)

        target = float(target_height_m)
        v = float(speed) if speed is not None else self.default_speed

        if v <= 0:
            # Fallback to direct step if non-positive speed is given
            self.current_height = target
            self.pub.publish(Float32(data=target))
            return self._wait_state(target) if self.wait_for_state else True

        rate_hz = 30  # 30 Hz control loop for fluid motion
        rate = rospy.Rate(rate_hz)
        dt = 1.0 / rate_hz

        total_distance = abs(target - self.current_height)
        estimated_duration = total_distance / v if v > 0 else 0.0
        direction = 1.0 if target > self.current_height else -1.0

        rospy.loginfo(
            "[LiftController] Moving lift: %.3fm -> %.3fm (Dist: %.3fm | Speed: %.2fm/s | Duration: ~%.1fs)",
            self.current_height, target, total_distance, v, estimated_duration
        )

        last_time = rospy.Time.now().to_sec()

        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec()
            # Handle simulation time properly
            actual_dt = now - last_time if (last_time > 0 and (now - last_time) > 0) else dt
            last_time = now

            step = v * actual_dt
            diff = abs(target - self.current_height)

            if diff <= step:
                self.current_height = target
                self.pub.publish(Float32(data=self.current_height))
                break

            self.current_height += direction * step
            self.pub.publish(Float32(data=self.current_height))
            rate.sleep()

        rospy.loginfo("[LiftController] Target elevation %.3fm reached.", self.current_height)

        if self.wait_for_state and not self._wait_state(target):
            return False

        if settling_time > 0 and not rospy.is_shutdown():
            rospy.sleep(settling_time)

        return True

    def _wait_state(self, target):
        ok = wait_for_lift_state(lambda: self.measured_height, target, self.state_tol, self.state_timeout,
                                 now=lambda: rospy.Time.now().to_sec(), sleep=rospy.sleep,
                                 is_shutdown=rospy.is_shutdown)
        if not ok:
            rospy.logwarn("[LiftController] /lift_state %s did not reach %.3fm (+-%.3f) within %.1fs.",
                          "never received" if self.measured_height is None else "%.3fm" % self.measured_height,
                          target, self.state_tol, self.state_timeout)
        return ok

    def raise_lift(self, height_m=0.35, speed=None, settling_time=0.3):
        """Convenience method to elevate pallet."""
        return self.set_height(height_m, speed=speed, settling_time=settling_time)

    def lower_lift(self, height_m=0.0, speed=None, settling_time=0.3):
        """Convenience method to lower pallet."""
        return self.set_height(height_m, speed=speed, settling_time=settling_time)
