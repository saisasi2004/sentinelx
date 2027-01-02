# SPDX-License-Identifier: Apache-2.0
"""Odometry from two sensors: the wheels say how far the robot drove, the gyro says how much it turned.

Wheels measure distance well, but a slipping wheel reports a turn that never happened, and a robot that is pushed turns
without its wheels noticing. The gyro sees both. Where the two disagree, the position is worth checking.
"""
import math
import os
from collections import deque

from .control import wrap

STALE = .15      # seconds without a gyro sample before the wheels take over the turning
REST = .5        # seconds without wheel motion before the gyro offset is learned
LEARN = 20.      # seconds of rest that the learned offset is averaged over
SURE = 4.        # the offset is used once it is this many times larger than its own uncertainty
MAX_BIAS = .02   # rad/s. Anything above this at rest is a real turn, for example a push
MEMORY = 1.      # seconds over which a difference between the sensors counts
SLIP = .08       # rad of recent difference that counts as a disagreement
CLEAR = .03      # rad below which a disagreement is over


class Fusion:
    """The ROS-independent part. Feed it both sensors with their own time stamps, in any order of arrival."""

    def __init__(self, use_gyro=True):
        self.use_gyro = use_gyro
        self.pose = None          # x, y, heading
        self.bias = 0.            # gyro offset in use, rad/s
        self.samples = 0          # samples taken at rest, their average and their variance
        self.average = self.variance = 0.
        self.wheel_rate = 0.      # turn rate of the wheels, rad/s
        self.difference = 0.      # recent turn that only one of the sensors saw, rad
        self.wheel_offset = 0.    # heading that the wheels alone would show, minus the fused one, rad
        self.disagreements = 0
        self.disagreeing = False
        self.turns = deque(maxlen=60)  # gyro history: time, total angle, rate
        self.wheel = None         # last wheel sample: time, x, y, heading
        self.mark = None          # total gyro angle that is already part of the pose
        self.resting_at = None    # wheel pose since which the wheels have not moved
        self.resting_since = None

    def gyro(self, t, rate):
        """One gyro sample in rad/s."""
        if not self.use_gyro or not math.isfinite(rate):
            return
        last = self.turns[-1] if self.turns else None
        if last and t <= last[0]:
            return
        if last and t - last[0] <= STALE:
            self.learn(t, rate, t - last[0])
            rate -= self.bias
            angle = last[1] + (last[2] + rate) / 2 * (t - last[0])
        else:
            # The first sample, or the first after a gap that the wheels have covered.
            self.turns.clear()
            self.mark = None
            rate -= self.bias
            angle = 0.
        self.turns.append((t, angle, rate))

    def learn(self, t, rate, dt):
        """A gyro reads slightly more or less than zero at rest. Learn that offset while the wheels stand still.

        A goal ends with a creep that looks like rest. The wheels do see it, so only the part beyond them is an offset.
        """
        extra = rate - self.wheel_rate
        if self.resting_since is None or t - self.resting_since < REST or abs(extra) > MAX_BIAS:
            return
        # A plain average at first, so that a large offset is found quickly, and a slow one later against the noise.
        self.samples += 1
        share = max(1 / self.samples, dt / LEARN)
        off = extra - self.average
        self.average += off * share
        self.variance += (off * off - self.variance) * share
        # A few samples average to some noise. Added up over minutes of driving, that does more harm than no correction.
        uncertainty = math.sqrt(self.variance * share)
        self.bias = self.average if self.samples > 10 and abs(self.average) > SURE * uncertainty else 0.

    def turned(self, t):
        """Total angle the gyro has seen up to time t, or None without fresh samples."""
        if not self.turns:
            return None
        time, angle, rate = self.turns[-1]
        if t >= time:
            return angle + rate * (t - time) if t - time <= STALE else None
        after = self.turns[-1]
        for before in reversed(self.turns):
            if before[0] <= t:
                share = (t - before[0]) / (after[0] - before[0])
                return before[1] + share * (after[1] - before[1])
            after = before
        return None

    def wheels(self, t, x, y, heading):
        """One wheel odometry pose. Returns the fused pose."""
        if self.wheel is None:
            self.pose = (x, y, heading)
            self.mark = self.turned(t)
            self.wheel = (t, x, y, heading)
            return self.pose
        before, px, py, old = self.wheel
        dt = t - before
        if dt <= 0:
            return self.pose
        wheel_turn = wrap(heading - old)
        # Signed distance along the robot, so driving backwards counts as negative.
        middle = old + wheel_turn / 2
        distance = (x - px) * math.cos(middle) + (y - py) * math.sin(middle)
        seen = self.turned(t)
        # The mark keeps late samples right: whatever was estimated too early is corrected by the next step.
        turn = wheel_turn if seen is None or self.mark is None else seen - self.mark
        self.mark = seen
        x0, y0, h0 = self.pose
        direction = h0 + turn / 2
        self.pose = (x0 + distance * math.cos(direction), y0 + distance * math.sin(direction), wrap(h0 + turn))
        self.wheel = (t, x, y, heading)
        self.wheel_rate = wheel_turn / dt
        # Measured from where the rest began, because a slow turn is hardly visible from one sample to the next.
        if self.resting_at is None or math.dist((x, y), self.resting_at[:2]) > .0003 \
                or abs(wrap(heading - self.resting_at[2])) > .0005:
            self.resting_at = (x, y, heading)
            self.resting_since = t
        self.compare(turn - wheel_turn, dt)
        return self.pose

    def compare(self, gap, dt):
        """Count each time the sensors clearly disagree. Small differences fade instead of adding up."""
        self.difference = self.difference * math.exp(-dt / MEMORY) + gap
        self.wheel_offset = wrap(self.wheel[3] - self.pose[2])
        if abs(self.difference) >= SLIP and not self.disagreeing:
            self.disagreeing = True
            self.disagreements += 1
        elif abs(self.difference) < CLEAR:
            self.disagreeing = False

    def rate(self, t):
        """Turn rate from the gyro, or None when the gyro is silent."""
        return self.turns[-1][2] if self.turns and t - self.turns[-1][0] <= STALE else None


def main():
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from sentinelx_interfaces.msg import OdometryStatus
    from tf2_ros import TransformBroadcaster

    from .common import SENSOR, Component, pose, run, stamp, xy

    class WheelGyroOdometry(Component):
        """Publishes /odom and is the only source of the transform from odom to base_footprint."""

        def __init__(self):
            super().__init__('odometry')
            self.fusion = Fusion(os.getenv('SX_GYRO', 'true') == 'true')
            self.out = self.pub(Odometry, '/odom', 10)
            self.status = self.pub(OdometryStatus, '/sentinel/odometry')
            self.tf = TransformBroadcaster(self)
            self.seen = None
            self.sub(Imu, '/imu', self.gyro, SENSOR)
            self.sub(Odometry, '/wheel_odom', self.wheels, SENSOR)
            self.every(.2, self.report)

        def gyro(self, m):
            self.fusion.gyro(stamp(m.header.stamp), m.angular_velocity.z)

        def wheels(self, m):
            t = stamp(m.header.stamp)
            if self.seen is not None and t <= self.seen:
                return
            self.seen = t
            x, y, heading = self.fusion.wheels(t, *xy(m.pose.pose))
            m.header.frame_id = 'odom'
            m.child_frame_id = 'base_footprint'
            m.pose.pose = pose(x, y, heading)
            rate = self.fusion.rate(t)
            if rate is not None:
                m.twist.twist.angular.z = rate
            self.out.publish(m)
            link = TransformStamped(header=m.header, child_frame_id=m.child_frame_id)
            link.transform.translation.x, link.transform.translation.y = x, y
            link.transform.rotation = m.pose.pose.orientation
            self.tf.sendTransform(link)

        def report(self):
            if self.seen is None:
                return
            f = self.fusion
            self.status.publish(OdometryStatus(
                gyro=f.rate(self.seen) is not None, bias=f.bias, difference=f.difference,
                wheel_offset=f.wheel_offset, disagreements=f.disagreements))

    run(WheelGyroOdometry)
