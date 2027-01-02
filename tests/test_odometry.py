# SPDX-License-Identifier: Apache-2.0
"""Wheels and gyro together. A small made-up robot drives, slips and is pushed, and its true pose is known."""
import math
import random

import pytest

from sentinelx.control import clip, wrap
from sentinelx.odometry import MAX_BIAS, Fusion


class Robot:
    """Wheel pose every 0.03 s and gyro every 0.02 s. Turns start and end gradually, as the safety node makes them."""

    def __init__(self, slip=1., bias=0., noise=2e-4, gyro=True, delay=0, use_gyro=True):
        self.fusion = Fusion(use_gyro)
        self.slip, self.bias, self.noise, self.delay = slip, bias, noise, delay
        self.has_gyro = gyro
        self.random = random.Random(7)
        self.truth = (0., 0., 0.)
        self.wheel = (0., 0., 0.)
        self.step = 0
        self.w = self.push = 0.
        self.waiting = []
        self.fusion.wheels(0., *self.wheel)

    @staticmethod
    def move(p, v, w, dt):
        middle = p[2] + w * dt / 2
        return p[0] + v * dt * math.cos(middle), p[1] + v * dt * math.sin(middle), wrap(p[2] + w * dt)

    def drive(self, v, w, seconds, push=0.):
        """push is a turn in rad/s that the wheels do not see. slip is the turn that the wheels report for each real one."""
        for _ in range(round(seconds * 100)):
            self.step += 1
            t = self.step / 100
            old, old_push = self.w, self.push
            self.w += clip(w - self.w, .01)
            self.push += clip(push - self.push, .03)
            turning, pushed = (old + self.w) / 2, (old_push + self.push) / 2
            self.truth = self.move(self.truth, v, turning + pushed, .01)
            self.wheel = self.move(self.wheel, v, turning * self.slip, .01)
            if self.has_gyro and self.step % 2 == 0:
                self.waiting.append((t, self.w + self.push + self.bias + self.random.gauss(0, self.noise)))
            if self.step % 3 == 0:
                self.fusion.wheels(t, *self.wheel)
            while len(self.waiting) > self.delay:
                self.fusion.gyro(*self.waiting.pop(0))

    def patrol(self, rounds=4):
        for _ in range(rounds):
            self.drive(.2, 0., 5)
            self.drive(0., .6, math.pi / 2 / .6)
            self.drive(.15, -.3, 2)
        self.drive(0., 0., 1)  # the last wheel sample is a little old, so compare while the robot stands

    def heading_error(self, p=None):
        return abs(wrap((p or self.fusion.pose)[2] - self.truth[2]))

    def position_error(self, p=None):
        return math.dist((p or self.fusion.pose)[:2], self.truth[:2])


def test_both_agree_when_nothing_slips():
    r = Robot()
    r.patrol()
    assert r.heading_error() < .005 and r.position_error() < .01
    assert r.fusion.disagreements == 0 and abs(r.fusion.wheel_offset) < .005


def test_a_slipping_wheel_no_longer_turns_the_pose():
    r = Robot(slip=1.1)
    r.patrol()
    assert r.heading_error(r.wheel) > .2 and r.position_error(r.wheel) > .3, 'the wheels alone are clearly wrong'
    assert r.heading_error() < .005 and r.position_error() < .02
    assert r.fusion.wheel_offset == pytest.approx(wrap(r.wheel[2] - r.truth[2]), abs=.01)
    assert r.fusion.disagreements == 0, 'a little steady slip is corrected without an alarm'


def test_strong_slip_raises_the_alarm():
    r = Robot(slip=1.4)
    r.patrol(1)
    assert r.fusion.disagreements >= 1 and r.heading_error() < .005


def test_a_push_is_seen_and_counted_once():
    r = Robot()
    r.drive(.2, 0., 2)
    r.drive(0., 0., 1)
    r.drive(0., 0., 1, push=.5)
    assert r.fusion.disagreements == 1 and r.heading_error() < .02 and r.heading_error(r.wheel) > .4
    r.drive(0., 0., 6)
    assert r.fusion.disagreements == 1 and not r.fusion.disagreeing
    r.drive(0., 0., 1, push=-.5)
    assert r.fusion.disagreements == 2


def test_gyro_offset_is_learned_at_rest():
    r = Robot(bias=.01)
    r.drive(0., 0., 12)
    assert r.fusion.bias == pytest.approx(.01, abs=.001)
    r.patrol(2)
    assert r.fusion.bias == pytest.approx(.01, abs=.001), 'not changed while driving'
    still = r.heading_error()
    r.drive(0., 0., 20)
    assert abs(r.heading_error() - still) < .005


def test_a_slow_push_is_not_mistaken_for_an_offset():
    r = Robot()
    r.drive(0., 0., 2)
    r.drive(0., 0., 10, push=MAX_BIAS * 2)
    assert abs(r.fusion.bias) < .001 and r.heading_error() < .01


def test_noise_is_not_mistaken_for_an_offset():
    """A short rest gives few samples. Their average once added up to 0.02 rad over six minutes of driving."""
    for rest in (.8, 1., 2., 5.):
        r = Robot()
        r.drive(0., 0., rest)
        r.patrol(1)
        assert r.fusion.bias == 0. and r.heading_error() < .001


@pytest.mark.parametrize('creep', [.01, .0008])
def test_turning_very_slowly_is_not_an_offset(creep):
    """Nav2 ends a goal with a turn this slow. Once it was learned as an offset, and the heading went wrong."""
    r = Robot()
    r.drive(0., creep, 20)
    r.drive(0., 0., 1)
    assert abs(r.fusion.bias) < .0001 and r.heading_error() < .002


def test_late_gyro_samples_are_made_good():
    r = Robot(delay=3)
    r.patrol()
    r.drive(0., 0., .5)
    assert r.heading_error() < .005 and r.position_error() < .02


def test_wheels_take_over_when_the_gyro_falls_silent():
    r = Robot()
    r.drive(.2, .3, 2)
    before = r.fusion.pose
    r.has_gyro = False
    r.drive(.2, .3, .03)
    assert math.dist(before[:2], r.fusion.pose[:2]) < .02, 'no jump'
    r.drive(.2, .3, 3)
    assert r.fusion.rate(r.step / 100) is None and r.heading_error() < .02
    r.has_gyro = True
    r.drive(.2, .3, 3)
    assert r.fusion.rate(r.step / 100) == pytest.approx(.3, abs=.01)
    assert r.heading_error() < .02 and r.position_error() < .03


def test_gyro_can_be_switched_off():
    r = Robot(slip=1.1, use_gyro=False)
    r.patrol(2)
    assert r.fusion.pose == pytest.approx(r.wheel, abs=.005) and r.fusion.disagreements == 0


def test_backwards_is_backwards():
    r = Robot()
    r.drive(-.1, .2, 3)
    assert r.fusion.pose[0] < -.2 and r.position_error() < .005


def test_odd_samples_are_ignored():
    f = Fusion()
    f.gyro(1., math.nan)
    assert not f.turns
    f.gyro(1., .1)
    f.gyro(.9, 5.)
    f.gyro(1., 5.)
    assert len(f.turns) == 1
    assert f.wheels(1., .5, .2, .1) == (.5, .2, .1), 'starts where the wheels are'
    assert f.wheels(1., 9., 9., 9.) == (.5, .2, .1), 'a repeated time stamp changes nothing'
