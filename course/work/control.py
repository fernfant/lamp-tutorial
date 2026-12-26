from math import inf, sqrt

from joint import acceleration, semi_implicit


class PID:
    def __init__(self, kp, kd, ki=0.0, limit=inf):  # given
        self.kp, self.kd, self.ki, self.limit = kp, kd, ki, limit
        self.total = 0.0

    def update(self, target, angle, speed, dt):
        """Return the motor torque: kp·error + ki·(sum of error·dt) − kd·speed, clamped to ±limit.
        The sum includes this step's error.
        Only add to self.total when the output is not clamped, or the sum will wind up."""
        raise NotImplementedError


def critical_kd(kp, inertia):
    """The smallest kd that gives no overshoot."""
    raise NotImplementedError


def ramp(now, goal, speed, dt):
    """Move `now` toward `goal` by at most speed·dt, without passing it."""
    raise NotImplementedError


def run(pid, target, load=0.0, inertia=.04, seconds=2, dt=.001, speed_limit=inf):
    """Simulate a joint starting at rest at angle 0, with a constant `load` torque added.
    Ramp the target at speed_limit. Return a list of (time, angle), recorded after each step."""
    raise NotImplementedError


def overshoot(trace, target):
    """How far the angle goes past a positive target. 0 if it never does."""
    raise NotImplementedError


def settle_time(trace, target, band):
    """The first time after which the angle stays within ±band of the target. None if it never does."""
    raise NotImplementedError
