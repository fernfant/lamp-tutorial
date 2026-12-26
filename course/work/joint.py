from math import cos, sin

G = 9.81


def gravity(angle, mass, length):
    """Torque (N·m) gravity puts on a joint. `angle` is in radians from straight up,
    `length` is the distance from the joint to the center of mass."""
    raise NotImplementedError


def acceleration(torque, speed, inertia, damping=0.0):
    """Angular acceleration (rad/s²). `torque` is the sum of all torques except damping,
    and damping pushes against the motion in proportion to speed."""
    raise NotImplementedError


def euler(angle, speed, acc, dt):
    """One step of plain Euler: move with the OLD speed. Return (angle, speed)."""
    raise NotImplementedError


def semi_implicit(angle, speed, acc, dt):
    """One step of semi-implicit Euler: update the speed first, then move with the NEW speed.
    Return (angle, speed)."""
    raise NotImplementedError


def energy(angle, speed, mass, length):
    """Kinetic plus potential energy (J) of a point mass on a rod, with inertia = mass·length².
    Potential energy is measured from the joint's height."""
    raise NotImplementedError


def swing(stepper, seconds=10, dt=.01, mass=.5, length=.2, angle=2.0):
    """Let the rod fall from rest at `angle` with no motor and no damping.
    Return a list of (time, energy) with exactly round(seconds / dt) entries.
    Record before each step, so the first entry is time 0."""
    raise NotImplementedError
