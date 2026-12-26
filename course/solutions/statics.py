from math import degrees

import numpy as np

from geometry import frames, jacobian

G = 9.81
# mass in kg, the frame it rides on, and its center of mass in that frame
PARTS = [(.07, "lower", (0, 0, .0525)), (.18, "upper", (0, 0, .0525)), (.10, "neck", (0, 0, .035)),
         (.324, "head", (0, 0, .045)), (.036, "head", (0, .030, .030))]


def potential(q):
    """Gravitational energy (J) of all PARTS. q is (shoulder, elbow, nod) in RADIANS."""
    F = frames(0, *np.degrees(q))
    return sum(m * G * (F[frame] @ (*com, 1))[2] for m, frame, com in PARTS)


def holding_torque(q):
    """Torque (N·m) each of the three motors needs to hold still: the slope of the energy.
    q in radians. Return an array of 3."""
    return jacobian(lambda q: [potential(q)], q)[0]


def push_torque(q, force):
    """Extra torque at each joint when `force` (forward, up), in newtons, pushes on the camera: Jᵀ F.
    q in radians. This is the torque the push applies, not the motors' answer to it."""
    def spot(q):
        T = frames(0, *np.degrees(q))["camera"]
        return -T[1, 3], T[2, 3]
    return jacobian(spot, q).T @ np.array(force, float)


def feedforward(goal, kp):
    """Goal angles (degrees, dict with shoulder, elbow, nod) shifted so a kp spring ends up AT the goal.
    Return a new dict. Leave any other joints in the dict unchanged."""
    names = ("shoulder", "elbow", "nod")
    torque = holding_torque(np.radians([goal[n] for n in names]))
    return {**goal, **{n: goal[n] + degrees(t / kp) for n, t in zip(names, torque)}}


def tip_force(mass, com, edge, height):
    """Horizontal push (N) at `height` that starts to tip the lamp over its front edge.
    `com` and `edge` are distances in front of the middle of the base."""
    return mass * G * (edge - com) / height
