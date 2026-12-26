from math import acos, atan2, cos, degrees, pi, radians, sin

import numpy as np

BASE, ARM = .117, .105  # metres
LIMITS = {"yaw": (-90, 90), "shoulder": (-30, 5), "elbow": (30, 85), "nod": (-80, -15)}


def rot_x(deg):
    """4×4 matrix: rotate about the x axis."""
    c, s = cos(radians(deg)), sin(radians(deg))
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]])


def rot_z(deg):
    """4×4 matrix: rotate about the z axis."""
    c, s = cos(radians(deg)), sin(radians(deg))
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])


def move(x, y, z):
    """4×4 matrix: slide by (x, y, z)."""
    T = np.eye(4)
    T[:3, 3] = x, y, z
    return T


def frames(yaw, shoulder, elbow, nod):
    """Return the 4×4 pose of each part in the world, as a dict:
    "lower"  at the shoulder joint, turning with the lower arm
    "upper"  at the elbow joint, ARM up the lower arm, turning with the upper arm
    "neck"   at the nod joint, ARM up the upper arm, turning with the neck
    "head"   .039 up the neck (+z) and .0175 forward (−y), turned rot_x(90) so its z axis points out of the face
    "camera" .076 along the head's z axis, turned rot_z(180) so x is right, y is down, z is forward"""
    lower = rot_z(yaw) @ move(0, 0, BASE) @ rot_x(shoulder)
    upper = lower @ move(0, 0, ARM) @ rot_x(elbow)
    neck = upper @ move(0, 0, ARM) @ rot_x(nod)
    head = neck @ move(0, -.0175, .039) @ rot_x(90)
    camera = head @ move(0, 0, .076) @ rot_z(180)
    return {"lower": lower, "upper": upper, "neck": neck, "head": head, "camera": camera}


def ik(forward, height):
    """Closed-form inverse kinematics for the nod joint, in the side view, elbow bent forward.
    Return (shoulder, elbow) in degrees, or None if it is out of reach or breaks LIMITS."""
    h = height - BASE
    c = (forward**2 + h**2 - 2 * ARM**2) / (2 * ARM**2)
    if abs(c) > 1:
        return None
    elbow = degrees(acos(c))
    shoulder = degrees(atan2(forward, h)) - elbow / 2
    ok = all(lo <= v <= hi for v, (lo, hi) in ((shoulder, LIMITS["shoulder"]), (elbow, LIMITS["elbow"])))
    return (shoulder, elbow) if ok else None


def jacobian(f, q, eps=1e-5):
    """Numeric Jacobian of f at q. q may be a list of whole numbers, so convert it to floats.
    f returns a list or array of any length, even 1. Column j is how the output changes per unit of q[j].
    Use the central difference: (f(q + eps) − f(q − eps)) / (2·eps)."""
    q = np.array(q, float)
    cols = []
    for j in range(len(q)):
        d = np.zeros(len(q))
        d[j] = eps
        cols.append((np.array(f(q + d)) - np.array(f(q - d))) / (2 * eps))
    return np.array(cols).T


def solve(f, target, q, limits, steps=100, damping=1e-3):
    """Iterative inverse kinematics by damped least squares: repeat
        q += Jᵀ (J Jᵀ + damping²·I)⁻¹ (target − f(q))
    and clamp q to `limits`, a list of (low, high), after each step. Return q."""
    q, target = np.array(q, float), np.array(target, float)
    lo, hi = np.array(limits).T
    for _ in range(steps):
        J = jacobian(f, q)
        q = q + J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(len(target)), target - f(q))
        q = np.clip(q, lo, hi)
    return q


def pose(pitch):  # given
    """Lumo's rule for sharing one look-down angle (degrees) between three joints."""
    k = min(max((pitch - 10) / 50, 0), 1)
    shoulder, elbow = -22 + 17 * k, 60 + 25 * k
    return {"shoulder": shoulder, "elbow": elbow, "nod": pitch - shoulder - elbow}


def look_at(point):
    """Angles (a dict with yaw, shoulder, elbow and nod) that point the camera at a world point.
    Yaw comes straight from atan2. Find the look-down angle by bisection between −35° and 60°:
    for each guess, compare it with the true angle down from the camera to the point."""
    x, y, z = point
    out = float(np.hypot(x, y))

    def error(pitch):
        T = frames(0, **pose(pitch))["camera"]
        return degrees(atan2(T[2, 3] - z, out + T[1, 3])) - pitch

    lo, hi = -35.0, 60.0
    for _ in range(20):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if error(mid) > 0 else (lo, mid)
    return {"yaw": degrees(atan2(x, -y)), **pose((lo + hi) / 2)}
