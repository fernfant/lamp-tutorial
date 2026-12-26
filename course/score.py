"""Score a brain on five tests: python score.py            your work/brain.py
                                python score.py --solution the reference brain
                                python score.py --simple   the simple rule from Lesson 8
Add --show NAME to chart one test."""
import sys
from math import cos, sin, tau
from pathlib import Path

HERE = Path(__file__).parent
FOLDER = "solutions" if {"--solution", "--simple"} & set(sys.argv) else "work"
sys.path.insert(0, str(HERE / FOLDER))

import numpy as np

from lamp import Lamp
from tools import chart

AWAY = (0, 3, 0)


def swing(t):
    return .22 * sin(tau * t / 3), -.42, .15


def loop(t):
    return .15 * sin(tau * t / 4), -.42 + .08 * cos(tau * t / 4), .16 + .07 * sin(tau * t / 2)


def hide(t):
    return (.2, -.4, .12) if t < 3 else AWAY if t < 4 else (-.2, -.4, .2)


# name: (ball path, decoy position, tolerance in degrees)
TESTS = {
    "still": (lambda t: (.12, -.4, .12), AWAY),
    "swing": (swing, AWAY),
    "loop": (loop, AWAY),
    "hide": (hide, AWAY),
    "decoy": (lambda t: (-.12, -.42, .12), (.1, -.38, .14)),
}


class Simple:
    """Turn a fixed fraction of the error each look. No geometry, no prediction."""

    def __init__(self):
        self.t = self.yaw = self.pitch = 0.0

    def tick(self, t, image, angles):
        from geometry import pose
        from vision import green_mask
        dt, self.t = t - self.t, t
        ys, xs = np.nonzero(green_mask(image))
        if len(xs) >= 6:
            self.yaw = min(max(self.yaw - 4 * dt * (xs.mean() - 80) / 2, -85), 85)
            self.pitch = min(max(self.pitch + 4 * dt * (ys.mean() - 60) / 2, -35), 60)
        return {"yaw": self.yaw, **pose(self.pitch)}


def look_error(lamp, ball):
    """Degrees between where the camera points and where the ball really is."""
    eye = lamp.d.camera("eye")
    to = np.array(ball) - eye.xpos
    return float(np.degrees(np.arccos(np.clip(-eye.xmat.reshape(3, 3)[:, 2] @ to / np.linalg.norm(to), -1, 1))))


def play(brain, name, seconds=8):
    """Return a list of (time, look error), 20 a second. Times when the ball is hidden are left out."""
    path, decoy = TESTS[name]
    lamp, out = Lamp(), []
    lamp.d.mocap_pos[1] = decoy
    for i in range(round(seconds / lamp.dt)):
        t = i * lamp.dt
        if i % 25 == 0:
            ball = path(t)
            lamp.put_ball(*ball)
            if ball != AWAY:
                out.append((t, look_error(lamp, ball)))
            lamp.move(**brain.tick(t, lamp.see(), lamp.angles()))
        lamp.step()
    return out


def grade(trace):
    """Average error after the first second."""
    return float(np.mean([e for t, e in trace if t > 1]))


def main():
    if "--simple" in sys.argv:
        make = Simple
    else:
        from brain import Brain as make
    only = sys.argv[sys.argv.index("--show") + 1] if "--show" in sys.argv else None
    results = {}
    for name in [only] if only else TESTS:
        trace = play(make(), name)
        results[name] = grade(trace)
        print(f"{name:6} {results[name]:6.2f}° average error")
        if only:
            chart(name, "time (s)", "look error (°)", error=trace)
    if not only:
        print(f"{'TOTAL':6} {sum(results.values()):6.2f}°   (lower is better)")


if __name__ == "__main__":
    main()
