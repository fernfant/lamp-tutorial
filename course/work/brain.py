from math import sin, tau

from geometry import look_at, pose
from statics import feedforward
from tracking import AlphaBeta, to_world
from vision import ball_in_camera, find_ball


class Brain:
    """Your lamp's brain. score.py calls tick() 20 times a second."""

    def __init__(self):  # given
        self.ball, self.t, self.seen = AlphaBeta(), 0.0, None

    def tick(self, t, image, angles):
        """image: 120×160×3 array. angles: measured joint angles in degrees.
        Return goal angles in degrees: a dict with yaw, shoulder, elbow and nod."""
        raise NotImplementedError
