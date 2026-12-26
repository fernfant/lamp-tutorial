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
        dt, self.t = t - self.t, t
        spot = find_ball(image)
        if spot:
            if self.seen is None or t - self.seen > .5:
                self.ball = AlphaBeta()
            self.ball.update(to_world(ball_in_camera(spot), angles), max(dt, .01))
            self.seen = t
        elif self.seen is None or t - self.seen > .5:
            since = t - (self.seen or 0)
            return {"yaw": 35 * sin(tau * since / 3), **pose(15 + 15 * sin(tau * since / 5))}
        else:
            self.ball.predict(dt)
        return feedforward(look_at(self.ball.ahead(.1)), 20)
