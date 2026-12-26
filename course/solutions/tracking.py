import numpy as np

from geometry import frames


def to_world(point, angles):
    """Turn a point in camera coordinates into world coordinates, using the joint angles
    (a dict with yaw, shoulder, elbow and nod) at the moment the picture was taken."""
    return (frames(**angles)["camera"] @ (*point, 1))[:3]


class AlphaBeta:
    """Estimates position and velocity from noisy positions."""

    def __init__(self, alpha=.5, beta=.15):  # given
        self.alpha, self.beta = alpha, beta
        self.x = self.v = None

    def predict(self, dt):
        """Move the estimate forward dt seconds at its current velocity. Do nothing before the first update."""
        if self.x is not None:
            self.x = self.x + self.v * dt

    def update(self, measured, dt):
        """Predict, then correct: with the surprise r = measured − x,
        x += alpha·r and v += beta·r/dt. The first measurement sets x, with v = 0."""
        measured = np.array(measured, float)
        if self.x is None:
            self.x, self.v = measured, np.zeros(len(measured))
            return
        self.predict(dt)
        r = measured - self.x
        self.x = self.x + self.alpha * r
        self.v = self.v + self.beta * r / dt

    def ahead(self, seconds):
        """Where it will be in `seconds`, without changing the estimate."""
        return self.x + self.v * seconds
