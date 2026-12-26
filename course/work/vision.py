from math import pi, radians, tan

import numpy as np

FOV = 60  # degrees, top to bottom
BALL = .066  # diameter in metres
ROUND = .92  # the least roundness that counts as a ball


def green_mask(img):
    """True where a pixel is green: g > 70, g > 1.6·r and g > 1.6·b.
    img has shape (height, width, 3). Return a (height, width) array."""
    raise NotImplementedError


def blobs(mask):
    """Group touching True pixels (up, down, left, right). Return a list of blobs,
    each a list of (row, column), largest first."""
    raise NotImplementedError


def roundness(blob):
    """The fraction of the blob's pixels that lie inside a circle with the same area and the same middle.
    1.0 for a perfect circle, about 0.91 for a square, whichever way it is turned."""
    raise NotImplementedError


def is_whole(blob, width=160, height=120):
    """False if the blob touches the edge of the picture. You can't measure what you can't fully see."""
    raise NotImplementedError


def find_ball(img, least=20):
    """The largest green blob that has at least `least` pixels, is whole and is rounder than ROUND,
    as (column, row, diameter) in pixels.
    Get the diameter from the area: area = π·d²/4. Return None if there is no ball."""
    raise NotImplementedError


def focal_length(height=120):
    """Focal length in pixels, from FOV and the picture height."""
    raise NotImplementedError


def ball_in_camera(spot, width=160, height=120):
    """Turn (column, row, diameter) into metres (right, down, forward) from the camera.
    The middle of the picture is column (width − 1)/2, row (height − 1)/2."""
    raise NotImplementedError
