from math import pi, radians, tan

import numpy as np

FOV = 60  # degrees, top to bottom
BALL = .066  # diameter in metres
ROUND = .92  # the least roundness that counts as a ball


def green_mask(img):
    """True where a pixel is green: g > 70, g > 1.6·r and g > 1.6·b.
    img has shape (height, width, 3). Return a (height, width) array."""
    r, g, b = (img[..., i] for i in range(3))
    return (g > 70) & (g > 1.6 * r) & (g > 1.6 * b)


def blobs(mask):
    """Group touching True pixels (up, down, left, right). Return a list of blobs,
    each a list of (row, column), largest first."""
    todo = {(int(y), int(x)) for y, x in zip(*np.nonzero(mask))}
    out = []
    while todo:
        stack, blob = [todo.pop()], []
        while stack:
            y, x = stack.pop()
            blob.append((y, x))
            for p in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if p in todo:
                    todo.remove(p)
                    stack.append(p)
        out.append(blob)
    return sorted(out, key=len, reverse=True)


def roundness(blob):
    """The fraction of the blob's pixels that lie inside a circle with the same area and the same middle.
    1.0 for a perfect circle, about 0.91 for a square, whichever way it is turned."""
    p = np.array(blob, float)
    far = ((p - p.mean(axis=0)) ** 2).sum(axis=1)
    return float(np.mean(far <= len(p) / pi))


def is_whole(blob, width=160, height=120):
    """False if the blob touches the edge of the picture. You can't measure what you can't fully see."""
    ys, xs = np.array(blob).T
    return bool(ys.min() > 0 and xs.min() > 0 and ys.max() < height - 1 and xs.max() < width - 1)


def find_ball(img, least=20):
    """The largest green blob that has at least `least` pixels, is whole and is rounder than ROUND,
    as (column, row, diameter) in pixels.
    Get the diameter from the area: area = π·d²/4. Return None if there is no ball."""
    for blob in blobs(green_mask(img)):
        if len(blob) >= least and is_whole(blob, img.shape[1], img.shape[0]) and roundness(blob) > ROUND:
            y, x = np.mean(blob, axis=0)
            return float(x), float(y), (4 * len(blob) / pi) ** .5
    return None


def focal_length(height=120):
    """Focal length in pixels, from FOV and the picture height."""
    return height / 2 / tan(radians(FOV / 2))


def ball_in_camera(spot, width=160, height=120):
    """Turn (column, row, diameter) into metres (right, down, forward) from the camera.
    The middle of the picture is column (width − 1)/2, row (height − 1)/2."""
    x, y, d = spot
    f = focal_length(height)
    depth = f * BALL / d
    return np.array([(x - (width - 1) / 2) / f * depth, (y - (height - 1) / 2) / f * depth, depth])
