"""Mark your work:  python check.py 3            lesson 3
                 python check.py all          everything
                 python check.py all --solutions   prove the checker works"""
import sys
import traceback
from math import cos, isclose, pi, radians, sin
from pathlib import Path

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE / ("solutions" if "--solutions" in sys.argv else "work")))
import numpy as np


def near(a, b, tol=1e-6):
    """Say what was expected, or return None if it is right."""
    if a is None:
        return "returned None"
    a, b = np.array(a, float), np.array(b, float)
    if a.shape != b.shape:
        return f"expected {b.size} numbers with shape {b.shape}, got shape {a.shape}"
    if not np.allclose(a, b, atol=tol, rtol=0):
        return f"expected {np.round(b, 4).tolist()}, got {np.round(a, 4).tolist()}"


def yes(ok, why):
    return None if ok else why


# ---- 1
def gravity_torque():
    from joint import gravity
    return (near(gravity(0, 1, .1), 0) or near(gravity(pi / 2, .7, .1), .6867) or near(gravity(-pi / 6, 2, .05), -.4905))


def newton():
    from joint import acceleration
    return near(acceleration(.5, 0, .04), 12.5) or near(acceleration(.5, 2, .04, .1), 7.5)


def steppers():
    from joint import euler, semi_implicit
    return near(euler(1, 2, 3, .1), (1.2, 2.3)) or near(semi_implicit(1, 2, 3, .1), (1.23, 2.3))


def energy_value():
    from joint import energy
    return near(energy(0, 0, .5, .2), .981) or near(energy(pi, 3, .5, .2), -.891)


def energy_drift():
    from joint import euler, semi_implicit, swing
    e, s = [x for _, x in swing(euler)], [x for _, x in swing(semi_implicit)]
    return (yes(len(s) == 1000, f"expected 1000 entries, got {len(s)}") or yes(e[-1] > 1, "plain Euler should gain energy here")
            or yes(max(s) - min(s) < .05, "semi-implicit Euler should keep its energy within 0.05 J"))


# ---- 2
def pid_terms():
    from control import PID
    p = PID(20, .5)
    q = PID(0, 0, 10)
    q.update(1, 0, 0, .1)
    return near(p.update(1, .5, 2, .01), 9) or near(q.update(1, 0, 0, .1), 2)


def pid_limit():
    from control import PID
    p = PID(20, 0, 5, limit=1)
    a = [p.update(1, 0, 0, .1) for _ in range(50)]
    return near(a, [1] * 50) or yes(abs(p.total) < 1e-9, f"the sum wound up to {p.total:.2f} while the motor was at its limit")


def damping():
    from control import critical_kd
    return near(critical_kd(20, .04), 1.788854)


def ramps():
    from control import ramp
    return near(ramp(0, 10, 100, .01), 1) or near(ramp(9.9, 10, 100, .01), 10) or near(ramp(0, -10, 100, .01), -1)


def step_response():
    from control import PID, critical_kd, overshoot, run
    t = run(PID(20, critical_kd(20, .04)), .3)
    b = run(PID(20, .4), .3)
    return (yes(len(t) == 2000, f"expected 2000 entries, got {len(t)}") or near(t[-1][1], .3, 1e-3)
            or yes(overshoot(t, .3) < 1e-3, "critical damping should not overshoot") or yes(overshoot(b, .3) > .1, "kd = 0.4 should overshoot"))


def droop():
    from control import PID, run
    return near(run(PID(20, 1.8), 0, load=.4)[-1][1], .02, 1e-3) or near(run(PID(20, 1.8, 30), 0, load=.4, seconds=5)[-1][1], 0, 1e-3)


def measures():
    from control import overshoot, settle_time
    t = [(0, 1), (1, 1.3), (2, .9), (3, 1.05), (4, 1)]
    return (near(overshoot(t, 1), .3) or near(overshoot(t, 2), 0) or near(settle_time(t, 1, .1001), 2)
            or yes(settle_time(t, 5, .1) is None, "it never settles near 5, so return None"))


# ---- 3
def rotations():
    from geometry import move, rot_x, rot_z
    p = (0, 0, 1, 1)
    return (near(rot_x(90) @ p, (0, -1, 0, 1)) or near(rot_z(90) @ (1, 0, 0, 1), (0, 1, 0, 1))
            or near(move(1, 2, 3) @ p, (1, 2, 4, 1)))


def order():
    from geometry import move, rot_x
    return near((rot_x(90) @ move(0, 0, 1))[:3, 3], (0, -1, 0)) or near((move(0, 0, 1) @ rot_x(90))[:3, 3], (0, 0, 1))


def chain():
    from geometry import frames
    F = frames(0, -21, 62, -32)
    G = frames(90, 0, 60, -30)
    return (near(F["neck"][:3, 3], (0, -.031256, .294269), 1e-5) or near(F["camera"][:3, 3], (0, -.129708, .318162), 1e-5)
            or near(G["neck"][:3, 3], (.090933, 0, .2745), 1e-5) or near(F["camera"][:3, 2], (0, -cos(radians(9)), -sin(radians(9))), 1e-5)
            or yes(F["camera"][2, 1] < 0, "the camera's y axis should point down"))


# ---- 4
def closed_form():
    from geometry import frames, ik
    for s, e in ((-21, 62), (0, 45), (-10, 80)):
        T = frames(0, s, e, -30)["neck"]
        bad = near(ik(-T[1, 3], T[2, 3]), (s, e), 1e-4)
        if bad:
            return bad
    return yes(ik(.3, .3) is None, "(0.3, 0.3) is out of reach: return None") or yes(ik(.15, .15) is None, "(0.15, 0.15) breaks a joint limit: return None")


def slopes():
    from geometry import jacobian
    return near(jacobian(lambda q: [q[0] ** 2, q[0] * q[1]], [3, 4]), [[6, 0], [4, 3]], 1e-4)


def iterate():
    from geometry import LIMITS, frames, solve
    def spot(q):
        T = frames(0, *q)["neck"]
        return np.array([-T[1, 3], T[2, 3]])
    lim = [LIMITS[k] for k in ("shoulder", "elbow", "nod")]
    q = solve(spot, (.04, .29), (0, 60, -30), lim)
    far = solve(spot, (.5, .5), (0, 60, -30), lim)
    return near(spot(q), (.04, .29), 1e-4) or yes(all(lo <= v <= hi for v, (lo, hi) in zip(far, lim)), "an impossible target pushed a joint past its limit")


def aim():
    from geometry import frames, look_at
    for p in ((.12, -.4, .12), (-.2, -.35, .25), (0, -.5, .05)):
        T = frames(**look_at(p))["camera"]
        to = np.array(p) - T[:3, 3]
        bad = near(T[:3, 2], to / np.linalg.norm(to), 1e-3)
        if bad:
            return f"for the point {p}, the camera's forward direction is wrong: {bad}"


# ---- 5
def energies():
    from statics import potential
    return near(potential(np.radians([0, 30, -30])), 2.183493, 1e-4)


def hold():
    from statics import holding_torque
    return near(holding_torque(np.radians([0, 75, -20])), (-.820416, -.820416, -.273192), 1e-4)


def push():
    from statics import push_torque
    return near(push_torque(np.radians([0, 75, -20]), (0, -1)), (.186999, .186999, .085576), 1e-4)


def shift():
    from statics import feedforward
    g = {"yaw": 30, "shoulder": 0, "elbow": 75, "nod": -20}
    out = feedforward(g, 20)
    return near([out[k] for k in g], (30, -2.350319, 72.649681, -20.782641), 1e-3) or yes(g["shoulder"] == 0, "you changed the dict you were given: return a new one")


def tip():
    from statics import tip_force
    return near(tip_force(3, .04, .12, .3), 7.848)


# ---- 6
def clamped():
    from lamp import Lamp
    L = Lamp()
    L.move(yaw=500, elbow=0, nod=-40)
    return near([L.goal[k] for k in ("yaw", "elbow", "nod", "shoulder")], (90, 30, -40, 5), 1e-6)


def speed_limited():
    from lamp import Lamp
    L = Lamp()
    L.move(yaw=90)
    for _ in range(50):
        L.step()
    return near(L.now["yaw"], 20, 1e-6) or near(L.d.time, .1, 1e-9)


def matches_engine():
    from geometry import frames
    from lamp import Lamp
    L = Lamp()
    L.move(yaw=30, shoulder=-20, elbow=60, nod=-40)
    for _ in range(1000):
        L.step()
    return near(frames(**L.angles())["camera"][:3, 3], L.d.camera("eye").xpos, 1e-5)


def no_droop():
    from lamp import Lamp
    from statics import feedforward
    goal = {"yaw": 0, "shoulder": 0, "elbow": 75, "nod": -20}
    out = []
    for g in (goal, feedforward(goal, 20)):
        L = Lamp()
        L.move(**g)
        for _ in range(1500):
            L.step()
        out.append(L.angles()["shoulder"])
    return near(out[0], 2.44, .1) or near(out[1], 0, .1)


# ---- 7
def paint(*shapes):
    img = np.full((120, 160, 3), (150, 120, 90), np.uint8)
    y, x = np.mgrid[:120, :160]
    for kind, cx, cy, w, h in shapes:
        img[((x - cx) / w) ** 2 + ((y - cy) / h) ** 2 <= 1 if kind == "ball" else (abs(x - cx) <= w) & (abs(y - cy) <= h)] = (40, 200, 30)
    return img


def mask():
    from vision import green_mask
    img = np.array([[(40, 200, 30), (200, 210, 190), (10, 60, 10), (130, 200, 30)]], np.uint8)
    return yes(np.array_equal(green_mask(img), [[True, False, False, False]]), f"got {np.array(green_mask(img)).tolist()}")


def groups():
    from vision import blobs
    m = np.array([[1, 1, 0, 0], [0, 1, 0, 1], [0, 0, 1, 1]], bool)
    b = blobs(m)
    return yes([len(k) for k in b] == [3, 3], f"expected two blobs of 3 pixels, got sizes {[len(k) for k in b]} (corners don't count as touching)")


def shapes():
    from vision import find_ball
    ball, box = ("ball", 60, 50, 14, 14), ("box", 120, 70, 18, 18)
    return (near(find_ball(paint(ball)), (60, 50, 28), .5) or near(find_ball(paint(ball, box)), (60, 50, 28), .5)
            or yes(find_ball(paint(box)) is None, "a square is not a ball") or yes(find_ball(paint(("ball", 80, 60, 12, 24))) is None, "an egg is not a ball")
            or yes(find_ball(paint(("ball", 4, 60, 14, 14))) is None, "a ball cut off by the edge can't be measured") or yes(find_ball(paint()) is None, "there is nothing there"))


def whole():
    from vision import is_whole
    square = lambda x, y: [(y + i, x + j) for i in range(5) for j in range(5)]
    want = {(50, 50): True, (0, 50): False, (50, 0): False, (155, 50): False, (50, 115): False, (1, 1): True}
    bad = [p for p, w in want.items() if bool(is_whole(square(*p))) != w]
    return yes(not bad, f"wrong for a 5×5 square with its corner at (column, row) {bad}")


def lens():
    from vision import ball_in_camera, focal_length
    f = 60 / np.tan(radians(30))
    return near(focal_length(), f, 1e-3) or near(ball_in_camera((79.5, 59.5, f * .066 / .3)), (0, 0, .3), 1e-4) or near(ball_in_camera((79.5 + f, 59.5, 20)), (.342946, 0, .342946), 1e-4)


# ---- 8
def world():
    from geometry import frames
    from tracking import to_world
    a = {"yaw": 0, "shoulder": -21, "elbow": 62, "nod": -32}
    lens = frames(**a)["camera"][:3, 3]
    return near(to_world((0, 0, 0), a), lens) or near(to_world((0, 0, .3), a), lens + .3 * np.array((0, -cos(radians(9)), -sin(radians(9)))), 1e-5)


def filter_steps():
    from tracking import AlphaBeta
    f = AlphaBeta(.5, .1)
    f.predict(.1)
    f.update((1, 0), .1)
    bad = near(f.x, (1, 0)) or near(f.v, (0, 0))
    f.update((2, 0), .1)
    return bad or near(f.x, (1.5, 0)) or near(f.v, (1, 0)) or near(f.ahead(.5), (2, 0)) or near(f.x, (1.5, 0))


def filter_works():
    from tracking import AlphaBeta
    rng = np.random.default_rng(1)
    f = AlphaBeta(.4, .1)
    raw, est = [], []
    for i in range(200):
        true = i * .05 * .3
        z = true + rng.normal(0, .01)
        f.update((z,), .05)
        if i > 50:
            raw.append(z - true)
            est.append(f.x[0] - true)
    return yes(np.std(est) < .8 * np.std(raw), "the filter should be less noisy than the raw measurements") or yes(abs(np.mean(est)) < .003, "the filter should not lag behind a steady speed")


# ---- 9
def packets():
    from safety import packet, read_packet
    p = packet(4, -30)
    bad = yes(p == bytes.fromhex("FFFF0405032AAB0618"), f"expected FF FF 04 05 03 2A AB 06 18, got {p.hex(' ').upper()}")
    if bad:
        return bad
    broken = p[:6] + bytes([p[6] ^ 1]) + p[7:]
    return near(read_packet(p), (4, -29.970703)) or yes(read_packet(broken) is None and read_packet(p[:5]) is None and read_packet(b"\x00" + p[1:]) is None, "a damaged packet got through")


def allowlist():
    from safety import parse
    cases = {'{"action": "read", "say": "Hi"}': ("Hi", "read"), 'Sure!\n{"action": "happy", "say": "Yay"} ok': ("Yay", "happy"),
             '{"action": "explode", "say": "Boom"}': ("Boom", "none"), '{"action": ["read"], "say": 42}': ("", "none"), '{"action": "read"': ("", "none"), "hello": ("", "none"),
             '{"say": "Hi"}': ("Hi", "none")}
    for text, want in cases.items():
        if tuple(parse(text)) != want:
            return f"for {text!r} expected {want}, got {parse(text)}"


def dog():
    from safety import Watchdog
    w = Watchdog(.2)
    a = w.tripped(5)
    w.feed(5)
    return yes((a, w.tripped(5.1), w.tripped(5.3)) == (False, False, True), "expected False before the first feed, False after 0.1 s, True after 0.3 s")


def gate():
    from safety import Gate
    g = Gate()
    a = g.ask()
    ok = g.allows(a)
    g.stop()
    b = g.ask()
    return yes((ok, g.allows(a), g.allows(b)) == (True, False, True), "a stop must cancel old tickets but not new ones")


# ---- 10
def one_tick():
    from brain import Brain
    out = Brain().tick(0, paint(), {"yaw": 0, "shoulder": 5, "elbow": 85, "nod": -15})
    return yes(isinstance(out, dict) and {"yaw", "shoulder", "elbow", "nod"} <= set(out), "tick must return a dict with yaw, shoulder, elbow and nod, even with no ball in sight")


def tracks(name, limit):
    def test():
        import score
        from brain import Brain
        got = score.grade(score.play(Brain(), name))
        return yes(got < limit, f"average error {got:.1f}°, needs to be under {limit}°")
    test.__name__ = f"{name} ball under {limit}°"
    return test


LESSONS = {
    1: [gravity_torque, newton, steppers, energy_value, energy_drift],
    2: [pid_terms, pid_limit, damping, ramps, step_response, droop, measures],
    3: [rotations, order, chain],
    4: [closed_form, slopes, iterate, aim],
    5: [energies, hold, push, shift, tip],
    6: [clamped, speed_limited, matches_engine, no_droop],
    7: [mask, groups, whole, shapes, lens],
    8: [world, filter_steps, filter_works],
    9: [packets, allowlist, dog, gate],
    10: [one_tick, tracks("still", 2), tracks("swing", 6), tracks("loop", 6), tracks("hide", 15), tracks("decoy", 10)],
}


def mark(n):
    good = 0
    print(f"Lesson {n}")
    for test in LESSONS[n]:
        try:
            bad = test()
        except NotImplementedError:
            where = traceback.extract_tb(sys.exc_info()[2])[-1]
            bad = f"not written yet: {where.name}() in {Path(where.filename).name}"
        except Exception as e:
            where = traceback.extract_tb(sys.exc_info()[2])[-1]
            bad = f"{type(e).__name__}: {e} ({Path(where.filename).name}, line {where.lineno})"
        good += not bad
        print(f"  {'✗' if bad else '✓'} {test.__name__.replace('_', ' ')}{': ' + bad if bad else ''}")
    return good


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    if not args or not (args[0] == "all" or args[0].isdigit() and int(args[0]) in LESSONS):
        sys.exit(__doc__)
    todo = list(LESSONS) if args[0] == "all" else [int(args[0])]
    good, total = sum(mark(n) for n in todo), sum(len(LESSONS[n]) for n in todo)
    print(f"\n{good} of {total} passed")
    sys.exit(good < total)
