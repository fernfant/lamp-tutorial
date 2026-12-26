from pathlib import Path

import mujoco
import numpy as np

from control import ramp

JOINTS = ("yaw", "shoulder", "elbow", "nod")
SPEED = {"yaw": 200, "shoulder": 100, "elbow": 100, "nod": 200}  # degrees a second
PARKED = {"yaw": 0, "shoulder": 5, "elbow": 85, "nod": -15}
XML = Path(__file__).parent.parent / "lamp.xml"


class Lamp:
    def __init__(self, xml=None):  # given
        self.m = mujoco.MjModel.from_xml_string(xml or XML.read_text())
        self.d = mujoco.MjData(self.m)
        self.dt = self.m.opt.timestep
        self.goal, self.now, self.eye = dict(PARKED), dict(PARKED), None
        for n in JOINTS:
            self.d.joint(n).qpos[0] = self.d.actuator(n).ctrl[0] = np.radians(PARKED[n])
        mujoco.mj_forward(self.m, self.d)

    def limits(self, name):  # given
        """(low, high) in degrees, read from the model."""
        return np.degrees(self.m.joint(name).range)

    def see(self):  # given
        """A 160×120 picture from the camera, as an array [row, column, rgb]."""
        self.eye = self.eye or mujoco.Renderer(self.m, 120, 160)
        self.eye.update_scene(self.d, camera="eye")
        return self.eye.render()

    def put_ball(self, x, y, z):  # given
        self.d.mocap_pos[0] = x, y, z

    def angles(self):
        """Where the joints really are, in degrees. self.d.joint(name).qpos[0] is in radians."""
        return {n: float(np.degrees(self.d.joint(n).qpos[0])) for n in JOINTS}

    def move(self, **deg):
        """Set self.goal for the named joints, clamped to their limits."""
        for n, v in deg.items():
            lo, hi = self.limits(n)
            self.goal[n] = float(min(max(v, lo), hi))

    def step(self):
        """One physics step. Ramp self.now toward self.goal at SPEED, write it to each motor
        (self.d.actuator(name).ctrl[0], in radians), then call mujoco.mj_step(self.m, self.d)."""
        for n in JOINTS:
            self.now[n] = ramp(self.now[n], self.goal[n], SPEED[n], self.dt)
            self.d.actuator(n).ctrl[0] = np.radians(self.now[n])
        mujoco.mj_step(self.m, self.d)
