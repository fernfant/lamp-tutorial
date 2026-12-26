"""Film your brain on one test: python film.py swing     (add --solution or --simple to film those)"""
import sys
import webbrowser

import mujoco
from PIL import Image

import score
from lamp import Lamp


def film(brain, name, seconds=8):
    path, decoy = score.TESTS[name]
    lamp = Lamp()
    lamp.d.mocap_pos[1] = decoy
    room = mujoco.Renderer(lamp.m, 360, 480)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = (0, -.2, .17), 1.1, 20, -18
    frames = []
    for i in range(round(seconds / lamp.dt)):
        t = i * lamp.dt
        if i % 25 == 0:
            lamp.put_ball(*path(t))
            image = lamp.see()
            lamp.move(**brain.tick(t, image, lamp.angles()))
            if i % 50 == 0:
                room.update_scene(lamp.d, cam)
                frame = Image.fromarray(room.render())
                frame.paste(Image.fromarray(image), (0, 0))
                frames.append(frame)
        lamp.step()
    out = score.HERE / "out" / f"{name}.gif"
    out.parent.mkdir(exist_ok=True)
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=100, loop=0)
    return out


if __name__ == "__main__":
    names = [a for a in sys.argv[1:] if a in score.TESTS]
    if not names:
        sys.exit(f"{__doc__}\nTests: {', '.join(score.TESTS)}")
    if "--simple" in sys.argv:
        make = score.Simple
    else:
        from brain import Brain as make
    out = film(make(), names[0])
    print(f"Saved {out}. The small picture is what the camera sees.")
    if "--quiet" not in sys.argv:
        webbrowser.open(out.resolve().as_uri())
