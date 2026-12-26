# Learn robotics with Lumo, a desk lamp robot

**Start here: [Build Lumo's brain](https://fernfant.github.io/lamp-tutorial/course.html)**, a ten-lesson course. You write the motor control, geometry, vision and tracking in Python. A checker marks each lesson, and your finished brain is scored on five tests in a physics simulator. For about age 15 and up, with some Python.

    cd course
    python3 -m venv .venv && source .venv/bin/activate
    pip install -r requirements.txt
    python check.py 1

Two pages to explore the ideas first, with nothing to install:

- [How Lumo works](https://fernfant.github.io/lamp-tutorial/): ten short lessons for a curious 12-year-old. No maths.
- [Lumo for engineers](https://fernfant.github.io/lamp-tutorial/engineer.html): eleven chapters of live demos with the maths.

The lamp is a design and a simulation. It has not been built.

## For whoever maintains this

- After changing `course/solutions/`, run `python check.py all --solutions` and `python score.py --solution`. All 46 checks should pass, for a total near 17.8°.
- The lessons quote measured results, so rerun the experiments if the solutions or `lamp.xml` change.
- The last lessons of the two demo pages edit the original `lamp-robot` program, which is not published here. The course needs only this folder.
- `engineer.html` chapters 10 and 11 teach a real bug: "Lumo, please stop" is not recognized as a stop. Update them if it gets fixed.
