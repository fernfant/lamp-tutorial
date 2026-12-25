# Lumo tutorials

Two offline pages about the desk lamp robot. Double-click to open. They save and send nothing.

Read them online: https://fernfant.github.io/lamp-tutorial/

- `index.html`: ten lessons for a curious 12-year-old. No maths needed.
- `engineer.html`: eleven chapters for about age 15 and up, with trigonometry, control loops, packets, race conditions and changes to the real Python code.

The lamp is a design and a simulation. It has not been built.

## Keeping them true

- Joint limits, poses, the green-ball rule and the voice rules are copied from `lamp-robot/lamp.py`, `brain.py` and `voice.py`. If those change, search both pages for `JOINTS`, `pose`, `green`, `parse` and `HALT`.
- The tipping numbers (`TIP`, `SIM`) come from running `tip_force` in `tip.py` for 12 bases.
- `engineer.html` chapters 10 and 11 teach a real bug: "Lumo, please stop" is not recognized as a stop. Update them if it gets fixed.
- Both pages need the `lamp-robot` folder for their last lesson. It is not published here.
