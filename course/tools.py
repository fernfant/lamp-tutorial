"""Helpers for your experiments. Importing this also lets a script find your files in work/."""
import sys
import webbrowser
from pathlib import Path

sys.path.append(str(Path(__file__).parent / "work"))


def ticks(lo, hi):
    raw = (hi - lo) / 5
    step = next(k * 10**e for e in range(-6, 7) for k in (1, 2, 5) if k * 10**e >= raw)
    n = int(-(-lo // step))
    return [round((n + i) * step, 6) for i in range(8) if (n + i) * step <= hi + 1e-9]


def chart(name, xlabel, ylabel, show=True, **lines):
    """Draw lines of (x, y) points to out/<name>.svg and open it:
    chart("step", "time (s)", "angle (rad)", mine=trace, target=[(0, 1), (2, 1)])"""
    pts = [p for line in lines.values() for p in line]
    x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
    y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
    pad = (y1 - y0) * .06 or 1
    y0, y1 = y0 - pad, y1 + pad
    X = lambda v: 60 + (v - x0) / (x1 - x0) * 560
    Y = lambda v: 320 - (v - y0) / (y1 - y0) * 270
    out = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 370" font-family="system-ui" font-size="13" fill="#4a5661">'
           '<rect width="640" height="370" fill="#fff"/>']
    for v in ticks(y0, y1):
        out.append(f'<path d="M60 {Y(v):.1f}H620" stroke="#dde3e8"/><text x="54" y="{Y(v) + 4:.1f}" text-anchor="end">{v:g}</text>')
    for v in ticks(x0, x1):
        out.append(f'<text x="{X(v):.1f}" y="338" text-anchor="middle">{v:g}</text>')
    for i, (label, line) in enumerate(lines.items()):
        color = ("#257de0", "#f47230", "#1c8a5b", "#8a5bd0", "#4a5661")[i % 5]
        step = max(1, len(line) // 1500)
        d = "L".join(f"{X(x):.1f} {Y(y):.1f}" for x, y in line[::step])
        out.append(f'<path d="M{d}" fill="none" stroke="{color}" stroke-width="2"/>'
                   f'<path d="M{60 + i * 130} 16h20" stroke="{color}" stroke-width="3"/><text x="{86 + i * 130}" y="20">{label}</text>')
    out.append(f'<text x="8" y="40">{ylabel}</text><text x="620" y="360" text-anchor="end">{xlabel}</text></svg>')
    path = Path(__file__).parent / "out" / f"{name}.svg"
    path.parent.mkdir(exist_ok=True)
    path.write_text("\n".join(out))
    if show:
        webbrowser.open(path.resolve().as_uri())
    return path
