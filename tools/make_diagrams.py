"""
Draws the explanatory diagrams in media/: system pipeline, kinematics and wiring.

Usage:
    pip install cairosvg numpy
    python tools/make_diagrams.py
"""

import math
from pathlib import Path

import cairosvg
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MEDIA = ROOT / "media"
INK, INK2 = "#191919", "#666666"
C = {"b": "#257de0", "g": "#00b894", "o": "#f47230", "r": "#ec4647", "k": "#999999"}
FILL = {"b": "#eaf2fc", "g": "#eaf8f4", "o": "#fef1ea", "r": "#fdecec", "k": "#f4f4f4"}
FONT = 'font-family="DejaVu Sans, Arial, sans-serif"'


def markers():
    return "".join(
        f'<marker id="m{k}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" '
        f'markerHeight="6" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{c}"/></marker>'
        for k, c in C.items())


def t(x, y, s, size=12, anchor="start", fill=INK, bold=False, italic=False):
    w = ' font-weight="bold"' if bold else ""
    it = ' font-style="italic"' if italic else ""
    return f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" text-anchor="{anchor}"{w}{it}>{s}</text>'


def box(x, y, w, h, c, title, lines=(), sub=None, plain=()):
    s = f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{FILL[c]}" stroke="{C[c]}" stroke-width="1.5"/>'
    s += t(x + 16, y + 28, title, 15, bold=True)
    yy = y + 48
    if sub:
        s += t(x + 16, yy, sub, 11, fill=INK2)
        yy += 22
    for i, line in enumerate(lines):
        s += f'<circle cx="{x + 24}" cy="{yy - 4}" r="9" fill="{C[c]}"/>'
        s += t(x + 24, yy, str(i + 1), 11, "middle", "#ffffff", True)
        s += t(x + 40, yy, line, 12)
        yy += 24
    for line in plain:
        s += t(x + 16, yy, line, 12)
        yy += 20
    return s


def arrow(x1, y1, x2, y2, c, label=None, lx=None, ly=None, dash=False, both=False):
    d = ' stroke-dasharray="6 4"' if dash else ""
    ms = f' marker-start="url(#m{c})"' if both else ""
    s = (f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{C[c]}" stroke-width="2.2"{d}'
         f'{ms} marker-end="url(#m{c})"/>')
    if label:
        s += t(lx if lx is not None else (x1 + x2) / 2, ly if ly is not None else (y1 + y2) / 2 - 8,
               label, 11, "middle", INK2)
    return s


def save(name, w, h, body):
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" {FONT}>'
           f'<defs>{markers()}</defs><rect width="{w}" height="{h}" fill="#ffffff"/>{body}</svg>')
    (MEDIA / f"{name}.svg").write_text(svg)
    cairosvg.svg2png(bytestring=svg.encode(), write_to=str(MEDIA / f"{name}.png"), output_width=w * 2)


def pipeline():
    b = t(30, 38, "How a command moves the robot", 20, bold=True)
    b += t(30, 60, "From the target height typed in MATLAB to the servo motion", 12, fill=INK2)
    b += box(30, 95, 170, 120, "k", "You", plain=["Enter the target", "height Py"])
    b += box(250, 85, 290, 170, "b", "MATLAB app (PC)",
             ["Limit Py to 80–120 mm", "Solve inverse kinematics", "Draw the linkage + angles", "Send  Y:100  over serial"],
             sub="App Designer")
    b += box(610, 85, 360, 170, "g", "Arduino Uno",
             ["Read the  Y:  command", "Interpolate calibration table", "Limit servo angles", "Ramp 1° every 20 ms"],
             sub="fivebar_servo_control.ino")
    b += arrow(200, 155, 250, 155, "k")
    b += arrow(540, 170, 610, 170, "b", "USB serial", ly=160)
    b += t(575, 188, "9600 baud", 11, "middle", INK2)
    b += box(610, 320, 360, 110, "o", "2 × MG995 servos", ["Left servo on D9", "Right servo on D10"])
    b += box(250, 320, 290, 110, "o", "Five-bar linkage", ["Driven links 100 mm", "Passive links 150 mm"])
    b += box(30, 320, 170, 110, "r", "End effector P", plain=["Moves to the", "target height"])
    b += arrow(790, 255, 790, 320, "g", "PWM", lx=812, ly=292)
    b += arrow(610, 375, 540, 375, "o")
    b += arrow(250, 375, 200, 375, "o")
    b += arrow(115, 320, 115, 215, "k", dash=True)
    b += t(125, 272, "Open loop:", 11, fill=INK2)
    b += t(125, 287, "no position", 11, fill=INK2)
    b += t(125, 302, "feedback", 11, fill=INK2)
    save("system-pipeline", 1000, 460, b)


def kinematics():
    a, bl, sp, px, py = 100.0, 150.0, 100.0, 50.0, 80.0
    def chain(ox, mode):
        vx, vy = px - ox, py
        d = math.hypot(vx, vy)
        al = math.acos((a * a + d * d - bl * bl) / (2 * a * d))
        th = math.atan2(vy, vx) + (1 if mode == 1 else -1) * al
        return th, al, (ox + a * math.cos(th), a * math.sin(th))
    th1, al1, A = chain(0, 1)
    th2, al2, B = chain(sp, 2)
    s, ox, oy = 1.75, 215, 150                 # mm -> px, origin of O1
    m = lambda q: (ox + q[0] * s, oy + q[1] * s)
    O1, O2, P = (0, 0), (sp, 0), (px, py)
    b = t(30, 38, "Inverse kinematics", 20, bold=True)
    b += t(30, 60, "Each side is a two-link chain solved with the law of cosines (y points down)", 12, fill=INK2)
    # grid hint: y axis and target line
    ax0 = (600, 150)
    b += arrow(ax0[0], ax0[1], ax0[0] + 40, ax0[1], "k") + t(ax0[0] + 46, ax0[1] + 4, "x", 12, fill=INK2, italic=True)
    b += arrow(ax0[0], ax0[1], ax0[0], ax0[1] + 30, "k") + t(ax0[0] - 4, ax0[1] + 44, "y", 12, fill=INK2, italic=True)
    # links
    for p1, p2, c, w in ((O1, O2, "#999999", 5), (O1, A, C["b"], 6), (O2, B, C["b"], 6),
                         (A, P, C["o"], 6), (B, P, C["o"], 6)):
        b += (f'<line x1="{m(p1)[0]:.1f}" y1="{m(p1)[1]:.1f}" x2="{m(p2)[0]:.1f}" y2="{m(p2)[1]:.1f}" '
              f'stroke="{c}" stroke-width="{w}" stroke-linecap="round"/>')
    # d1 dashed
    b += (f'<line x1="{m(O1)[0]:.1f}" y1="{m(O1)[1]:.1f}" x2="{m(P)[0]:.1f}" y2="{m(P)[1]:.1f}" '
          f'stroke="{INK2}" stroke-width="1.5" stroke-dasharray="5 4"/>')
    mid = ((O1[0] + P[0]) / 2, (O1[1] + P[1]) / 2)
    b += t(m(mid)[0] + 10, m(mid)[1] - 2, "d₁", 13, fill=INK2, italic=True)
    # angle arcs
    def arc(c, r, a0, a1, col, label, lr):
        x0, y0 = m(c)
        p0 = (x0 + r * math.cos(a0), y0 + r * math.sin(a0))
        p1 = (x0 + r * math.cos(a1), y0 + r * math.sin(a1))
        large = 1 if abs(a1 - a0) > math.pi else 0
        sweep = 1 if a1 > a0 else 0
        am = (a0 + a1) / 2
        lx, ly = x0 + lr * math.cos(am), y0 + lr * math.sin(am)
        return (f'<path d="M{p0[0]:.1f},{p0[1]:.1f} A{r},{r} 0 {large} {sweep} {p1[0]:.1f},{p1[1]:.1f}" '
                f'fill="none" stroke="{col}" stroke-width="1.8"/>' + t(lx, ly + 4, label, 13, "middle", col, italic=True))
    b += arc(O1, 46, 0, th1, C["b"], "θ₁", 64)
    b += arc(O1, 30, math.atan2(py, px), th1, INK2, "α₁", 18 + 30)
    b += arc(O2, 46, 0, th2, C["b"], "θ₂", 62)
    # joints
    for q, name, dx, dy in ((O1, "O₁", -10, -14), (O2, "O₂", 10, -14), (A, "A", -18, 6),
                            (B, "B", 16, 6), (P, "P (Px, Py)", 0, 30)):
        col = C["r"] if name.startswith("P") else INK
        b += f'<circle cx="{m(q)[0]:.1f}" cy="{m(q)[1]:.1f}" r="6" fill="{col}"/>'
        anchor = "end" if dx < 0 else ("start" if dx > 0 else "middle")
        b += t(m(q)[0] + dx, m(q)[1] + dy, name, 13, anchor, col, True)
    b += t(m((50, 0))[0], m((50, 0))[1] - 10, "100 mm", 11, "middle", INK2)
    b += t((m(O1)[0] + m(A)[0]) / 2 - 12, (m(O1)[1] + m(A)[1]) / 2 - 8, "a = 100", 11, "end", C["b"])
    b += t((m(A)[0] + m(P)[0]) / 2 - 6, (m(A)[1] + m(P)[1]) / 2 + 22, "b = 150", 11, "end", C["o"])
    # equations panel
    ex, ey = 700, 110
    b += f'<rect x="{ex - 20}" y="{ey - 30}" width="300" height="300" rx="10" fill="#f6f7f9" stroke="#e1e1e1"/>'
    eq = [("Left chain (O₁ → A → P)", True), ("d₁ = |P − O₁|", False),
          ("cos α₁ = (a² + d₁² − b²) / (2·a·d₁)", False), ("θ₁ = atan2(Py, Px) + α₁", False), ("", False),
          ("Right chain (O₂ → B → P)", True), ("d₂ = |P − O₂|", False),
          ("θ₂ = atan2(Py, Px − 100) − α₂", False), ("", False),
          ("Home: Px = 50, Py = 80 mm", True),
          (f"θ₁ = {math.degrees(th1):.1f}°,  θ₂ = {math.degrees(th2):.1f}°", False)]
    yy = ey
    for line, bold in eq:
        if line:
            b += t(ex, yy, line, 13, fill=INK if bold else "#333333", bold=bold)
        yy += 24
    save("kinematics", 1020, 400, b)


def wiring():
    b = t(30, 38, "Wiring", 20, bold=True)
    b += t(30, 60, "All grounds are tied together; the servos are powered from their own 5 V supply", 12, fill=INK2)
    b += box(30, 110, 170, 80, "k", "PC", sub="MATLAB app")
    b += box(280, 90, 220, 220, "g", "Arduino Uno")
    b += t(490, 172, "D9 (PWM)", 12, "end") + t(490, 212, "D10 (PWM)", 12, "end") + t(490, 282, "GND", 12, "end")
    b += t(296, 152, "USB", 12)
    b += box(640, 90, 200, 80, "o", "Left MG995", sub="signal · +5 V · GND")
    b += box(640, 200, 200, 80, "o", "Right MG995", sub="signal · +5 V · GND")
    b += box(640, 330, 200, 70, "r", "5 V servo supply", sub="breadboard power module")
    b += arrow(200, 150, 280, 150, "b", both=True)
    b += t(240, 140, "serial", 11, "middle", INK2)
    b += f'<path d="M500,168 L580,168 L580,130 L640,130" fill="none" stroke="{C["o"]}" stroke-width="2.2" marker-end="url(#mo)"/>'
    b += f'<path d="M500,208 L600,208 L600,240 L640,240" fill="none" stroke="{C["o"]}" stroke-width="2.2" marker-end="url(#mo)"/>'
    b += f'<path d="M860,365 L900,365 L900,150 L842,150" fill="none" stroke="{C["r"]}" stroke-width="2.2" marker-end="url(#mr)"/>'
    b += f'<path d="M900,240 L842,240" fill="none" stroke="{C["r"]}" stroke-width="2.2" marker-end="url(#mr)"/>'
    b += f'<line x1="840" y1="365" x2="900" y2="365" stroke="{C["r"]}" stroke-width="2.2"/>'
    b += t(908, 260, "+5 V", 11, fill=INK2)
    b += f'<path d="M500,278 L560,278 L560,380 L640,380" fill="none" stroke="#555555" stroke-width="2.2" stroke-dasharray="6 4"/>'
    b += t(568, 330, "common", 11, fill=INK2) + t(568, 345, "GND", 11, fill=INK2)
    save("wiring", 960, 430, b)


if __name__ == "__main__":
    pipeline()
    kinematics()
    wiring()
    print("Diagrams saved to media/")
