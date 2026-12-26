"""
3D animation of the five-bar robot, moved by inverse kinematics.

The geometry is the team CAD assembly (cad/five-bar-robot-assembly.step).
The STEP model has its servo axes 120 mm apart; the robot and its code use
100 mm, so each servo with its driven link is moved 10 mm inwards and the
plate is narrowed between the servo pockets. The passive links keep their CAD
geometry. Joint positions come from the bolt locations in the STEP file, and
every frame solves the inverse kinematics for the commanded end-effector
height (the firmware's 80-120 mm range). The panel also shows the servo
angles that the firmware's calibration table commands.

Usage:
    pip install cadquery-ocp numpy cairocffi
    gcc -O3 -march=native -ffast-math -o tools/render_mesh tools/render_mesh.c -lm
    python tools/make_animation.py
Requires ffmpeg on the PATH.
Output: media/five-bar-animation.gif (and .mp4)
"""

import math
import struct
import subprocess
import tempfile
from pathlib import Path

import cairocffi as cairo
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
STEP = ROOT / "cad" / "five-bar-robot-assembly.step"
RENDER = ROOT / "tools" / "render_mesh"
OUT_MP4 = ROOT / "media" / "five-bar-animation.mp4"
OUT_GIF = ROOT / "media" / "five-bar-animation.gif"

W, H, FPS, VW = 960, 540, 30, 600
L_DRIVE, L_PASSIVE = 100.0, 150.0
INK, INK2, GRID = (0.10, 0.10, 0.10), (0.40, 0.40, 0.40), (0.88, 0.88, 0.88)
BLUE, ORANGE = (0x25 / 255, 0x7d / 255, 0xe0 / 255), (0xf4 / 255, 0x72 / 255, 0x30 / 255)

SHIFT = 10.0                       # mm each servo group moves inwards (120 -> 100 mm)
LEFT_GROUP, RIGHT_GROUP = (1, 3, 5, 11, 12), (2, 4, 6, 9, 13)
# Firmware calibration table (software/fivebar_servo_control)
CAL_PY, CAL_L, CAL_R = [80, 105, 115, 120], [90, 95, 100, 102], [90, 85, 80, 78]

# Commanded heights (mm) and durations (s): hold, move, hold, ...
KEYS = [(80, 0.5), (120, 2.5), (120, 0.5), (100, 1.5), (100, 0.3), (80, 1.7), (80, 1.0)]

# Solid index in the STEP file -> role, colour (found from volumes and positions)
ROLES = {
    0: ("static", "#2c53d6"),          # chassis plate
    1: ("static", "#1c1c1c"), 2: ("static", "#1c1c1c"),     # MG995 servos
    3: ("left", "#f2f2f2"), 4: ("right", "#f2f2f2"),        # servo horns
    5: ("left", "#3a63e6"), 6: ("right", "#3a63e6"),        # drive links
    7: ("pleft", "#2547c0"), 8: ("pright", "#2547c0"),      # passive links
    11: ("left", "#b9bec4"), 12: ("left", "#9aa0a6"),       # bolt + nut at joint A
    9: ("right", "#b9bec4"), 13: ("right", "#9aa0a6"),      # bolt + nut at joint B
    10: ("tip", "#b9bec4"), 14: ("tip", "#9aa0a6"),         # bolt + nut at the end effector
}


def load_solids():
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    face = getattr(TopoDS, "Face", None) or TopoDS.Face_s
    triang = getattr(BRep_Tool, "Triangulation", None) or BRep_Tool.Triangulation_s
    reader = STEPControl_Reader()
    reader.ReadFile(str(STEP))
    reader.TransferRoots()
    solids = []
    ex = TopExp_Explorer(reader.OneShape(), TopAbs_SOLID)
    while ex.More():
        solid = ex.Current()
        BRepMesh_IncrementalMesh(solid, 0.15, False, 0.3, True)
        tris = []
        fx = TopExp_Explorer(solid, TopAbs_FACE)
        while fx.More():
            loc = TopLoc_Location()
            tri = triang(face(fx.Current()), loc)
            if tri is not None:
                tr = loc.Transformation()
                pts = np.array([[q.X(), q.Y(), q.Z()] for q in
                                (tri.Node(k).Transformed(tr) for k in range(1, tri.NbNodes() + 1))])
                for k in range(1, tri.NbTriangles() + 1):
                    a, b, c = tri.Triangle(k).Get()
                    tris.append(np.r_[pts[a - 1], pts[b - 1], pts[c - 1]])
            fx.Next()
        solids.append(np.array(tris))
        ex.Next()
    return solids


def centre(tris):
    p = tris.reshape(-1, 3)
    return (p.min(0) + p.max(0)) / 2


def circle_hit(c1, r1, c2, r2, pick):
    d = np.linalg.norm(c2 - c1)
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h = math.sqrt(max(r1 * r1 - a * a, 0.0))
    m = c1 + a * (c2 - c1) / d
    n = np.array([-(c2 - c1)[1], (c2 - c1)[0]]) / d
    p1, p2 = m + h * n, m - h * n
    return pick(p1, p2)


def rigid(tris, pivot, ang, shift):
    """Rotate about the plate normal (z) through pivot, then translate."""
    c, s = math.cos(ang), math.sin(ang)
    p = tris.reshape(-1, 3).copy()
    x, y = p[:, 0] - pivot[0], p[:, 1] - pivot[1]
    p[:, 0] = pivot[0] + c * x - s * y + shift[0]
    p[:, 1] = pivot[1] + s * x + c * y + shift[1]
    return p.reshape(-1, 9)


def records(tris, colour):
    rgb = [int(colour[k:k + 2], 16) for k in (1, 3, 5)]
    rec = np.zeros(len(tris), dtype=[("v", "<f4", 9), ("m", "u1", 4)])
    rec["v"], rec["m"] = tris, (0, *rgb)
    return rec


def adjust_to_100mm(solids):
    """Move the servo groups inwards and narrow the plate between them."""
    o1x, o2x = centre(solids[3])[0], centre(solids[4])[0]
    x_l, x_r = o1x + 25.0, o2x - 25.0      # just inside the servo pockets
    out = [t.copy() for t in solids]
    for i in LEFT_GROUP:
        out[i].reshape(-1, 3)[:, 0] += SHIFT
    for i in RIGHT_GROUP:
        out[i].reshape(-1, 3)[:, 0] -= SHIFT
    p = out[0].reshape(-1, 3)
    p[:, 0] += np.interp(p[:, 0], [x_l, x_r], [SHIFT, -SHIFT])
    return out


def firmware_angles(py):
    return int(round(np.interp(py, CAL_PY, CAL_L))), int(round(np.interp(py, CAL_PY, CAL_R)))


def heights():
    out, cur = [], KEYS[0][0]
    for target, dur in KEYS:
        n = int(round(dur * FPS))
        for i in range(n):
            u = (i + 1) / n
            u = u * u * (3 - 2 * u)  # smooth start and stop
            out.append(cur + (target - cur) * u)
        cur = target
    return out


def text(cr, x, y, s, size, colour=INK, bold=False, align="left"):
    cr.select_font_face("DejaVu Sans", cairo.FONT_SLANT_NORMAL,
                        cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
    cr.set_font_size(size)
    w = cr.text_extents(s)[4]
    cr.set_source_rgb(*colour)
    cr.move_to(x - {"left": 0, "center": w / 2, "right": w}[align], y)
    cr.show_text(s)


def compose(view, py, th1, th2, o1, o2, a, b, p):
    sl, sr = firmware_angles(py)
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    data = np.ndarray((H, surf.get_stride() // 4, 4), np.uint8, surf.get_data())
    data[:, :, 0], data[:, :, 1], data[:, :, 2] = 249, 247, 246
    data[:, :VW, 0], data[:, :VW, 1], data[:, :VW, 2] = view[:, :, 2], view[:, :, 1], view[:, :, 0]
    surf.mark_dirty()
    cr = cairo.Context(surf)
    text(cr, 28, 40, "Five-bar parallel robot · inverse kinematics", 20, INK, True)
    text(cr, 28, 62, "Team CAD assembly (100 mm servo spacing), joints moved by the IK solution", 12, INK2)
    px = VW + 20
    text(cr, px, 118, "End-effector height Py", 13, INK2)
    text(cr, px, 164, f"{py:5.1f} mm", 40, INK, True)
    text(cr, px, 192, f"IK link angles   θ1 = {th1:5.1f}°   θ2 = {th2:5.1f}°", 13, INK2)
    text(cr, px, 212, f"Firmware servo command   L = {sl}°   R = {sr}°", 13, INK2)

    # 2D kinematic sketch (y down, like the robot)
    cx, cy, sc = px + 160, 268, 0.95
    mid = (o1 + o2) / 2
    def m(q):
        return cx + (q[0] - mid[0]) * sc, cy + (q[1] - mid[1]) * sc
    cr.set_source_rgb(*GRID); cr.set_line_width(1)
    for v in (80, 120):
        y = m(mid + np.array([0, v]))[1]
        cr.set_dash([4, 4]); cr.move_to(px + 10, y); cr.line_to(W - 20, y); cr.stroke(); cr.set_dash([])
        text(cr, W - 20, y - 4, f"{v} mm", 10, INK2, align="right")
    cr.set_line_cap(cairo.LINE_CAP_ROUND)
    cr.set_source_rgb(*INK2); cr.set_line_width(3)
    cr.move_to(*m(o1)); cr.line_to(*m(o2)); cr.stroke()
    cr.set_source_rgb(*BLUE); cr.set_line_width(4)
    cr.move_to(*m(o1)); cr.line_to(*m(a)); cr.stroke()
    cr.move_to(*m(o2)); cr.line_to(*m(b)); cr.stroke()
    cr.set_source_rgb(*ORANGE)
    cr.move_to(*m(a)); cr.line_to(*m(p)); cr.line_to(*m(b)); cr.stroke()
    for q, col in ((o1, INK), (o2, INK), (a, INK), (b, INK), (p, (0.85, 0.2, 0.2))):
        cr.set_source_rgb(*col); cr.arc(*m(q), 4.5, 0, 2 * math.pi); cr.fill()
    text(cr, px + 10, 470, "Blue: driven links (100 mm)", 11, INK2)
    text(cr, px + 10, 488, "Orange: passive links (150 mm)", 11, INK2)
    surf.flush()
    return data[:, :W, [2, 1, 0]].copy()


def main():
    raw = load_solids()
    a0, b0, p0 = centre(raw[11])[:2], centre(raw[9])[:2], centre(raw[10])[:2]   # CAD joints
    solids = adjust_to_100mm(raw)
    o1, o2 = centre(solids[3])[:2], centre(solids[4])[:2]     # servo axes, now 100 mm apart
    a0s, b0s = a0 + [SHIFT, 0], b0 - [SHIFT, 0]                # driven-link joints after the shift
    base = (o1 + o2) / 2
    th_a0 = math.atan2(*(a0s - o1)[::-1])
    th_b0 = math.atan2(*(b0s - o2)[::-1])
    print(f"servo spacing {np.linalg.norm(o2 - o1):.1f} mm, links "
          f"{np.linalg.norm(a0s - o1):.1f} / {np.linalg.norm(p0 - a0):.1f} mm")

    tmp = Path(tempfile.mkdtemp())
    static = [records(solids[i], col) for i, (role, col) in ROLES.items() if role == "static"]
    with open(tmp / "mesh.bin", "wb") as f:
        rec = np.concatenate(static)
        f.write(struct.pack("i", len(rec)))
        f.write(rec.tobytes())

    target = np.array([45.0, 62.0, 20.0])
    dist, elev = 410.0, math.radians(16)
    rows, frames = [], []
    pys = heights()
    with open(tmp / "extra.bin", "wb") as f:
        for i, py in enumerate(pys):
            p = base + np.array([0.0, py])
            a = circle_hit(o1, L_DRIVE, p, L_PASSIVE, lambda u, v: u if u[0] < v[0] else v)
            b = circle_hit(o2, L_DRIVE, p, L_PASSIVE, lambda u, v: u if u[0] > v[0] else v)
            th_a = math.atan2(*(a - o1)[::-1])
            th_b = math.atan2(*(b - o2)[::-1])
            moved = []
            for idx, (role, col) in ROLES.items():
                t = solids[idx]
                if role == "left":
                    t = rigid(t, o1, th_a - th_a0, (0, 0))
                elif role == "right":
                    t = rigid(t, o2, th_b - th_b0, (0, 0))
                elif role == "pleft":
                    ang = math.atan2(*(p - a)[::-1]) - math.atan2(*(p0 - a0)[::-1])
                    t = rigid(t, a0, ang, a - a0)
                elif role == "pright":
                    ang = math.atan2(*(p - b)[::-1]) - math.atan2(*(p0 - b0)[::-1])
                    t = rigid(t, b0, ang, b - b0)
                elif role == "tip":
                    t = rigid(t, p0, 0.0, p - p0)
                else:
                    continue
                moved.append(records(t, col))
            rec = np.concatenate(moved)
            f.write(struct.pack("i", len(rec)))
            f.write(rec.tobytes())
            yaw = math.radians(-22 + 30 * i / len(pys))  # slow orbit in front of the plate
            eye = target + dist * np.array([math.cos(elev) * math.sin(yaw), -math.sin(elev),
                                            math.cos(elev) * math.cos(yaw)])
            rows.append(f"0 0 {eye[0]:.3f} {eye[1]:.3f} {eye[2]:.3f} "
                        f"{target[0]:.3f} {target[1]:.3f} {target[2]:.3f}")
            # joint angles measured from the base line, like the IK code
            frames.append((py, math.degrees(th_a), math.degrees(th_b), a, b, p))
    (tmp / "frames.txt").write_text("\n".join(rows) + "\n")

    ren = subprocess.Popen([str(RENDER), str(tmp / "mesh.bin"), str(VW), str(H),
                            str(tmp / "frames.txt"), str(tmp / "extra.bin")], stdout=subprocess.PIPE)
    out_tmp = OUT_MP4.with_name("_tmp_five_bar.mp4")
    enc = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset",
         "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
         str(out_tmp)], stdin=subprocess.PIPE)
    for py, th1, th2, a, b, p in frames:
        view = np.frombuffer(ren.stdout.read(VW * H * 3), np.uint8).reshape(H, VW, 3)
        enc.stdin.write(compose(view, py, th1, th2, o1, o2, a, b, p).tobytes())
    enc.stdin.close()
    if enc.wait() != 0 or ren.wait() != 0:
        raise SystemExit("rendering failed")
    out_tmp.replace(OUT_MP4)
    subprocess.run(
        ["ffmpeg", "-y", "-loglevel", "error", "-i", str(OUT_MP4), "-vf",
         "fps=12,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];"
         "[b][p]paletteuse=dither=bayer:bayer_scale=4", str(OUT_GIF)], check=True)
    print(f"Saved {OUT_MP4.relative_to(ROOT)} and {OUT_GIF.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
