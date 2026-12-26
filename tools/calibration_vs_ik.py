"""
Compare the firmware's experimental calibration table with inverse kinematics.

The Arduino sketch moves the robot with servo angles that were found by hand
on the real robot for Py = 80, 105, 115 and 120 mm. This script computes the
angle change that the inverse kinematics predicts for the same heights, and
the height that the calibrated angles reach according to forward kinematics.

Geometry from the project code: servo axes 100 mm apart, Px = 50 mm,
driven links 100 mm, passive links 150 mm, y measured downward.

Usage:
    python tools/calibration_vs_ik.py
Requires: numpy, matplotlib
"""

from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
FIG = ROOT / "media" / "calibration-vs-ik.png"
A, B, SPACING, PX = 100.0, 150.0, 100.0, 50.0
# Experimental calibration table from software/fivebar_servo_control
CAL_PY = np.array([80.0, 105.0, 115.0, 120.0])
CAL_LEFT = np.array([90, 95, 100, 102])
CAL_RIGHT = np.array([90, 85, 80, 78])


def chain_angle(ox, py, mode):
    """Driven-link angle (deg) for the chain based at (ox, 0); mode 1 = left, 2 = right."""
    vx, vy = PX - ox, py
    d = np.hypot(vx, vy)
    alpha = np.degrees(np.arccos(np.clip((A * A + d * d - B * B) / (2 * A * d), -1, 1)))
    return np.degrees(np.arctan2(vy, vx)) + (3 - 2 * mode) * alpha


def forward(t1, t2):
    """End-effector position for driven-link angles t1, t2 (deg)."""
    pa = A * np.array([np.cos(np.radians(t1)), np.sin(np.radians(t1))])
    pb = np.array([SPACING, 0]) + A * np.array([np.cos(np.radians(t2)), np.sin(np.radians(t2))])
    d = np.linalg.norm(pb - pa)
    m = (pa + pb) / 2
    h = np.sqrt(B * B - (d / 2) ** 2)
    n = np.array([-(pb - pa)[1], (pb - pa)[0]]) / d
    p1, p2 = m + h * n, m - h * n
    return p1 if p1[1] > p2[1] else p2


def main():
    t1_home, t2_home = chain_angle(0, 80, 1), chain_angle(SPACING, 80, 2)
    py = np.linspace(80, 120, 161)
    ik_left = -(chain_angle(0, py, 1) - t1_home)        # servo +1 deg = link -1 deg
    ik_right = chain_angle(SPACING, py, 2) - t2_home

    print("Py   IK dLeft  Cal dLeft  Diff   Reached Py  Height error")
    for p, l, r in zip(CAL_PY, CAL_LEFT, CAL_RIGHT):
        ik = -(chain_angle(0, p, 1) - t1_home)
        reached = forward(t1_home - (l - 90), t2_home + (90 - r))[1]
        print(f"{p:5.0f} {ik:7.2f} {l - 90:9d} {l - 90 - ik:6.2f} {reached:10.1f} {reached - p:+11.1f} mm")
    assert np.allclose(ik_left, ik_right)  # the two chains are mirror images

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11,
                         "axes.edgecolor": "#cccccc", "axes.labelcolor": "#666666",
                         "xtick.color": "#666666", "ytick.color": "#666666"})
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    ax.plot(py, ik_left, color="#257de0", lw=2)
    ax.plot(CAL_PY, CAL_LEFT - 90, "o", color="#f47230", ms=9, mec="white", mew=2)
    ax.annotate("Inverse kinematics", (92, -(chain_angle(0, 92, 1) - t1_home)),
                xytext=(-6, 12), textcoords="offset points", ha="right", color="#191919")
    ax.annotate("Calibrated on the robot", (105, 5), xytext=(10, -14),
                textcoords="offset points", color="#191919")
    ax.set_xlabel("Commanded height Py (mm)")
    ax.set_ylabel("Servo angle change from home (°)")
    ax.set_xlim(78, 122)
    ax.set_ylim(-0.5, 13.5)
    ax.grid(axis="y", color="#eeeeee")
    ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("Firmware calibration table vs. inverse kinematics", x=0.1, ha="left",
                 fontsize=14, color="#191919")
    fig.savefig(FIG, dpi=150, bbox_inches="tight", facecolor="white")
    print(f"Figure saved to {FIG.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
