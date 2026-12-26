# Control implementation

How a height command travels from the MATLAB interface to the servos.

## Command path

1. **MATLAB GUI (App Designer v2).** The user enters a target height Py. The GUI keeps Px at 50 mm, rounds Py to a whole number and limits it to 80–120 mm.
2. **Inverse kinematics.** The GUI solves the two two-link chains with the law of cosines (outward elbows) and draws the resulting linkage with its four joint angles.
3. **Serial command.** The Move button sends `Y:<Py>` over serial (9600 baud).
4. **Arduino firmware.** The sketch interpolates the two servo angles from a four-point calibration table measured on the robot, rounds them to whole degrees, applies angle limits and moves both servos 1° every 20 ms until they reach the target.

### Example

For Py = 110 mm the neighbouring calibration points are 105 mm (95°, 85°) and 115 mm (100°, 80°). Halfway between them the firmware commands 98° and 83° (after rounding).

## Serial commands

| Command | Action |
| --- | --- |
| `HOME` | Move to the home position, Py = 80 mm |
| `Y:100` | Move the end effector to Py = 100 mm (80–120 mm) |
| `A:95,85` | Set the left and right servo angles directly (within the limits) |

## Calibration table vs. inverse kinematics

The calibration angles in the firmware were found by hand on the robot. [`tools/calibration_vs_ik.py`](../tools/calibration_vs_ik.py) compares them with the angles that inverse kinematics predicts for the project geometry (servo axes 100 mm apart, links 100 / 150 mm):

| Py (mm) | IK angle change | Calibrated | Height reached with calibrated angles |
| --- | --- | --- | --- |
| 105 | 7.0° | 5° | 98.0 mm (−7.0 mm) |
| 115 | 9.9° | 10° | 115.4 mm (+0.4 mm) |
| 120 | 11.4° | 12° | 122.2 mm (+2.2 mm) |

At 115 and 120 mm the hand calibration agrees with the model within about half a degree. At 105 mm it is 2° lower. One degree of servo rotation moves the end effector by roughly 3.5 mm in this range, so the 1° resolution of the servo commands limits how finely the height can be set.

## Reconstructed simulation

`control/reconstructed/` holds a clean MATLAB version of the inverse-kinematics solver, a drawing helper, a regression test (`test_fivebarIK.m`) and an offline app (`fivebar_demo.m`) that never sends hardware commands. Every whole-millimetre target in the 25–50 mm × 80–120 mm design rectangle satisfies the four link-length constraints to within 1e-9 mm.

## Known limitations

- Position control is open loop: the firmware tracks the commanded servo angles, not the measured joint angles.
- The firmware starts with its stored angles equal to the home values, so the first `HOME` move may not write to the servos; an explicit write in `setup()` would fix this.
- `toFloat()` returns 0 for malformed input, which the firmware then clamps to the nearest limit instead of rejecting the command.
- The Send button in GUI v2 has no callback; the Move button sends the command.

## Hardware

Arduino Uno, two MG995 servos on pins 9 and 10, and an external 5–6 V supply for the servos with a common ground.
