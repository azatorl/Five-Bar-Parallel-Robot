# Five-Bar Parallel Robot

A 2-DOF planar parallel robot that positions its end effector with closed-form inverse kinematics, a MATLAB control interface and calibrated Arduino servo control.

**MEE312 Mechanism Design II · İzmir Kâtip Çelebi University · Team project, March–May 2026**

<p align="center">
  <img src="media/robot-hero.jpg" width="560" alt="3D-printed five-bar parallel robot with two MG995 servos">
</p>

`MATLAB App Designer` · `Inverse kinematics` · `Arduino` · `MG995 servos` · `Autodesk Inventor` · `ANSYS`

## Highlights

- **Closed-form inverse kinematics** for the five-bar linkage, drawn live in a MATLAB App Designer interface
- **Serial protocol** between MATLAB and Arduino (`HOME`, `Y:<mm>`, `A:<left>,<right>`)
- **Calibrated servo control**: a measured calibration table with linear interpolation and smooth 1°-per-20 ms motion
- **Model check**: the hand calibration matches the kinematic model within 0.4–2.2 mm at 115–120 mm
- **3D animation** of the CAD assembly driven by the inverse-kinematics solution

## My contribution

I developed the control system:

- MATLAB App Designer interface and inverse-kinematics visualisation
- MATLAB–Arduino serial communication
- Servo calibration, linear interpolation and incremental motion

The mechanical design, CAD model and FEA were team work.

## Demo

![3D animation of the five-bar robot moved by inverse kinematics](media/five-bar-animation.gif)

*The team CAD assembly moved by the inverse-kinematics solution through the firmware's height commands (80 → 120 → 100 → 80 mm). The panel shows the IK link angles and the servo angles the firmware sends for each height.*

## How it works

### 1. System overview

![System pipeline](media/system-pipeline.png)

The user enters a target height in the MATLAB app. MATLAB solves the inverse kinematics, draws the linkage and sends the height to the Arduino over USB serial. The Arduino converts the height into two servo angles and moves both servos together. Position control is open loop: there is no sensor on the joints, so the servo angles define the pose.

### 2. Inverse kinematics

![Inverse kinematics geometry](media/kinematics.png)

The robot is two two-link chains that share the end effector P. For each chain, the distance from its servo axis to P gives the elbow angle through the law of cosines, and adding it to the direction of P gives the driven-link angle. The outward-elbow branch is used on both sides. The interface keeps Px at 50 mm (centred between the servos) and moves Py between 80 and 120 mm.

### 3. Servo calibration

The Arduino does not solve the kinematics itself. Instead, it uses a four-point table of servo angles that was measured on the robot:

| Py (mm) | 80 | 105 | 115 | 120 |
| --- | --- | --- | --- | --- |
| Left servo | 90° | 95° | 100° | 102° |
| Right servo | 90° | 85° | 80° | 78° |

For a height between two points it interpolates linearly, rounds to whole degrees and moves both servos 1° every 20 ms until they arrive. For example, Py = 110 mm gives 98° and 83°.

### 4. Wiring

![Wiring diagram](media/wiring.png)

## Results: calibration vs. inverse kinematics

How well does the hand calibration agree with the kinematic model? [`tools/calibration_vs_ik.py`](tools/calibration_vs_ik.py) compares the measured angles with the IK prediction and computes the height each calibrated pose reaches:

![Calibration table vs. inverse kinematics](media/calibration-vs-ik.png)

| Py (mm) | IK angle change | Calibrated | Height reached | Error |
| --- | --- | --- | --- | --- |
| 105 | 7.0° | 5° | 98.0 mm | −7.0 mm |
| 115 | 9.9° | 10° | 115.4 mm | +0.4 mm |
| 120 | 11.4° | 12° | 122.2 mm | +2.2 mm |

- At 115 and 120 mm the calibration matches the model within about half a degree, which supports the kinematic model.
- The 105 mm point is 2° low; recalibrating it would remove most of the error.
- One servo degree moves the end effector about 3.5 mm in this range, so the 1° command resolution limits how finely the height can be set.

## Control interface

<p align="center">
  <img src="media/matlab-control-interface.jpeg" width="620" alt="MATLAB App Designer control interface at the home position">
</p>

The app shows the linkage, the four joint angles and the target height. **Move** sends the target, **Home** returns to Py = 80 mm. The firmware also accepts commands typed in the Arduino serial monitor (9600 baud):

| Command | Action |
| --- | --- |
| `HOME` | Move to the home position, Py = 80 mm |
| `Y:100` | Move the end effector to Py = 100 mm (80–120 mm) |
| `A:95,85` | Set the left and right servo angles directly (within limits) |

## Specifications

| | |
| --- | --- |
| Mechanism | 2-DOF planar five-bar linkage |
| Actuators | 2 × MG995 servos |
| Servo spacing | 100 mm |
| Driven / passive links | 100 / 150 mm |
| Vertical range | 80–120 mm |
| Design payload | 50 g |
| Controller | Arduino Uno, 9600 baud serial |

## Mechanical design and analysis (team work)

<p align="center">
  <img src="media/robot-cad-assembly.jpeg" width="48%" alt="CAD assembly in Autodesk Inventor">
  <img src="media/robot-prototype-front-view.jpeg" width="28%" alt="Prototype front and back views">
</p>
<p align="center">
  <img src="media/ansys-total-deformation.jpeg" width="30%" alt="ANSYS total deformation">
  <img src="media/ansys-equivalent-elastic-strain.jpeg" width="30%" alt="ANSYS equivalent elastic strain">
</p>

The frame and links were 3D-printed. The ANSYS results show the total deformation and equivalent elastic strain of the linkage. CAD files are in [`cad/`](cad/).

## Repository structure

```
├── software/fivebar_servo_control/   Arduino firmware
├── control/
│   ├── archive/        Original MATLAB App Designer apps (v1, v2)
│   └── reconstructed/  Offline IK solver, drawing helper, test and simulation app
├── cad/                STEP assembly and Autodesk Inventor parts
├── tools/              Animation, diagram and calibration analysis scripts
├── docs/               Control implementation notes
└── media/              Photos, diagrams, plots and animation
```

## Getting started

1. **Firmware:** upload `software/fivebar_servo_control/fivebar_servo_control.ino` to an Arduino Uno. Connect the servos to D9 and D10 and power them from a separate 5 V supply with a common ground.
2. **Control:** open `control/archive/v2/denem2.mlapp` in MATLAB. It connects to COM7 and sends `HOME` at startup, so set your own port first.
3. **Simulation only:** add `control/reconstructed` to the MATLAB path and run `fivebar_demo`; it never talks to hardware.
4. **Figures:** `python tools/calibration_vs_ik.py`, `python tools/make_diagrams.py` and `python tools/make_animation.py` rebuild the plots, diagrams and animation.

More detail in the [control implementation notes](docs/control-implementation.md).

## Limitations and future work

- **Open loop:** adding joint feedback (potentiometers or encoders on the servo axes) would allow closed-loop position control.
- **Vertical axis only:** Px is fixed at 50 mm; the IK solver already supports the full 2D workspace, so the interface and firmware could be extended to move in x as well.
- **Calibration:** more calibration points, or solving the IK on the Arduino with a measured servo offset, would remove the 105 mm error and the interpolation steps.
- **Input checking:** the firmware turns a malformed number into 0 and clamps it; it should reject the command instead.

## Reference

F. C. Can, [Arduino Based Planar Two DoF Robot Manipulator](https://doi.org/10.17265/2159-5275/2018.03.002) (2018).
