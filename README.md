# Five-Bar Parallel Robot

**MATLAB · Arduino · Inverse Kinematics · Motion Control**

A 2-DOF planar parallel manipulator developed as a team project for MEE312 – Mechanism Design II at İzmir Kâtip Çelebi University.

**Project development:** March–May 2026 · **Academic year:** 2025–2026 · **GitHub publication:** November 2026

<p align="center">
  <img src="media/robot-prototype.jpeg" width="45%" alt="Physical robot prototype">
  <img src="media/matlab-control-interface.jpeg" width="45%" alt="MATLAB control interface">
</p>

![3D animation of the five-bar robot moved by inverse kinematics](media/five-bar-animation.gif)

*The team CAD assembly moved by the inverse-kinematics solution through the firmware's height commands (80 → 120 → 100 → 80 mm). The animation uses the CAD dimensions, where the servo axes are 120 mm apart; the project code uses 100 mm.*

## My contribution

**Control System Development**

- MATLAB App Designer interface and inverse kinematics visualization
- MATLAB–Arduino serial communication
- Servo calibration, linear interpolation and incremental motion

The mechanical design, CAD and FEA were team work.

## Mechanism and control

![Five-bar mechanism schematic](media/fivebar-mechanism.svg)

Two base-mounted servos drive the active links; two passive links meet at the end effector.

```mermaid
flowchart LR
    A[MATLAB GUI] --> B[Arduino]
    A --> C[IK visualization]
    B --> D[Servo calibration]
    D --> E[Five-bar robot]
```

| Specification | Value |
| --- | --- |
| Mechanism | 2-DOF five-bar |
| Actuators | 2 × MG995 |
| Motor spacing / drive / passive links | 100 / 100 / 150 mm |
| Vertical command range | 80–120 mm |
| Design payload | 50 g |

## Calibration vs. inverse kinematics

The firmware moves the robot with servo angles that were calibrated by hand on the real robot. Comparing them with the angles predicted by inverse kinematics:

![Calibration table vs. inverse kinematics](media/calibration-vs-ik.png)

| Py (mm) | IK angle change | Calibrated | Height reached with calibrated angles |
| --- | --- | --- | --- |
| 105 | 7.0° | 5° | 98.0 mm (−7.0 mm) |
| 115 | 9.9° | 10° | 115.4 mm (+0.4 mm) |
| 120 | 11.4° | 12° | 122.2 mm (+2.2 mm) |

At 115 and 120 mm the hand calibration matches the model within about half a degree, which supports the kinematic model. The 105 mm point is 2° low. With roughly 3.5 mm of travel per servo degree, the 1° command resolution sets the limit on how finely the height can be positioned. Details in the [control notes](docs/control-implementation.md).

## Project gallery

<p align="center">
  <img src="media/robot-cad-assembly.jpeg" width="45%" alt="Team CAD assembly">
  <img src="media/ansys-total-deformation.jpeg" width="45%" alt="Team ANSYS deformation analysis">
</p>

[More project images](media/) · [Electronics](media/electronic-control-circuit.jpeg)

## Repository

| Folder | Contents |
| --- | --- |
| [control/](control/) | Original MATLAB apps, archived parameters and reconstructed offline simulation |
| [software/](software/) | Arduino firmware (`fivebar_servo_control`) |
| [cad/](cad/) | STEP and Inventor mechanical models |
| [media/](media/) | Prototype, GUI and FEA images |
| [docs/](docs/) | Technical notes |
| [tools/](tools/) | Animation and calibration analysis scripts |

## Quick start

1. **Firmware:** upload `software/fivebar_servo_control/fivebar_servo_control.ino` to an Arduino Uno (servos on pins 9 and 10, external servo supply with a common ground).
2. **Control:** open `control/archive/v2/denem2.mlapp` in MATLAB. It connects to COM7 and sends `HOME` at startup, so set your own port first.
3. **Simulation only:** add `control/reconstructed` to the MATLAB path and run `fivebar_demo`; it never talks to hardware.

[Control implementation notes](docs/control-implementation.md) · [File inventory](FILE_INVENTORY.md)

## Reference

[F. C. Can, Arduino Based Planar Two DoF Robot Manipulator (2018)](https://doi.org/10.17265/2159-5275/2018.03.002)

