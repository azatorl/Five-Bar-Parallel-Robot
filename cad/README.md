# Mechanical design

Team CAD model of the robot.

- `five-bar-robot-assembly.step`: full assembly in STEP format, opens in any CAD program.
- `inventor/`: native Autodesk Inventor assembly (`Assembly4.iam`) and parts. Inventor may ask to resolve file paths when the project is opened on another computer.

The STEP model has its servo axes 120 mm apart, while the built robot and its code use 100 mm. The animation script (`tools/make_animation.py`) moves the servo groups 10 mm inwards to match the robot.
