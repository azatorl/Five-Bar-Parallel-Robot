# Original MATLAB applications

The MATLAB App Designer apps used to control the robot, with text exports of their source code.

- **v1** (`fivebar_gui.mlapp`): first version, with an earlier serial protocol.
- **v2** (`fivebar_gui_v2.mlapp`): final version used with the firmware in `software/fivebar_servo_control/`. It connects to COM7 and sends `HOME` when it starts, so change the port or disconnect the robot before opening it on another computer.
- `fivebar_parameters.mat`: workspace saved during the project.

For an offline simulation without hardware, use `control/reconstructed/fivebar_demo.m`.
