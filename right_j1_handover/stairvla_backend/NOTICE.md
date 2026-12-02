# StairVLA teleoperation code

`vr_mapping.py`, `kinematics.py` and the PiPER-X URDF are from [StairVLA](https://github.com/Dicomsky/StairVLA/tree/c128495cf8c9882734d2d8e21ed7db3435d96920/examples/PiperX) at commit `c128495cf8c9882734d2d8e21ed7db3435d96920` and are included with its [original license](LICENSE).

`../stairvla_follow.py` adapts the grip-follow and local IK methods from StairVLA's `vr_teleop.py` to the workbench's Quest input, ROS driver and recording.
