# RX200 model sources

`rx200.urdf` is a standalone expansion of the official
[Interbotix RX200 xacro](https://github.com/Interbotix/interbotix_ros_manipulators/blob/main/interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/rx200.urdf.xacro),
downloaded November 30, 2026. It uses robot_name=rx200, base_link_frame=base_link,
show_gripper_bar=true, show_gripper_fingers=true, show_ar_tag=false,
use_world_frame=false, load_gazebo_configs=false, and no external URDF.
Xacro arguments/expressions and conditional blocks were expanded to plain XML;
joint transforms, axes, limits, inertials, transmissions, and mesh paths remain.
`motor_config.yaml` comes from the same repository's
`interbotix_ros_xsarms/interbotix_xsarm_control/config/rx200.yaml`.
The upstream BSD 3-Clause license is retained in `LICENSE`.

`rx200_preview.urdf` has identical joints and link names. Its visuals are
schematic boxes for this project's primitive renderer; mesh visuals and
collision elements were removed. Do not use these boxes for collision checking,
payload calculations, or physical dimensions. The original mesh URDF requires
the installed `interbotix_xsarm_descriptions` package for its package:// STL paths.
Meshes are not bundled. The continuous `gripper` joint is the servo rotation;
`left_finger` and `right_finger` are measured linear positions in meters.
The project FK engine ignores mimic, so the bridge mirrors left_finger only if
the driver omits right_finger. Arm commands exclude gripper/fingers.

The document's proposed
[trossen_arm_description](https://github.com/TrossenRobotics/trossen_arm_description/tree/main/urdf)
contains wxai, stationary_ai and mobile_ai models, rather than RX200. Use the
Interbotix source above for the ReactorX-200.

The [ROB380 tutorial](https://github.com/tianyiy-tim/rx200-rob380) describes ROS 2
Humble setup. The command envelope follows the official
[Interbotix message definitions](https://docs.trossenrobotics.com/interbotix_xsarms_docs/ros_interface/ros1/overview/xs_msgs.html):
`JointTrajectoryCommand {cmd_type: "group", name: "arm", traj: JointTrajectory}`.
The arm group order in the upstream motor configuration is waist, shoulder,
elbow, wrist_angle, wrist_rotate. Verify that the installed driver uses this
group and position operating mode before enabling commands.

SHA-256 of downloaded upstream inputs:

```text
fddc3a9b7750da660b7db4d2a24c6b8b9f7bbb2b4102e4abb24a152e4f310a38  rx200.urdf.xacro
8c02fa81b84cae1e7a90f4cbb8076b318e3a48748a88f9f81fd049dd447ff050  rx200.yaml
```
