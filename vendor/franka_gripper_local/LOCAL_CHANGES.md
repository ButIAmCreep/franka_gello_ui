# Local Franka Hand driver candidate

Copied from the local Franka ROS 2 `franka_gripper` 2.0.2 source installed
in `/opt/vendor_ws/src/franka_ros2/franka_gripper`. It is Apache-2.0 licensed.
The stop service has a separate mutually exclusive callback group and the
executable uses a two-thread executor, allowing real state reads while a stop
request waits. A failed read no longer publishes the previous width with a
new timestamp. Motion commands and their limits are unchanged.

This candidate must be built and validated under supervision before replacing
the installed runtime driver. The existing startup script does not select it.
