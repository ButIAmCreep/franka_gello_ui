"""Topic identities for a future dual-FR3/Franka-Hand recording profile.

This defines preflight only; it does not create publishers or start recording.
The accepted-command stream must contain real driver-accepted actions, never
raw targets or repeated fabricated commands. Its event rate is not a sample rate.
"""
from collections.abc import Mapping, Sequence

REQUIRED_STREAMS = {
    '/left/franka/joint_states': 'sensor_msgs/msg/JointState',
    '/right/franka/joint_states': 'sensor_msgs/msg/JointState',
    '/teleop/validated_arm_commands': 'sensor_msgs/msg/JointState',
    '/teleop/arm_command_status': 'teleop_interfaces/msg/ArmCommandStatus',
    '/right/franka_gripper/joint_states': 'sensor_msgs/msg/JointState',
    '/teleop/franka_hand/right/accepted_command': 'sensor_msgs/msg/JointState',
    '/teleop/franka_hand/right/accepted_event': 'std_msgs/msg/String',
    '/teleop/franka_hand/right/measured_width': 'sensor_msgs/msg/JointState',
    '/teleop/franka_hand/right/engaged': 'sensor_msgs/msg/JointState',
    '/teleop/franka_hand/right/result_event': 'std_msgs/msg/String',
    '/right/franka_gripper/move/_action/status': 'action_msgs/msg/GoalStatusArray',
    '/cam0/color/image_raw': 'sensor_msgs/msg/Image',
    '/cam0/depth/image_raw': 'sensor_msgs/msg/Image',
    '/cam1/color/image_raw': 'sensor_msgs/msg/Image',
    '/cam2/color/image_raw': 'sensor_msgs/msg/Image',
    '/cam0/color/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/cam0/depth/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/cam1/color/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/cam2/color/camera_info': 'sensor_msgs/msg/CameraInfo',
}


def validate_topics(available: Mapping[str, Sequence[str]]) -> tuple[str, ...]:
    failures = []
    for topic, expected in REQUIRED_STREAMS.items():
        seen = available.get(topic, ())
        if not seen:
            failures.append(f'{topic}: missing')
        elif expected not in seen:
            failures.append(f'{topic}: expected {expected}, got {list(seen)}')
    return tuple(failures)
