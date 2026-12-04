import pytest
from teleop_runtime.local_dual.record_contract import REQUIRED_STREAMS, validate_topics


def test_missing_right_hand_command_fails():
    available={topic: [type_name] for topic, type_name in REQUIRED_STREAMS.items()}
    del available['/teleop/franka_hand/right/accepted_command']
    assert '/teleop/franka_hand/right/accepted_command: missing' in validate_topics(available)


def test_wrong_camera_type_fails():
    available={topic: [type_name] for topic, type_name in REQUIRED_STREAMS.items()}
    available['/cam2/color/image_raw']=['sensor_msgs/msg/CompressedImage']
    assert any('/cam2/color/image_raw: expected' in x for x in validate_topics(available))


def test_complete_correct_types_have_no_preflight_failure():
    assert validate_topics({topic:[type_name] for topic,type_name in REQUIRED_STREAMS.items()}) == ()


def test_hand_driver_result_status_is_required():
    available={topic:[type_name] for topic,type_name in REQUIRED_STREAMS.items()}
    del available['/right/franka_gripper/move/_action/status']
    assert '/right/franka_gripper/move/_action/status: missing' in validate_topics(available)


def test_hand_accepted_event_correlation_is_required():
    available={topic:[type_name] for topic,type_name in REQUIRED_STREAMS.items()}
    del available['/teleop/franka_hand/right/accepted_event']
    assert '/teleop/franka_hand/right/accepted_event: missing' in validate_topics(available)


def test_hand_feedback_width_engagement_and_result_are_required():
    expected = {
        '/teleop/franka_hand/right/measured_width': 'sensor_msgs/msg/JointState',
        '/teleop/franka_hand/right/engaged': 'sensor_msgs/msg/JointState',
        '/teleop/franka_hand/right/result_event': 'std_msgs/msg/String',
    }
    for topic, type_name in expected.items():
        assert REQUIRED_STREAMS.get(topic) == type_name
