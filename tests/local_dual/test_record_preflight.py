from pathlib import Path
import pytest
from teleop_runtime.local_dual.record_preflight import missing_or_stale, validate_output_dir


def test_stale_topic_is_rejected_and_event_topic_is_not_required_periodic():
    now=10.0
    failures=missing_or_stale({'/camera':9.0, '/state':9.9}, ['/camera','/state'], now, 0.5)
    assert failures == ('/camera: stale',)
    assert missing_or_stale({}, ['/camera'], now, 0.5) == ('/camera: no message',)


def test_future_and_invalid_time_are_rejected():
    assert missing_or_stale({'/camera':11.0}, ['/camera'], 10.0, 0.5) == ('/camera: stale',)
    with pytest.raises(ValueError):
        missing_or_stale({}, [], 10.0, -1.0)


def test_output_path_must_be_outside_repository(tmp_path):
    root=tmp_path/'repo';root.mkdir()
    assert validate_output_dir(tmp_path/'data',root) == tmp_path/'data'
    with pytest.raises(ValueError): validate_output_dir(root/'data',root)


def test_event_topics_are_not_required_to_update_periodically():
    from teleop_runtime.local_dual.record_raw import EVENT_TOPICS, PERIODIC_TOPICS
    assert '/teleop/franka_hand/right/accepted_command' in EVENT_TOPICS
    assert '/right/franka_gripper/move/_action/status' in EVENT_TOPICS
    assert EVENT_TOPICS.isdisjoint(PERIODIC_TOPICS)
