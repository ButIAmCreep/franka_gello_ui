import json
from collections import defaultdict
from types import SimpleNamespace

import pytest
from teleop_data_collector.bag_validation import (
    _classify_franka_hand_unmatched_results, _inspect_message_content,
)
from teleop_data_collector.collector_contract import FRANKA_HAND_RESULT_EVENT_TOPIC


def test_only_proven_pre_recording_acceptance_is_a_boundary():
    before, missing = _classify_franka_hand_unmatched_results(
        {'before', 'inside', 'legacy'}, {'before': 99, 'inside': 100}, 100)
    assert before == {'before'}
    assert missing == {'inside', 'legacy'}


def test_result_records_accepted_time_and_still_reports_driver_failure():
    event = {'goal_id': 'g1', 'succeeded': False, 'cancelled': False,
             'accepted_ros_ns': 90, 'result_ros_ns': 110}
    counters = {'franka_hand_result_goal_ids': set(), 'franka_hand_failed_goal_ids': set()}
    _inspect_message_content(FRANKA_HAND_RESULT_EVENT_TOPIC,
        SimpleNamespace(data=json.dumps(event)), 110, None, defaultdict(), counters)
    assert counters['franka_hand_result_accepted_times'] == {'g1': 90}
    assert counters['franka_hand_failed_goal_ids'] == {'g1'}


def test_result_rejects_acceptance_after_completion():
    event = {'goal_id': 'g1', 'succeeded': True, 'accepted_ros_ns': 111, 'result_ros_ns': 110}
    with pytest.raises(ValueError, match='invalid accepted action timestamp'):
        _inspect_message_content(FRANKA_HAND_RESULT_EVENT_TOPIC,
            SimpleNamespace(data=json.dumps(event)), 110, None, defaultdict(), defaultdict(set))
