import json
import pytest
import yaml
from teleop_data_collector.channel_stats import write_channel_stats


def metadata(root):
    topics = [('/arm', 'sensor_msgs/msg/JointState', 3), ('/tf_static', 'tf2_msgs/msg/TFMessage', 1)]
    (root / 'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'topics_with_message_count': [{'topic_metadata': {'name': n, 'type': t}, 'message_count': c}
                                      for n, t, c in topics]}}))


def test_stats_include_uninspected_topics_without_inventing_data(tmp_path):
    metadata(tmp_path)
    streams={'/arm': {'message_count': 3, 'first_source_header_ns': 10, 'last_source_header_ns': 30,
        'first_bag_time_ns': 12, 'last_bag_time_ns': 32,
        'source_full_timing': {'timestamp_count': 3, 'frequency_hz': 100.,
                               'max_internal_gap_ms': 10., 'nonmonotonic_count': 0}}}
    path=write_channel_stats(tmp_path, {'streams': streams}, ('/arm: gap',))
    payload=json.loads(path.read_text()); arm=payload['channels']['/arm']; tf=payload['channels']['/tf_static']
    assert arm['message_count']==3 and arm['observed_rate_hz']==100 and arm['errors']==['/arm: gap']
    assert arm['dropped_count'] is None and 'dropped_count' in arm['null_reasons']
    assert tf['message_count']==1 and tf['observed_rate_hz'] is None and tf['first_capture_time_ns'] is None
    assert 'receive_time_ns' in tf['null_reasons']


def test_inconsistent_counts_fail_without_creating_stats(tmp_path):
    metadata(tmp_path)
    with pytest.raises(ValueError, match='counts differ'):
        write_channel_stats(tmp_path, {'streams': {'/arm': {'message_count': 2}}}, ())
    assert not (tmp_path / 'channel_stats.json').exists()
