"""Write truthful per-topic statistics from rosbag metadata and validation."""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any
import yaml


def write_channel_stats(bag_dir: Path, report: dict[str, Any], failures: tuple[str, ...]) -> Path:
    root = Path(bag_dir)
    info = yaml.safe_load((root / 'metadata.yaml').read_text(encoding='utf-8'))['rosbag2_bagfile_information']
    streams = report.get('streams') or {}
    channels = {}
    for entry in info['topics_with_message_count']:
        topic = entry['topic_metadata']
        name = str(topic['name'])
        if name in channels:
            raise ValueError(f'duplicate topic in rosbag metadata: {name}')
        count = int(entry['message_count'])
        if count < 0:
            raise ValueError(f'negative message count: {name}')
        measured = streams.get(name) or {}
        if measured and int(measured['message_count']) != count:
            raise ValueError(f'validation and rosbag message counts differ: {name}')
        timing = measured.get('source_full_timing') or {}
        time_count = int(timing.get('timestamp_count', 0))
        first_source = measured.get('first_source_header_ns')
        last_source = measured.get('last_source_header_ns')
        rate = timing.get('frequency_hz') if time_count >= 2 else None
        null_reasons = {'dropped_count': 'no device sequence numbers or drop counters were validated'}
        if first_source is None or last_source is None:
            null_reasons['source_time_ns'] = 'source timestamps not inspected or unavailable'
        if rate is None:
            null_reasons['observed_rate_hz'] = 'fewer than two inspected source timestamps'
        if measured.get('first_bag_time_ns') is None or measured.get('last_bag_time_ns') is None:
            null_reasons['receive_time_ns'] = 'receive timestamps not inspected or unavailable'
        channels[name] = {
            'type': str(topic['type']),
            'message_count': count,
            'image_metadata': measured.get('image_metadata'),
            'camera_info': measured.get('camera_info'),
            'video': measured.get('video'),
            'first_capture_time_ns': first_source,
            'last_capture_time_ns': last_source,
            'first_receive_time_ns': measured.get('first_bag_time_ns'),
            'last_receive_time_ns': measured.get('last_bag_time_ns'),
            'observed_rate_hz': rate,
            'max_source_gap_ms': timing.get('max_internal_gap_ms'),
            'nonmonotonic_source_count': timing.get('nonmonotonic_count') if measured else None,
            'dropped_count': None,
            'errors': [failure for failure in failures if failure.startswith(name + ':')],
            'null_reasons': null_reasons,
        }
    payload = {'schema_version': 1, 'channels': channels,
               'recording_errors': list(failures),
               'time_policy': 'source header when present; bag receive time'}
    destination = root / 'channel_stats.json'
    temporary = root / '.channel_stats.json.tmp'
    with temporary.open('w', encoding='utf-8') as stream:
        json.dump(payload, stream, ensure_ascii=False, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, destination)
    return destination
