"""Write truthful per-topic statistics from rosbag metadata and validation."""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any
import yaml


VIDEO_TOPIC_ROLES = {
    '/devices/orbbec_head/cameras/head/color/image_h264': 'head',
    '/devices/orbbec_left/cameras/wrist_left/color/image_h264': 'wrist_left',
    '/devices/orbbec_right/cameras/wrist_right/color/image_h264': 'wrist_right',
}


def write_channel_stats(
    bag_dir: Path,
    report: dict[str, Any],
    failures: tuple[str, ...],
    *,
    archive_video_status: dict[str, Any] | None = None,
) -> Path:
    root = Path(bag_dir)
    info = yaml.safe_load((root / 'metadata.yaml').read_text(encoding='utf-8'))['rosbag2_bagfile_information']
    streams = report.get('streams') or {}
    camera_metrics = (archive_video_status or {}).get('camera_metrics') or {}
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
        null_reasons = {}
        dropped_frames = None
        encode_errors = None
        decode_errors = None
        role = VIDEO_TOPIC_ROLES.get(name)
        metrics = camera_metrics.get(role) if role else None
        if isinstance(metrics, dict):
            received = metrics.get('received_images')
            encoded = metrics.get('encoded_images')
            if type(received) is int and type(encoded) is int:
                encode_errors = max(0, received - encoded)
                if metrics.get('last_error') and encode_errors == 0:
                    encode_errors = 1
            else:
                null_reasons['encode_errors'] = 'archive video node did not report input/encoded frame counts'
            if type(received) is int:
                # Compare camera inputs to MCAP messages. This reports frames
                # lost before or during archive publication without claiming a
                # hardware sequence counter exists.
                dropped_frames = max(0, received - count)
            else:
                null_reasons['dropped_frames'] = 'archive video node did not report received image count'
        elif role:
            null_reasons['dropped_frames'] = 'archive video node did not report camera frame counts'
            null_reasons['encode_errors'] = 'archive video node did not report encoder error counters'
        else:
            null_reasons['encode_errors'] = 'not an encoded video channel'
            null_reasons['decode_errors'] = 'not an encoded video channel'
        if role:
            null_reasons['decode_errors'] = 'full decode errors are checked by the offline ffprobe audit'
        if dropped_frames is None:
            null_reasons['dropped_count'] = null_reasons.get(
                'dropped_frames', 'no device sequence numbers or drop counters were validated'
            )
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
            'actual_rate_hz': rate,
            'max_source_gap_ms': timing.get('max_internal_gap_ms'),
            'nonmonotonic_source_count': timing.get('nonmonotonic_count') if measured else None,
            'dropped_count': dropped_frames,
            'dropped_frames': dropped_frames,
            'encode_errors': encode_errors,
            'decode_errors': decode_errors,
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
