#!/usr/bin/env python3
"""Record raw dual-FR3 ROS 2 topics after read-only readiness checks.

This command does not start robot controllers, cameras or grippers, and never
sends hardware commands. Recordings are explicitly marked unvalidated. The
Franka Hand accepted-command publisher must exist before recording starts.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from uuid import uuid4

from .record_contract import REQUIRED_STREAMS, validate_topics
from .record_preflight import missing_or_stale, validate_output_dir

ROOT = Path(__file__).resolve().parents[2]
EVENT_TOPICS = {'/teleop/franka_hand/right/accepted_command',
                '/teleop/franka_hand/right/accepted_event',
                '/teleop/franka_hand/right/result_event',
                '/right/franka_gripper/move/_action/status'}
STATIC_TOPICS = {topic for topic in REQUIRED_STREAMS if topic.endswith('/camera_info')}
PERIODIC_TOPICS = tuple(
    topic for topic in REQUIRED_STREAMS
    if topic not in EVENT_TOPICS and topic not in STATIC_TOPICS
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-root', required=True, type=Path,
                        help='existing or new recording root outside the repository')
    parser.add_argument('--preflight-timeout', type=float, default=30.0)
    args = parser.parse_args()
    if not 0 < args.preflight_timeout <= 300:
        parser.error('preflight timeout must be in (0, 300] seconds')
    root = validate_output_dir(args.data_root, ROOT)

    # ROS is deliberately loaded only when the command is run in a ROS environment.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node('local_dual_record_preflight')
    subscriptions = []
    received = {}
    try:
        for topic in PERIODIC_TOPICS:
            cls = get_message(REQUIRED_STREAMS[topic])
            def observe(_msg, name=topic):
                received[name] = time.monotonic()
            subscriptions.append(node.create_subscription(cls, topic, observe, qos_profile_sensor_data))
        deadline = time.monotonic() + args.preflight_timeout
        ready_since = None
        failures = ('waiting for topics',)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            failures = validate_topics(dict(node.get_topic_names_and_types())) + missing_or_stale(
                received, PERIODIC_TOPICS, now, 1.0)
            if failures:
                ready_since = None
            elif ready_since is None:
                ready_since = now
            elif now - ready_since >= 2.0:
                break
        else:
            print('Preflight failed; no recording was started:', file=sys.stderr)
            for failure in failures:
                print(' - ' + failure, file=sys.stderr)
            return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()

    root.mkdir(parents=True, exist_ok=True)
    episode = root / ('episode_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ_') + uuid4().hex)
    episode.mkdir(exist_ok=False)
    metadata_path = episode / 'local_dual_recording.json'
    metadata = {'schema': 'local_dual_raw_v1', 'status': 'recording',
                'quality': 'unvalidated', 'topics': REQUIRED_STREAMS,
                'time_policy': 'rosbag receive timestamps and message source headers',
                'bag': 'bag', 'started_utc': datetime.now(timezone.utc).isoformat()}
    metadata_path.write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    command = ['ros2', 'bag', 'record', '--storage', 'sqlite3', '-o', str(episode / 'bag'), *REQUIRED_STREAMS]
    proc = None
    interrupted = False
    try:
        proc = subprocess.Popen(command, start_new_session=True)
        print(f'Recording raw data to {episode}; press Ctrl-C to stop.', flush=True)
        while proc.poll() is None:
            time.sleep(0.2)
    except KeyboardInterrupt:
        interrupted = True
        if proc is not None and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
    finally:
        if proc is not None:
            try:
                code = proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    code = proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    code = proc.wait()
        else:
            code = None
        metadata.update(status='stopped_unvalidated' if interrupted and code in (0, 130, -signal.SIGINT) else 'incomplete',
                        recorder_exit_code=code, stopped_utc=datetime.now(timezone.utc).isoformat())
        metadata_path.write_text(json.dumps(metadata, indent=2), encoding='utf-8')
        print(f"Recording status: {metadata['status']}; quality is unvalidated.", flush=True)
    return 0 if metadata['status'] == 'stopped_unvalidated' else 1


if __name__ == '__main__':
    raise SystemExit(main())
