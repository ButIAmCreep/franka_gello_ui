"""Structural and evidence audit of a local dual-arm native MCAP archive.

Blocking archive gaps and non-blocking scope limitations are reported separately.
"""
from __future__ import annotations

import hashlib
import json
import zipfile
from pathlib import Path
from typing import Any

import yaml

from .archive_mcap_files import validate_mcap_layout


REQUIRED_TOPICS = {
    '/devices/fr3_left/state/joints': 'sensor_msgs/msg/JointState',
    '/devices/fr3_right/state/joints': 'sensor_msgs/msg/JointState',
    '/devices/fr3_left/action/command': 'sensor_msgs/msg/JointState',
    '/devices/fr3_right/action/command': 'sensor_msgs/msg/JointState',
    '/devices/gello_left/action/source': 'sensor_msgs/msg/JointState',
    '/devices/gello_right/action/source': 'sensor_msgs/msg/JointState',
    '/devices/gello_right_gripper/action/source': 'sensor_msgs/msg/JointState',
    '/devices/franka_hand_right/state/gripper/width': 'sensor_msgs/msg/JointState',
    '/devices/franka_hand_right/state/gripper/engaged': 'sensor_msgs/msg/JointState',
    '/devices/franka_hand_right/action/command': 'sensor_msgs/msg/JointState',
    '/devices/fr3_dual/state/diagnostics': 'diagnostic_msgs/msg/DiagnosticArray',
    '/devices/orbbec_head/cameras/head/color/image_h264': 'foxglove_msgs/msg/CompressedVideo',
    '/devices/orbbec_left/cameras/wrist_left/color/image_h264': 'foxglove_msgs/msg/CompressedVideo',
    '/devices/orbbec_right/cameras/wrist_right/color/image_h264': 'foxglove_msgs/msg/CompressedVideo',
    '/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth': 'sensor_msgs/msg/CompressedImage',
    '/devices/orbbec_head/cameras/head/color/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/devices/orbbec_head/cameras/head/depth/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/devices/orbbec_left/cameras/wrist_left/color/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/devices/orbbec_right/cameras/wrist_right/color/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
}
OPTIONAL_TOPICS = {
    # An event channel may be omitted when the episode has no interval-level events.
    '/recording/events': 'std_msgs/msg/String',
}
STANDARD_PACKAGES = frozenset({
    'sensor_msgs', 'geometry_msgs', 'nav_msgs', 'diagnostic_msgs',
    'tf2_msgs', 'std_msgs', 'action_msgs', 'builtin_interfaces', 'foxglove_msgs',
})
REQUIRED_FILES = ('metadata.yaml', 'episode.json', 'channel_stats.json',
                  'manifest.json', 'checksums.sha256')
RAW_CAMERA_TOPICS = frozenset({
    '/cam0/color/image_raw', '/cam1/color/image_raw', '/cam2/color/image_raw',
    '/cam0/depth/image_raw',
})
NONCANONICAL_RUNTIME_TOPICS = frozenset({
    '/teleop/validated_arm_commands',
    '/teleop/arm_command_status',
    '/teleop/franka_hand/right/accepted_command',
    '/teleop/franka_hand/right/measured_width',
    '/teleop/franka_hand/right/engaged',
    '/teleop/franka_hand/right/accepted_event',
    '/teleop/franka_hand/right/result_event',
    '/left/franka/joint_states',
    '/right/franka/joint_states',
    '/cam0/color/camera_info',
    '/cam0/depth/camera_info',
    '/cam1/color/camera_info',
    '/cam2/color/camera_info',
    '/right/franka_gripper/move/_action/status',
})


def _archived_writer_profile(root: Path) -> dict[str, Any] | None:
    """Read MCAP writer settings from the SHA-256-verified episode config bundle."""
    episode_path = root / 'episode.json'
    try:
        episode = json.loads(episode_path.read_text(encoding='utf-8'))
        if not isinstance(episode, dict):
            return None
        assets = episode.get('assets')
        if not isinstance(assets, dict):
            return None
        reference = assets.get('config_ref')
        if not isinstance(reference, dict):
            return None
        relative = Path(str(reference['path']))
        if relative.is_absolute():
            return None
        lexical = root
        for part in relative.parts:
            lexical = lexical.parent if part == '..' else lexical / part
            if lexical.is_symlink():
                return None
        bundle_path = lexical.resolve()
        shared_root = (root.parent / '_shared').resolve()
        if (shared_root not in bundle_path.parents or not bundle_path.is_file()
                or _sha256(bundle_path) != reference.get('sha256')):
            return None
        with zipfile.ZipFile(bundle_path) as bundle:
            settings = yaml.safe_load(bundle.read('local_dual_mcap_writer.yaml'))
        return settings if isinstance(settings, dict) else None
    except (KeyError, OSError, ValueError, TypeError, zipfile.BadZipFile, yaml.YAMLError):
        return None


def inspect_archive_structure(
    bag_dir: Path,
    *,
    validation_report: dict[str, Any] | None = None,
    validation_failures: tuple[str, ...] = (),
) -> dict[str, Any]:
    """Return observable structural gaps; never assert full conformance."""
    root = Path(bag_dir).resolve()
    issues = []
    metadata_path = root / 'metadata.yaml'
    if not metadata_path.is_file():
        return {'status': 'pending', 'issues': ['metadata.yaml is not available'],
                'unverified': ['all archive requirements']}
    try:
        metadata = yaml.safe_load(metadata_path.read_text(encoding='utf-8'))
        info = metadata['rosbag2_bagfile_information']
        entries = info['topics_with_message_count']
        if not isinstance(entries, list):
            raise ValueError('topic metadata is not a list')
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        return {'status': 'incomplete', 'issues': [f'invalid rosbag metadata: {exc}'],
                'unverified': ['all archive requirements']}
    if info.get('storage_identifier') != 'mcap':
        issues.append('storage_identifier is not mcap')
    if info.get('compression_mode') or info.get('compression_format'):
        issues.append('rosbag2 outer compression is enabled')
    files = info.get('relative_file_paths') or []
    if not isinstance(files, list) or not files:
        issues.append('MCAP file list is missing')
    else:
        file_sizes = []
        for relative in files:
            if not isinstance(relative, str) or Path(relative).name != relative or not relative.endswith('.mcap'):
                issues.append(f'invalid MCAP path: {relative!r}')
                file_sizes.append(0)
            elif not (root / relative).is_file():
                issues.append(f'MCAP file is missing: {relative}')
                file_sizes.append(0)
            else:
                file_sizes.append((root / relative).stat().st_size)
        issues.extend(validate_mcap_layout(files, file_sizes))
    topics = {}
    for entry in entries:
        try:
            descriptor = entry['topic_metadata']
            topic, type_name = str(descriptor['name']), str(descriptor['type'])
            count = int(entry['message_count'])
        except (KeyError, TypeError, ValueError):
            issues.append('invalid topic metadata entry')
            continue
        if topic in topics:
            issues.append(f'duplicate topic metadata: {topic}')
        topics[topic] = (type_name, count)
        if topic in RAW_CAMERA_TOPICS:
            issues.append(f'raw camera payload must not be duplicated into the archive: {topic}')
        if topic in NONCANONICAL_RUNTIME_TOPICS:
            issues.append(f'runtime alias must be relayed to the canonical archive channel: {topic}')
        package = type_name.split('/')[0]
        if package not in STANDARD_PACKAGES or type_name.count('/') != 2:
            issues.append(f'non-standard or incomplete ROS type: {topic} [{type_name}]')
    for topic, required_type in REQUIRED_TOPICS.items():
        actual = topics.get(topic)
        if actual is None:
            issues.append(f'missing required topic: {topic}')
        elif actual[0] != required_type or actual[1] <= 0:
            issues.append(f'wrong type or empty topic: {topic} [{actual[0]}] count={actual[1]}')
    for topic, expected_type in OPTIONAL_TOPICS.items():
        actual = topics.get(topic)
        if actual is not None and actual[0] != expected_type:
            issues.append(f'wrong type for optional topic: {topic} [{actual[0]}]')
    for name in REQUIRED_FILES:
        if not (root / name).is_file():
            issues.append(f'missing archive file: {name}')
    manifest_status = None
    manifest_path = root / 'manifest.json'
    if manifest_path.is_file():
        try:
            manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
            if not isinstance(manifest, dict):
                raise ValueError('manifest root must be a JSON object')
            manifest_status = manifest.get('status')
            if manifest_status not in ('incomplete', 'complete'):
                issues.append('manifest.json has an invalid status')
        except (OSError, ValueError, TypeError) as exc:
            issues.append(f'invalid manifest.json: {exc}')

    episode_path = root / 'episode.json'
    if episode_path.is_file():
        try:
            episode = json.loads(episode_path.read_text(encoding='utf-8'))
            if not isinstance(episode, dict):
                raise ValueError('episode root must be a JSON object')
            required_episode_fields = {
                'schema_version', 'episode_id', 'episode_uid', 'session_id',
                'recording_id', 'task_id', 'task_description', 'task_result',
                'source_type', 'source_id', 'start_time_ns', 'end_time_ns',
                'end_reason', 'recorder', 'assets',
            }
            missing_fields = required_episode_fields.difference(episode)
            if missing_fields:
                issues.append('episode.json is missing fields: ' + ', '.join(sorted(missing_fields)))
            if episode.get('episode_id') != root.name:
                issues.append('episode.json episode_id does not match its directory')
            for field in ('episode_uid', 'session_id', 'recording_id', 'task_id',
                          'task_description', 'source_type', 'source_id', 'end_reason'):
                if not isinstance(episode.get(field), str) or not episode[field].strip():
                    issues.append(f'episode.json {field} must be a nonempty string')
            if episode.get('task_result') not in {'success', 'failure', 'unknown'}:
                issues.append('episode.json task_result must be success, failure, or unknown')
            recorder = episode.get('recorder')
            if not isinstance(recorder, dict):
                issues.append('episode.json recorder must be an object')
            else:
                for field in ('name', 'version', 'commit'):
                    value = recorder.get(field)
                    if not isinstance(value, str) or not value.strip():
                        issues.append(f'episode.json recorder.{field} must be a nonempty string')
                if str(recorder.get('commit', '')).lower() in {'unknown', 'unavailable'}:
                    issues.append('episode.json recorder.commit is unknown')
            if (type(episode.get('start_time_ns')) is not int
                    or type(episode.get('end_time_ns')) is not int
                    or episode['start_time_ns'] <= 0
                    or episode['end_time_ns'] < episode['start_time_ns']):
                issues.append('episode.json has invalid start/end timestamps')
            _verify_asset_references(root, episode.get('assets'), issues)
        except (OSError, json.JSONDecodeError, TypeError, KeyError, ValueError) as exc:
            issues.append(f'invalid episode.json: {exc}')

    stats_path = root / 'channel_stats.json'
    if stats_path.is_file():
        try:
            stats = json.loads(stats_path.read_text(encoding='utf-8'))
            if not isinstance(stats, dict):
                raise ValueError('channel_stats root must be a JSON object')
            stats_channels = stats.get('channels') or {}
            if not isinstance(stats_channels, dict):
                raise ValueError('channel_stats.channels must be an object')
            for topic, (type_name, count) in topics.items():
                channel = stats_channels.get(topic)
                if not isinstance(channel, dict):
                    issues.append(f'channel_stats.json is missing {topic}')
                elif channel.get('type') != type_name or channel.get('message_count') != count:
                    issues.append(f'channel_stats.json disagrees with rosbag metadata for {topic}')
        except (OSError, ValueError, TypeError) as exc:
            issues.append(f'invalid channel_stats.json: {exc}')
    report = validation_report if isinstance(validation_report, dict) else {}
    streams = report.get('streams') or {}
    if not isinstance(streams, dict):
        streams = {}
    video_topics = (
        '/devices/orbbec_head/cameras/head/color/image_h264',
        '/devices/orbbec_left/cameras/wrist_left/color/image_h264',
        '/devices/orbbec_right/cameras/wrist_right/color/image_h264',
    )
    video_verified = True
    for topic in video_topics:
        stream_report = streams.get(topic)
        video_report = stream_report.get('video') if isinstance(stream_report, dict) else None
        if not isinstance(video_report, dict) or not isinstance(video_report.get('bitstream'), dict):
            video_verified = False
            break
    unverified = []
    observations = []
    if not video_verified:
        unverified.append('H.264 VUI, B-frame signalling and full-stream decode')

    depth_topic = '/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth'
    if (topics.get(depth_topic) is None or topics[depth_topic][1] <= 0
            or any(item.startswith(depth_topic + ':') for item in validation_failures)):
        unverified.append('compressed depth RVL payload validation and losslessness')

    writer = _archived_writer_profile(root)
    try:
        if not isinstance(writer, dict):
            raise ValueError('episode config bundle has no verified MCAP writer settings')
        writer_verified = (
            writer.get('noChunking') is False
            and writer.get('noChunkCRC') is False
            and writer.get('noSummaryCRC') is False
            and writer.get('noMessageIndex') is False
            and writer.get('noChunkIndex') is False
            and writer.get('noSummary') is False
            and writer.get('noStatistics') is False
            and writer.get('compression') == 'Zstd'
            and writer.get('forceCompression') is True
        )
    except (OSError, TypeError, ValueError, yaml.YAMLError):
        writer_verified = False
    if not writer_verified:
        unverified.append('MCAP CRC/index/statistics writer profile')

    if not report:
        unverified.append('capture and receive timestamp validation')
    else:
        required_streams = [topic for topic in REQUIRED_TOPICS if topic in topics]
        if any(
            not isinstance(streams.get(topic), dict)
            or not streams[topic].get('message_count')
            for topic in required_streams
        ):
            unverified.append('capture and receive timestamp validation')
    observations.extend([
        'absolute camera/robot clock offsets are not independently measured; clock_mapping.yaml records null reasons',
        'static TF topic is recorded, but its frame tree is not independently compared with the robot model',
    ])
    if manifest_status == 'complete' and (issues or unverified):
        issues.append('manifest.json claims complete while the archive audit has blocking gaps')
    return {
        'status': 'incomplete' if issues or unverified else 'complete',
        'scope': 'archive structure, required channel presence, and available content checks',
        'issues': issues,
        'unverified': list(dict.fromkeys(unverified)),
        'observations': list(dict.fromkeys(observations)),
    }


def _verify_asset_references(root: Path, raw_assets: Any, issues: list[str]) -> None:
    required = {'model_ref', 'calibration_ref', 'devices_ref', 'config_ref'}
    if not isinstance(raw_assets, dict):
        issues.append('episode.json assets must be an object')
        return
    missing = required.difference(raw_assets)
    if missing:
        issues.append('episode.json assets are missing: ' + ', '.join(sorted(missing)))
        return
    shared_root = (root.parent / '_shared').resolve()
    # The current archive layout is <data_root>/local_dual/date/session/episode.
    # Older captures may include a legacy bags/ component before local_dual.
    task_family_root = next(
        (parent for parent in root.parents if parent.name == 'local_dual'), None
    )
    model_root = None
    if task_family_root is not None:
        data_root = task_family_root.parent
        if data_root.name == 'bags':
            data_root = data_root.parent
        model_root = (data_root / 'assets/models').resolve()
    for name, reference in raw_assets.items():
        if name not in required:
            continue
        if not isinstance(reference, dict):
            issues.append(f'asset reference {name} must be an object')
            continue
        relative = reference.get('path')
        expected = reference.get('sha256')
        if (not isinstance(relative, str) or not relative or Path(relative).is_absolute()
                or not isinstance(expected, str) or len(expected) != 64):
            issues.append(f'asset reference {name} has an invalid path or SHA-256')
            continue
        lexical_path = root
        has_symlink = False
        for part in Path(relative).parts:
            lexical_path = lexical_path.parent if part == '..' else lexical_path / part
            if lexical_path.is_symlink():
                has_symlink = True
        candidate = lexical_path.resolve()
        allowed_root = model_root if name == 'model_ref' else shared_root
        if allowed_root is None:
            issues.append('asset reference model_ref cannot resolve the local_dual data root')
            continue
        if allowed_root not in candidate.parents:
            issues.append(f'asset reference {name} escapes its shared asset directory')
            continue
        if has_symlink:
            issues.append(f'asset reference {name} contains a symbolic link')
            continue
        cursor = candidate
        while cursor != allowed_root and allowed_root in cursor.parents:
            if cursor.is_symlink():
                issues.append(f'asset reference {name} contains a symbolic link')
                break
            cursor = cursor.parent
        if not candidate.exists():
            issues.append(f'asset reference {name} does not exist: {relative}')
            continue
        if candidate.is_dir():
            digest_scope = reference.get('digest_scope')
            if digest_scope != 'sorted_relative_paths_sizes_and_file_sha256':
                issues.append(f'asset reference {name} has an unknown directory digest scope')
                continue
            observed = _tree_sha256(candidate)
        elif candidate.is_file():
            observed = _sha256(candidate)
        else:
            issues.append(f'asset reference {name} is not a file or directory')
            continue
        if observed != expected:
            issues.append(f'asset reference {name} SHA-256 mismatch')


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        while block := stream.read(1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def _tree_sha256(root: Path) -> str:
    digest = hashlib.sha256()
    for path in sorted(root.rglob('*')):
        if path.is_symlink():
            raise ValueError(f'shared asset tree contains a symbolic link: {path}')
        if path.is_file():
            relative = path.relative_to(root).as_posix()
            digest.update(relative.encode('utf-8') + b'\0')
            digest.update(str(path.stat().st_size).encode('ascii') + b'\0')
            digest.update(_sha256(path).encode('ascii') + b'\n')
    return digest.hexdigest()
