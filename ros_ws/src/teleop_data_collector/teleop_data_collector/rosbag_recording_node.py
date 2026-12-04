from __future__ import annotations

import os
import re
import shutil
import signal
import subprocess
import sys
import time
import tempfile
import json
import uuid
from collections import deque
from threading import Lock, Thread
from pathlib import Path
from typing import Any

import yaml

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState

from .config import load_collector_config
from .collector_contract import TopicContract, recording_outcome, topic_preflight_failures
from .bag_validation import inspect_bag
from .archive_compliance import inspect_archive_structure
from .channel_stats import write_channel_stats
from .archive_manifest import verify_manifest, write_incomplete_manifest, write_manifest
from .archive_mcap_files import normalize_mcap_names, retime_mcap_publish_times
from .archive_metadata import (
    prepare_shared_assets,
    update_shared_observations,
    write_episode_metadata,
)
from .collector_control import CollectorController, CollectorControlServer
from .keyboard import KeyboardInterface


def _normalize_single_mcap_name(bag_dir: Path) -> str:
    """Normalize one or more MCAP shards to the native archive names."""
    return normalize_mcap_names(bag_dir)


def _retime_single_mcap_publish_times(bag_dir: Path, executable: Path) -> str:
    """Set publish_time from source stamps in every recorded MCAP shard."""
    return retime_mcap_publish_times(bag_dir, executable)

class RosbagDataCollectorNode(Node):
    def __init__(self):
        super().__init__(
            "teleop_data_collector",
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True,
        )
        self.config = load_collector_config(self)
        self._ui_telemetry_lock = Lock()
        self._ui_telemetry_samples = {
            key: deque(maxlen=32) for key in (
                "left_arm", "right_arm", "right_hand", "head_camera",
                "left_wrist_camera", "right_wrist_camera",
            )
        }
        self._ui_telemetry_values = {}
        telemetry_topics = (
            ("left_arm", "/left/franka/joint_states", JointState, self._ui_joint_callback),
            ("right_arm", "/right/franka/joint_states", JointState, self._ui_joint_callback),
            ("right_hand", "/right/franka_gripper/joint_states", JointState, self._ui_joint_callback),
            ("head_camera", "/cam0/color/image_raw", Image, self._ui_image_callback),
            ("left_wrist_camera", "/cam1/color/image_raw", Image, self._ui_image_callback),
            ("right_wrist_camera", "/cam2/color/image_raw", Image, self._ui_image_callback),
        )
        self._ui_topic_keys = {topic: key for key, topic, _, _ in telemetry_topics}
        self._ui_subscriptions = [
            self.create_subscription(
                msg_type, topic, lambda msg, k=key, cb=callback: cb(k, msg),
                qos_profile_sensor_data,
            )
            for key, topic, msg_type, callback in telemetry_topics
        ]
        self.output_dir = Path(_get_string_parameter(self, "output_dir", self.config.data_root))
        self.data_root_host = Path(os.environ.get("LOCAL_DUAL_HOST_DATA_ROOT", ""))
        self.bag_prefix = _get_string_parameter(self, "bag_prefix", "episode")
        self.quality_dir = Path(_get_string_parameter(
            self, "quality_dir", "/home/user/franka_teleop_data/数据分类"
        ))
        self.stop_timeout_sec = _get_positive_float_parameter(
            self,
            "bag_stop_timeout_sec",
            30.0,
        )
        self.rosbag_record_args = _get_string_list_parameter(self, "rosbag_record_args", [])
        self.rosbag_record_default_qos = _get_parameter_prefix_values(
            self,
            "rosbag_record_default_qos",
        )
        self.control_bind_host = _get_string_parameter(
            self, "control_bind_host", "127.0.0.1"
        )
        self.control_port = _get_positive_int_parameter(self, "control_port", 5592)
        if self.control_bind_host != "127.0.0.1":
            raise ValueError("control_bind_host must be 127.0.0.1")
        configured_topics = (*self.config.topics, *self.config.static_topics)
        self.topic_names = tuple(dict.fromkeys(topic.topic for topic in configured_topics))
        if not self.topic_names:
            raise ValueError("No topics configured for rosbag recording.")
        for topic in self.config.topics:
            self.get_logger().info(f"Bagging {topic.name}: {topic.topic} [{topic.type_name}]")
        for topic in self.config.static_topics:
            self.get_logger().info(
                f"Bagging static {topic.name}: {topic.topic} [{topic.type_name}]"
            )

    def _ui_joint_callback(self, key: str, message: JointState) -> None:
        now = time.monotonic()
        item = {"names": list(message.name), "positions": list(message.position)}
        with self._ui_telemetry_lock:
            self._ui_telemetry_samples[key].append(now)
            self._ui_telemetry_values[key] = item

    def _ui_image_callback(self, key: str, message: Image) -> None:
        with self._ui_telemetry_lock:
            self._ui_telemetry_samples[key].append(time.monotonic())

    def ui_telemetry(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._ui_telemetry_lock:
            samples = {key: list(value) for key, value in self._ui_telemetry_samples.items()}
            values = dict(self._ui_telemetry_values)
        result = {}
        for key, times in samples.items():
            fresh = bool(times and now - times[-1] <= 2.0)
            recent = [sample for sample in times if now - sample <= 2.0]
            rate = ((len(recent) - 1) / (recent[-1] - recent[0])
                    if len(recent) > 1 and recent[-1] > recent[0] else None)
            result[key] = {"online": fresh, "rate_hz": rate if fresh else None}
            if key in values:
                result[key].update(values[key])
        return result

    def preflight_failures(self) -> tuple[str, ...]:
        available = dict(self.get_topic_names_and_types())
        configured = tuple(
            TopicContract(topic.name, topic.topic, topic.type_name, topic.required)
            for topic in (*self.config.topics, *self.config.static_topics)
        )
        return topic_preflight_failures(configured, available)

    def postflight(
        self,
        bag_dir: Path,
        *,
        source_window_start_ns: int | None = None,
        source_window_end_ns: int | None = None,
    ) -> tuple[tuple[str, ...], dict[str, Any]]:
        profile_path = os.environ.get('COLLECTION_ARCHIVE_VIDEO_PROFILE', '')
        archive_video_profiles = None
        if profile_path:
            archive_video_profiles = (
                yaml.safe_load(Path(profile_path).read_text(encoding='utf-8')) or {}
            ).get('cameras')
        return inspect_bag(
            bag_dir,
            self.config.topics,
            supplemental_topics=self.config.static_topics,
            require_archive_video=bool(os.environ.get('COLLECTION_ARCHIVE_VIDEO_PROFILE')),
            archive_video_profiles=archive_video_profiles,
            trim_start_sec=self.config.trim_start_sec,
            trim_end_sec=self.config.trim_end_sec,
            source_window_start_ns=source_window_start_ns,
            source_window_end_ns=source_window_end_ns,
        )


class RosbagEpisodeRecorder:
    def __init__(
        self,
        node: RosbagDataCollectorNode,
        output_dir: Path,
        bag_prefix: str,
        topics: tuple[str, ...],
        stop_timeout_sec: float,
        rosbag_record_args: tuple[str, ...],
        default_qos: dict[str, Any] | None = None,
        provenance: dict[str, Any] | None = None,
        preflight=None,
        postflight=None,
    ):
        self._node = node
        self._output_dir = output_dir
        self._bag_prefix = bag_prefix
        self._topics = topics
        self._stop_timeout_sec = stop_timeout_sec
        self._rosbag_record_args = rosbag_record_args
        self._default_qos = default_qos or {}
        self._provenance = dict(provenance or {})
        self._preflight = preflight
        self._postflight = postflight
        self._process: subprocess.Popen[bytes] | None = None
        self._current_bag_dir: Path | None = None
        self._generated_qos_path: Path | None = None
        self._state_path: Path | None = None
        self._last_bag_dir: Path | None = None
        self._validation_report: dict[str, Any] = {}
        self._archive_video_status: dict[str, Any] = {}
        self._episode_source_start_time_ns: int | None = None
        self._episode_source_end_time_ns: int | None = None
        self._milestones: list[dict[str, Any]] = []
        self._source_recording_id: str | None = None
        self._archive_video_requested = False
        self._shared_asset_refs: dict[str, dict[str, str]] = {}
        self._shared_asset_context = None
        if self._provenance.get('control_config_id') == 'local-dual-franka-hand-v1':
            self._output_dir.mkdir(parents=True, exist_ok=True)
            repo_root = Path(os.environ.get(
                'LOCAL_DUAL_REPO_ROOT', '/workspace/franka_upper_body_teleop'
            ))
            camera_config = Path(os.environ.get(
                'COLLECTION_CAMERA_CONFIG', '/collection_camera_config.yaml'
            ))
            record_config = Path(os.environ.get(
                'COLLECTION_RECORD_CONFIG',
                str(repo_root / 'data_collection/config/record_local_dual_franka_hand.yaml'),
            ))
            video_profile = Path(os.environ.get('COLLECTION_ARCHIVE_VIDEO_PROFILE', ''))
            data_root = Path(os.environ.get('LOCAL_DUAL_DATA_ROOT', '/collection_data'))
            camera_config_dir = Path(os.environ.get(
                'COLLECTION_CAMERA_CONFIG_DIR',
                str(repo_root / 'ros_ws/src/teleop_camera_bringup/config'),
            ))
            self._shared_asset_context = (
                repo_root, camera_config, record_config, video_profile,
                data_root, camera_config_dir,
            )
            self._shared_asset_refs = prepare_shared_assets(
                repo_root, self._output_dir, camera_config, record_config,
                video_profile, data_root, camera_config_dir,
            )

    def _ensure_shared_assets(self) -> None:
        """Recreate the session inventory if it disappeared before finalization."""
        if not self._shared_asset_context:
            return
        devices_path = self._output_dir / "_shared/devices.yaml"
        if devices_path.is_file() and self._shared_asset_refs:
            return
        repo_root, camera_config, record_config, video_profile, data_root, camera_dir = (
            self._shared_asset_context
        )
        self._node.get_logger().warn(
            f"Shared archive assets are missing under {self._output_dir}; rebuilding them."
        )
        self._shared_asset_refs = prepare_shared_assets(
            repo_root, self._output_dir, camera_config, record_config,
            video_profile, data_root, camera_dir,
        )
        if not devices_path.is_file():
            raise RuntimeError(f"shared device inventory was not created: {devices_path}")

    def _archive_video_call(self, operation: str) -> str:
        command = [sys.executable, '-m', 'teleop_data_collector.archive_video_call', operation]
        # Starting waits for real RGB frames and one valid depth frame; allow
        # that readiness handshake to finish before declaring the recorder dead.
        result = subprocess.run(command, capture_output=True, text=True, timeout=50, check=False)
        if result.returncode:
            raise RuntimeError((result.stderr or result.stdout or 'archive video lifecycle failed').strip())
        self._node.get_logger().info(result.stdout.strip())
        return result.stdout.strip()

    @property
    def active(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def set_output_dir(self, path: Path) -> None:
        if self.active or self._current_bag_dir is not None:
            raise RuntimeError("录制或校验期间不能更改保存目录")
        path.mkdir(parents=True, exist_ok=True)
        if not path.is_dir() or not os.access(path, os.W_OK):
            raise ValueError(f"保存目录不可写：{path}")
        if self._shared_asset_context:
            repo_root, camera_config, record_config, video_profile, data_root, camera_dir = self._shared_asset_context
            refs = prepare_shared_assets(
                repo_root, path, camera_config, record_config, video_profile,
                data_root, camera_dir,
            )
            self._shared_asset_refs = refs
        self._output_dir = path

    @property
    def current_bag_dir(self) -> Path | None:
        return self._current_bag_dir

    @property
    def last_bag_dir(self) -> Path | None:
        return self._last_bag_dir

    @property
    def milestones(self) -> list[dict[str, Any]]:
        return [dict(marker) for marker in self._milestones]

    def mark_milestone(self) -> dict[str, Any]:
        if not self.active or self._current_bag_dir is None:
            raise RuntimeError("no episode is currently recording")
        timestamp_ns = int(self._node.get_clock().now().nanoseconds)
        if timestamp_ns <= 0 or (
            self._milestones and timestamp_ns <= self._milestones[-1]["timestamp_ns"]
        ):
            raise RuntimeError("milestone ROS timestamps must be positive and increasing")
        marker = {
            "id": f"milestone_{len(self._milestones) + 1}",
            "timestamp_ns": timestamp_ns,
            "clock": "ros",
        }
        self._milestones.append(marker)
        try:
            self._write_state(
                self._current_bag_dir, state="recording", finalized=False, failures=[]
            )
        except Exception:
            self._milestones.pop()
            raise
        return dict(marker)

    def start(self) -> Path:
        if self.active:
            raise RuntimeError("rosbag recording is already active.")
        self._ensure_shared_assets()
        ros2 = shutil.which("ros2")
        if ros2 is None:
            raise RuntimeError("Could not find the 'ros2' executable in PATH.")
        failures = tuple(self._preflight() if self._preflight is not None else ())
        if failures:
            raise RuntimeError("Recording preflight failed: " + "; ".join(failures))

        self._output_dir.mkdir(parents=True, exist_ok=True)
        bag_dir = self._next_episode_dir()
        self._milestones = []
        self._source_recording_id = uuid.uuid4().hex
        self._validation_report = {}
        self._archive_video_status = {}
        self._episode_source_start_time_ns = None
        self._episode_source_end_time_ns = None
        self._last_bag_dir = bag_dir
        self._state_path = self._output_dir / f".{bag_dir.name}.collection_state.json"
        self._write_state(
            bag_dir,
            state="recording",
            finalized=False,
            failures=[],
        )
        rosbag_record_args = list(self._rosbag_record_args)
        if self._default_qos and not _has_qos_overrides_arg(rosbag_record_args):
            self._generated_qos_path = _write_topic_qos_overrides_file(
                topics=self._topics,
                qos=self._default_qos,
            )
            rosbag_record_args.extend(
                ["--qos-profile-overrides-path", str(self._generated_qos_path)]
            )

        command = [
            ros2,
            "bag",
            "record",
            "--output",
            str(bag_dir),
            *rosbag_record_args,
            *self._topics,
        ]
        self._node.get_logger().info("Starting rosbag record:")
        self._node.get_logger().info(" ".join(command))
        try:
            self._process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
            )
        except Exception:
            self._remove_generated_qos_file()
            self._write_state(
                bag_dir,
                state="interrupted",
                finalized=False,
                failures=["failed to start ros2 bag record"],
            )
            raise
        self._current_bag_dir = bag_dir
        if os.environ.get('COLLECTION_ARCHIVE_VIDEO_PROFILE'):
            self._archive_video_requested = True
            try:
                # Wait until the bag subscribes, then start a fresh GOP.
                start_status = json.loads(self._archive_video_call('start'))
                if not start_status.get('success'):
                    raise RuntimeError(str(start_status.get('message') or 'archive video start failed'))
                start_time_ns = start_status.get('episode_source_start_time_ns')
                if type(start_time_ns) is not int or start_time_ns <= 0:
                    raise RuntimeError('archive video start did not return a valid capture-time boundary')
                self._episode_source_start_time_ns = start_time_ns
                self._write_state(
                    bag_dir, state='recording', finalized=False, failures=[]
                )
            except Exception as error:
                self._node.get_logger().error(f'Archive video start failed: {error}')
                try:
                    self.stop(interrupted=True)
                finally:
                    state_file = bag_dir / 'collection_state.json'
                    if state_file.is_file():
                        try:
                            saved = json.loads(state_file.read_text(encoding='utf-8'))
                            saved.setdefault('failures', []).insert(0, f'archive video start failed: {error}')
                            fd, tmp_name = tempfile.mkstemp(prefix='.collection-state-', dir=bag_dir)
                            with os.fdopen(fd, 'w', encoding='utf-8') as stream:
                                json.dump(saved, stream, indent=2, ensure_ascii=False)
                                stream.flush()
                                os.fsync(stream.fileno())
                            os.replace(tmp_name, state_file)
                        except Exception as save_error:
                            self._node.get_logger().error(f'Could not preserve video start error: {save_error}')
                    raise
        return bag_dir

    def stop(self, *, interrupted: bool = False) -> Path | None:
        process = self._process
        bag_dir = self._current_bag_dir
        if process is None:
            return bag_dir

        video_failure = None
        video_source_metadata = {}
        if self._archive_video_requested:
            self._archive_video_requested = False
            fallback_end_time_ns = int(self._node.get_clock().now().nanoseconds)
            self._episode_source_end_time_ns = (
                fallback_end_time_ns if fallback_end_time_ns > 0 else None
            )
            try:
                # Flush packets while the MCAP subscriber is still alive.
                response = json.loads(self._archive_video_call('stop'))
                self._archive_video_status = response
                video_source_metadata = response.get('sources') or {}
                end_time_ns = response.get('episode_source_end_time_ns')
                if type(end_time_ns) is int and end_time_ns > 0:
                    self._episode_source_end_time_ns = end_time_ns
                if not response.get('success'):
                    details = (
                        response.get('errors') or response.get('error')
                        or response.get('message')
                        or f"video stop incomplete; drain timeout roles={response.get('drain_timeout_roles', [])}"
                    )
                    if isinstance(details, list):
                        details = '; '.join(str(item) for item in details)
                    raise RuntimeError(str(details))
                if set(video_source_metadata) != {'head', 'wrist_left', 'wrist_right'}:
                    raise ValueError('video node returned incomplete camera source metadata')
            except Exception as exc:
                video_failure = f'archive video finalization failed: {exc}'

        if process.poll() is not None:
            self._node.get_logger().warn(
                f"ros2 bag record already exited with code {process.returncode}."
            )
            self._process = None
            self._current_bag_dir = None
            self._remove_generated_qos_file()
            self._write_state(
                bag_dir,
                state="interrupted",
                finalized=False,
                failures=[f"ros2 bag record exited with code {process.returncode}"],
            )
            return bag_dir

        self._node.get_logger().info("Stopping rosbag record. Waiting for bag finalization...")
        _signal_process_group(process, signal.SIGINT)
        try:
            process.wait(timeout=self._stop_timeout_sec)
        except subprocess.TimeoutExpired:
            self._node.get_logger().warn(
                "ros2 bag record did not exit after SIGINT; sending SIGTERM."
            )
            _signal_process_group(process, signal.SIGTERM)
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self._node.get_logger().error("ros2 bag record did not exit; sending SIGKILL.")
                _signal_process_group(process, signal.SIGKILL)
                process.wait()

        self._process = None
        self._current_bag_dir = None
        self._remove_generated_qos_file()
        failures = ()
        validation_report: dict[str, Any] = {}
        is_local_dual_archive = (
            self._provenance.get('control_config_id') == 'local-dual-franka-hand-v1'
        )
        if bag_dir is not None and is_local_dual_archive:
            repo_root = Path(os.environ.get(
                'LOCAL_DUAL_REPO_ROOT', '/workspace/franka_upper_body_teleop'
            ))
            retimer = Path(os.environ.get(
                'LOCAL_DUAL_MCAP_RETIME_BINARY',
                str(repo_root / 'ops/diagnostics/local_dual/build/mcap_retime'),
            ))
            try:
                retime_result = _retime_single_mcap_publish_times(bag_dir, retimer)
                self._node.get_logger().info(
                    f"Normalized MCAP publish_time from source timestamps: {retime_result}"
                )
            except Exception as error:
                failures = tuple(failures) + (f'MCAP publish-time normalization failed: {error}',)
            try:
                _normalize_single_mcap_name(bag_dir)
            except Exception as error:
                failures = tuple(failures) + (f'MCAP archive naming failed: {error}',)
        if self._postflight is not None and int(process.returncode or 0) == 0:
            validation_started = time.monotonic()
            self._node.get_logger().info(f"Validating recorded messages: {bag_dir}")
            try:
                if (
                    self._episode_source_start_time_ns is not None
                    and self._episode_source_end_time_ns is not None
                ):
                    postflight_failures, validation_report = self._postflight(
                        bag_dir,
                        source_window_start_ns=self._episode_source_start_time_ns,
                        source_window_end_ns=self._episode_source_end_time_ns,
                    )
                else:
                    postflight_failures, validation_report = self._postflight(bag_dir)
                failures = tuple(failures) + tuple(postflight_failures)
            except Exception as error:  # a validator failure cannot finalize
                failures = tuple(failures) + (f"post-recording validation failed: {error}",)
            self._node.get_logger().info(
                f"Validation finished in {time.monotonic() - validation_started:.2f}s."
            )
        if bag_dir is not None and is_local_dual_archive:
            try:
                # A session's shared inventory is required for the episode's
                # asset references, even when message validation itself failed.
                # Recover it if an external cleanup removed it during recording.
                self._ensure_shared_assets()
                if validation_report:
                    observed_refs = update_shared_observations(
                        self._output_dir,
                        Path(os.environ.get('LOCAL_DUAL_REPO_ROOT', '/workspace/franka_upper_body_teleop')),
                        validation_report,
                        video_source_metadata,
                    )
                    self._shared_asset_refs.update(observed_refs)
            except Exception as error:
                failures = tuple(failures) + (f'archive observations could not be recorded: {error}',)
            try:
                write_episode_metadata(
                    bag_dir,
                    repo_root=Path(os.environ.get(
                        'LOCAL_DUAL_REPO_ROOT', '/workspace/franka_upper_body_teleop'
                    )),
                    recording_id=self._source_recording_id or uuid.uuid4().hex,
                    session_id=os.environ.get('LOCAL_DUAL_SESSION_ID', ''),
                    assets=self._shared_asset_refs,
                    interrupted=interrupted,
                    start_time_ns=self._episode_source_start_time_ns,
                    end_time_ns=self._episode_source_end_time_ns,
                )
            except Exception as error:
                failures = tuple(failures) + (f'archive metadata generation failed: {error}',)
        self._validation_report = validation_report
        if video_failure:
            failures = tuple(failures) + (video_failure,)
        if self._provenance.get('control_config_id') == 'local-dual-franka-hand-v1' and validation_report:
            try:
                write_channel_stats(
                    bag_dir,
                    validation_report,
                    tuple(failures),
                    archive_video_status=self._archive_video_status,
                )
            except Exception as error:  # statistics failure must never finalize the episode
                failures = tuple(failures) + (f'channel statistics could not be written: {error}',)
        outcome = recording_outcome(
            exit_code=int(process.returncode or 0),
            stream_failures=failures,
            interrupted=interrupted,
        )
        if not outcome.finalized:
            self._node.get_logger().warn(
                f"Bag is {outcome.state}; check {bag_dir}."
            )
        for failure in outcome.failures:
            self._node.get_logger().error(f"[validation FAILED] {failure}")
        boundary_warnings = validation_report.get("boundary_warnings", ())
        transport_warnings = validation_report.get("transport_warnings", ())
        for warning in boundary_warnings:
            self._node.get_logger().warn(f"[boundary warning] {warning}")
        if transport_warnings and outcome.finalized and not boundary_warnings:
            self._node.get_logger().info(
                f"[transport info] Validation passed; {len(transport_warnings)} "
                f"receive-timing warnings. Details: {bag_dir / 'collection_state.json'}"
            )
        else:
            for warning in transport_warnings:
                self._node.get_logger().warn(f"[transport warning] {warning}")
        self._write_state(
            bag_dir,
            state=outcome.state,
            finalized=outcome.finalized,
            failures=list(outcome.failures),
            validation_report=validation_report,
        )
        if self._provenance.get('control_config_id') == 'local-dual-franka-hand-v1':
            try:
                self._node.get_logger().info('Calculating SHA-256 for recorded files; please wait...')
                # Create sidecars before the structural audit is written, then
                # refresh their hashes after the audit updates collection_state.
                write_incomplete_manifest(bag_dir)
                self._write_state(
                    bag_dir, state=outcome.state, finalized=outcome.finalized,
                    failures=list(outcome.failures), validation_report=validation_report,
                )
                state = json.loads((bag_dir / 'collection_state.json').read_text(encoding='utf-8'))
                compliance = state.get('native_archive_compliance') or {}
                manifest_status = (
                    'complete'
                    if outcome.finalized and compliance.get('status') == 'complete'
                    else 'incomplete'
                )
                write_manifest(
                    bag_dir,
                    status=manifest_status,
                    reason='native archive compliance audit is ' + str(compliance.get('status', 'unavailable')),
                )
                inventory = verify_manifest(bag_dir)
                self._node.get_logger().info(
                    f"Archive inventory verified: {inventory['verified_files']} files; "
                    f"manifest status={manifest_status}."
                )
            except Exception as error:
                # A stale checksum must never describe a subsequently changed state.
                for name in ('manifest.json', 'checksums.sha256'):
                    (bag_dir / name).unlink(missing_ok=True)
                failures = tuple(outcome.failures) + (f'archive inventory failed: {error}',)
                outcome = recording_outcome(exit_code=0, stream_failures=failures, interrupted=interrupted)
                self._write_state(bag_dir, state=outcome.state, finalized=False,
                                  failures=list(outcome.failures), validation_report=validation_report)
                self._node.get_logger().error(f'[validation FAILED] {failures[-1]}')
        if outcome.finalized:
            self._node.get_logger().info(
                _terminal_success(f"Bag saved to {bag_dir}.")
            )
        return bag_dir

    def mark_discarded(self) -> Path | None:
        if self.active:
            self.stop()
        bag_dir = self._current_bag_dir or self._last_bag_dir
        if bag_dir is not None:
            if self._provenance.get('control_config_id') == 'local-dual-franka-hand-v1':
                for name in ('manifest.json', 'checksums.sha256'):
                    (bag_dir / name).unlink(missing_ok=True)
            outcome = recording_outcome(exit_code=0, discarded=True)
            self._write_state(
                bag_dir,
                state=outcome.state,
                finalized=outcome.finalized,
                failures=list(outcome.failures),
                validation_report=self._validation_report,
            )
            if self._provenance.get('control_config_id') == 'local-dual-franka-hand-v1':
                write_incomplete_manifest(bag_dir)
        return bag_dir

    def _write_state(
        self,
        bag_dir: Path,
        *,
        state: str,
        finalized: bool,
        failures: list[str],
        validation_report: dict[str, Any] | None = None,
    ) -> None:
        report = validation_report or {}
        node_config = getattr(self._node, "config", None)
        static_topics = getattr(node_config, "static_topics", ())
        payload = {
            **self._provenance,
            "source_bag": str(bag_dir.resolve()),
            "source_recording_id": self._source_recording_id,
            "milestones": self.milestones,
            "source_topic_contract": self._provenance.get("topics", {}),
            "state": state,
            "finalized": finalized,
            "failures": failures,
            "validation_report": report,
            "archive_video_status": self._archive_video_status,
            "episode_source_start_time_ns": self._episode_source_start_time_ns,
            "episode_source_end_time_ns": self._episode_source_end_time_ns,
            "source_static_topic_contract": {
                topic.name: {
                    "topic": topic.topic,
                    "type": topic.type_name,
                    "required": topic.required,
                    "min_frequency_hz": topic.min_frequency_hz,
                    "max_gap_ms": topic.max_gap_ms,
                }
                for topic in static_topics
            },
            "validation_policy": "source_header_continuity_explicit_episode_window_v4",
            "boundary_warnings": list(report.get("boundary_warnings") or []),
            "transport_warnings": list(report.get("transport_warnings") or []),
            "updated_at_ns": time.time_ns(),
        }
        if self._provenance.get('control_config_id') == 'local-dual-franka-hand-v1':
            # Collection validity and native archive-format compliance are
            # distinct: never claim full archive compliance without evidence.
            payload['native_archive_compliance'] = inspect_archive_structure(
                bag_dir,
                validation_report=report,
                validation_failures=tuple(failures),
            )
        sidecar = self._state_path or self._output_dir / f".{bag_dir.name}.collection_state.json"
        sidecar.parent.mkdir(parents=True, exist_ok=True)
        temporary_sidecar = sidecar.with_name(sidecar.name + ".tmp")
        with temporary_sidecar.open("w", encoding="utf-8") as stream:
            stream.write(json.dumps(payload, indent=2, sort_keys=True) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_sidecar, sidecar)
        if bag_dir.is_dir():
            final_path = bag_dir / "collection_state.json"
            os.replace(sidecar, final_path)
            self._state_path = final_path
        else:
            self._state_path = sidecar

    def _next_episode_dir(self) -> Path:
        pattern = re.compile(rf"^{re.escape(self._bag_prefix)}(\d+)$")
        next_index = 0
        for path in self._output_dir.iterdir():
            if not path.is_dir():
                continue
            match = pattern.match(path.name)
            if match:
                next_index = max(next_index, int(match.group(1)) + 1)

        while True:
            bag_dir = self._output_dir / f"{self._bag_prefix}{next_index}"
            if not bag_dir.exists():
                return bag_dir
            next_index += 1

    def _remove_generated_qos_file(self) -> None:
        qos_path = self._generated_qos_path
        self._generated_qos_path = None
        if qos_path is None:
            return
        try:
            qos_path.unlink(missing_ok=True)
        except OSError as exc:
            self._node.get_logger().warn(f"Failed to remove temporary QoS file {qos_path}: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = RosbagDataCollectorNode()
    telemetry_executor = SingleThreadedExecutor()
    telemetry_executor.add_node(node)
    def spin_telemetry():
        try:
            telemetry_executor.spin()
        except ExternalShutdownException:
            pass

    telemetry_thread = Thread(target=spin_telemetry, daemon=True)
    telemetry_thread.start()
    recorder = RosbagEpisodeRecorder(
        node=node,
        output_dir=node.output_dir,
        bag_prefix=node.bag_prefix,
        topics=node.topic_names,
        stop_timeout_sec=node.stop_timeout_sec,
        rosbag_record_args=tuple(node.rosbag_record_args),
        default_qos=node.rosbag_record_default_qos,
        provenance=node.config.provenance,
        preflight=node.preflight_failures,
        postflight=node.postflight,
    )
    controller = CollectorController(node, recorder)
    control_server = CollectorControlServer(
        (node.control_bind_host, node.control_port), controller
    )
    control_server.start_in_thread()

    try:
        with KeyboardInterface() as keyboard:
            node.get_logger().info(f"Output directory: {node.output_dir}")
            node.get_logger().info(f"Configured topics: {len(node.topic_names)}")
            node.get_logger().info(
                f"UI control: {node.control_bind_host}:{node.control_port}"
            )
            if not keyboard.enabled:
                node.get_logger().warn("stdin is not a TTY; keyboard shortcuts are disabled.")
            if _wait_for_required_topics(node):
                controller.set_ready()
                _log_ready_banner(node)

            while rclpy.ok():
                key = keyboard.get_key()
                if key in {"l", "L"}:
                    _toggle_recording(node, controller)
                elif key in {"d", "D"}:
                    try:
                        controller.discard()
                    except RuntimeError as error:
                        node.get_logger().warn(str(error))
                elif key == " ":
                    try:
                        controller.mark_milestone()
                    except (RuntimeError, OSError) as error:
                        node.get_logger().warn(str(error))
                if recorder.current_bag_dir is not None and not recorder.active:
                    controller.reconcile_exited_recorder()
                time.sleep(0.05)
    except KeyboardInterrupt:
        if recorder.active:
            node.get_logger().info("Shutting down. Stopping active rosbag recording...")
            controller.stop_if_present(interrupted=True)
        else:
            node.get_logger().info("Shutting down.")
    finally:
        # SIGTERM asks rclpy to stop without necessarily raising
        # KeyboardInterrupt. Always close a live bag before destroying ROS.
        try:
            controller.stop_if_present(interrupted=True)
        except Exception as error:
            node.get_logger().error(f'Failed to finalize interrupted recording: {error}')
        control_server.shutdown()
        control_server.server_close()
        telemetry_executor.shutdown()
        telemetry_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _toggle_recording(
    node: RosbagDataCollectorNode,
    controller: CollectorController,
) -> None:
    if controller.status()["active"]:
        controller.stop()
        _log_ready_banner(node)
        return

    controller.start()


def _log_ready_banner(node: RosbagDataCollectorNode) -> None:
    node.get_logger().info("============================================================")
    node.get_logger().info("READY: 采集器已准备好，可以开始录制。")
    node.get_logger().info("  L      开始录制 / 停止并校验当前 episode")
    node.get_logger().info("  SPACE  记录中间完成标记（继续录制）")
    node.get_logger().info("  D      将最近的 episode 标记为 discarded（不会删除）")
    node.get_logger().info("  Ctrl-C 退出采集程序；录制中退出会标记为 interrupted")
    node.get_logger().info("============================================================")


def _wait_for_required_topics(
    node: RosbagDataCollectorNode,
    *,
    stable_sec: float = 2.0,
    poll_sec: float = 0.1,
    status_interval_sec: float = 5.0,
) -> bool:
    """Wait until every required topic has passed preflight continuously.

    Camera drivers continue printing initialization messages after the collector
    process starts.  Keeping the operator banner behind this gate makes READY
    mean that the complete configured input graph is present, rather than only
    that the collector process itself has entered its keyboard loop.
    """
    node.get_logger().info(
        "WAITING: 正在等待机械臂、Wuji 手和相机数据源准备完成..."
    )
    ready_since: float | None = None
    last_status_at = float("-inf")
    previous_failures: tuple[str, ...] | None = None

    while rclpy.ok():
        failures = node.preflight_failures()
        now = time.monotonic()
        if failures:
            ready_since = None
            if (
                failures != previous_failures
                or now - last_status_at >= status_interval_sec
            ):
                node.get_logger().info(
                    "Still waiting for required topics: " + "; ".join(failures)
                )
                last_status_at = now
        else:
            if ready_since is None:
                ready_since = now
                node.get_logger().info(
                    f"All required topics found; confirming stability for {stable_sec:.1f}s..."
                )
            elif now - ready_since >= stable_sec:
                return True

        previous_failures = failures
        time.sleep(poll_sec)
    return False


def _signal_process_group(process: subprocess.Popen[bytes], sig: signal.Signals) -> None:
    try:
        os.killpg(process.pid, sig)
    except ProcessLookupError:
        return


def _get_string_parameter(node: Node, name: str, default: str) -> str:
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    value = str(node.get_parameter(name).value or "").strip()
    if not value:
        raise ValueError(f"ROS parameter '{name}' must be a non-empty string.")
    return value


def _get_positive_int_parameter(node: Node, name: str, default: int) -> int:
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    value = int(node.get_parameter(name).value)
    if value <= 0 or value > 65_535:
        raise ValueError(f"ROS parameter '{name}' must be in 1..65535.")
    return value


def _terminal_success(text: str, *, color_enabled: bool | None = None) -> str:
    """Render a successful operator-facing message green on an attached TTY."""
    if color_enabled is None:
        color_enabled = sys.stdout.isatty() or sys.stderr.isatty()
    if not color_enabled:
        return text
    return f"\033[1;32m{text}\033[0m"


def _get_positive_float_parameter(node: Node, name: str, default: float) -> float:
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    value = float(node.get_parameter(name).value)
    if value <= 0.0:
        raise ValueError(f"ROS parameter '{name}' must be positive.")
    return value


def _get_string_list_parameter(node: Node, name: str, default: list[str]) -> tuple[str, ...]:
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    value = node.get_parameter(name).value
    if value is None:
        return ()
    if isinstance(value, str):
        return (value,)
    if not isinstance(value, (list, tuple)):
        raise ValueError(f"ROS parameter '{name}' must be a string list.")
    return tuple(_clean_option(item, name) for item in value)


def _get_parameter_prefix_values(node: Node, prefix: str) -> dict[str, Any]:
    values: dict[str, Any] = {}
    for name, parameter in node.get_parameters_by_prefix(prefix).items():
        if not name:
            continue
        values[name] = parameter.value
    return values


def _clean_option(value: Any, parameter_name: str) -> str:
    option = str(value or "").strip()
    if not option:
        raise ValueError(f"ROS parameter '{parameter_name}' cannot contain empty strings.")
    return option


def _has_qos_overrides_arg(args: list[str]) -> bool:
    return "--qos-profile-overrides-path" in args


def _write_topic_qos_overrides_file(
    *,
    topics: tuple[str, ...],
    qos: dict[str, Any],
) -> Path:
    with tempfile.NamedTemporaryFile(
        "w",
        prefix="teleop_rosbag_qos_",
        suffix=".yaml",
        delete=False,
    ) as file:
        file.write(_topic_qos_overrides_yaml(topics=topics, qos=qos))
        return Path(file.name)


def _topic_qos_overrides_yaml(
    *,
    topics: tuple[str, ...],
    qos: dict[str, Any],
) -> str:
    if not topics:
        raise ValueError("Cannot generate rosbag QoS overrides without topics.")
    if not qos:
        raise ValueError("Cannot generate rosbag QoS overrides without QoS settings.")

    lines: list[str] = []
    for topic in topics:
        clean_topic = _clean_option(topic, "topics")
        lines.append(f"{clean_topic}:")
        # /tf_static publishers use transient-local durability: a volatile
        # subscription misses transforms published before recording begins.
        topic_qos = dict(qos)
        if clean_topic.startswith('/devices/') and clean_topic.endswith('/color/image_h264'):
            # Encoder flush can publish its delayed GOP frames at once.
            topic_qos['depth'] = max(int(topic_qos.get('depth', 0)), 128)
        if clean_topic in ("/tf_static", "/devices/fr3_dual/state/diagnostics"):
            topic_qos["durability"] = "transient_local"
        for key in sorted(topic_qos):
            clean_key = _clean_qos_key(key)
            lines.append(f"  {clean_key}: {_format_yaml_scalar(topic_qos[key])}")
    lines.append("")
    return "\n".join(lines)


def _clean_qos_key(value: Any) -> str:
    key = str(value or "").strip()
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key):
        raise ValueError(f"Invalid QoS override key: {value!r}")
    return key


def _format_yaml_scalar(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return str(value)
    text = str(value or "").strip()
    if not text:
        raise ValueError("QoS override values cannot be empty.")
    return text


if __name__ == "__main__":
    main()
