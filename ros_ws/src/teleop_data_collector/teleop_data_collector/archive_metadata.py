"""Create native-archive provenance and immutable shared-asset snapshots."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
import zipfile

import yaml

from .archive_h264 import DEFAULT_ARCHIVE_H264_PRESET


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def _tree_sha256(root: Path) -> str:
    """Hash a directory by sorted relative paths and file content hashes."""
    digest = hashlib.sha256()
    for path in sorted(Path(root).rglob("*")):
        if path.is_symlink():
            raise ValueError(f"shared asset tree contains a symlink: {path}")
        if path.is_file():
            relative = path.relative_to(root).as_posix()
            digest.update(relative.encode("utf-8") + b"\0")
            digest.update(str(path.stat().st_size).encode("ascii") + b"\0")
            digest.update(_sha256(path).encode("ascii") + b"\n")
    return digest.hexdigest()


def _copy_tree(source: Path, destination: Path) -> None:
    source = Path(source)
    if source.is_symlink() or not source.is_dir():
        raise ValueError(f"shared asset source must be a directory: {source}")
    destination.mkdir(parents=True, exist_ok=False)
    for path in sorted(source.rglob("*")):
        if path.is_symlink():
            raise ValueError(f"shared asset tree contains a symlink: {path}")
        relative = path.relative_to(source)
        target = destination / relative
        if path.is_dir():
            target.mkdir(parents=True, exist_ok=True)
        elif path.is_file():
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(path, target)


def _snapshot_model(repo: Path, data_root: Path, session_root: Path) -> dict[str, str]:
    """Store the robot description and its Franka meshes once per model version."""
    model_source = repo / "ros_ws/src/lychee_fr3_description"
    package_xml = model_source / "package.xml"
    package = ET.parse(package_xml).getroot()
    package_name = package.findtext("name") or "lychee_fr3_description"
    package_version = package.findtext("version") or "unknown"
    if package_version == "unknown":
        raise ValueError(f"robot model package has no version: {package_xml}")

    # Prefer the exact vendored source checkout (including meshes); fall back
    # to the active ROS install when the runtime image does not retain sources.
    franka_source = Path("/opt/vendor_ws/src/franka_description")
    if not franka_source.is_dir():
        from ament_index_python.packages import get_package_share_directory
        franka_source = Path(get_package_share_directory("franka_description"))
    model_name = f"{package_name}_{package_version}"
    models_root = Path(data_root) / "assets/models"
    models_root.mkdir(parents=True, exist_ok=True)
    destination = models_root / model_name
    sources = ((model_source, package_name), (franka_source, "franka_description"))

    if destination.exists():
        expected_digest = _tree_sha256(destination)
        for source, _ in sources:
            if source.is_symlink() or not source.is_dir():
                raise ValueError(f"robot model source is unavailable: {source}")
        staging = Path(tempfile.mkdtemp(prefix=f".{model_name}-check-", dir=models_root))
        try:
            for source, arcname in sources:
                _copy_tree(source, staging / arcname)
            if _tree_sha256(staging) != expected_digest:
                raise RuntimeError(
                    f"model snapshot {destination} differs from the installed sources; "
                    "bump the description package version before recording"
                )
        finally:
            shutil.rmtree(staging, ignore_errors=True)
        destination.chmod(destination.stat().st_mode | 0o055)
        model_hash = expected_digest
    else:
        staging = Path(tempfile.mkdtemp(prefix=f".{model_name}-", dir=models_root))
        try:
            staging.chmod(0o755)
            for source, arcname in sources:
                _copy_tree(source, staging / arcname)
            model_hash = _tree_sha256(staging)
            os.replace(staging, destination)
        finally:
            shutil.rmtree(staging, ignore_errors=True)

    return {
        "path": os.path.relpath(destination, start=Path(session_root) / "__episode__"),
        "sha256": model_hash,
        "digest_scope": "sorted_relative_paths_sizes_and_file_sha256",
    }


def _add_source(archive: zipfile.ZipFile, source: Path, arcname: str) -> None:
    if source.is_symlink():
        raise ValueError(f"shared asset source must not be a symlink: {source}")
    if source.is_file():
        files = ((source, arcname),)
    elif source.is_dir():
        tree = tuple(source.rglob("*"))
        if any(item.is_symlink() for item in tree):
            raise ValueError(f"shared asset directory contains a symlink: {source}")
        files = tuple(
            (item, f"{arcname}/{item.relative_to(source).as_posix()}")
            for item in sorted(tree)
            if item.is_file()
        )
    else:
        raise FileNotFoundError(source)
    for path, name in files:
        info = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
        info.compress_type = zipfile.ZIP_DEFLATED
        info.external_attr = 0o100644 << 16
        archive.writestr(info, path.read_bytes())


def _bundle(shared: Path, category: str, name: str,
            sources: tuple[tuple[Path, str], ...]) -> dict[str, str]:
    destination_dir = shared / category
    destination_dir.mkdir(parents=True, exist_ok=True)
    fd, temporary_name = tempfile.mkstemp(prefix=f".{name}-", suffix=".zip", dir=destination_dir)
    os.close(fd)
    temporary = Path(temporary_name)
    try:
        with zipfile.ZipFile(temporary, "w", compression=zipfile.ZIP_DEFLATED,
                             compresslevel=6) as archive:
            for source, arcname in sources:
                _add_source(archive, source, arcname)
        digest = _sha256(temporary)
        destination = destination_dir / f"{name}_{digest[:16]}.zip"
        if destination.exists():
            if _sha256(destination) != digest:
                raise RuntimeError(f"shared asset hash collision: {destination}")
            destination.chmod(destination.stat().st_mode | 0o044)
            temporary.unlink()
        else:
            temporary.chmod(0o644)
            os.replace(temporary, destination)
        return {"path": f"../_shared/{category}/{destination.name}", "sha256": digest}
    finally:
        temporary.unlink(missing_ok=True)


def _read_yaml(path: Path) -> dict:
    value = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"expected a YAML mapping: {path}")
    return value


def _yaml_bytes(value: dict) -> bytes:
    return yaml.safe_dump(value, sort_keys=False, allow_unicode=True).encode("utf-8")


def _atomic_yaml(path: Path, value: dict) -> None:
    temporary = path.with_name(f".{path.name}.tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        stream.write(_yaml_bytes(value).decode("utf-8"))
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def _snapshot_camera_config(source: Path, destination: Path) -> None:
    source, destination = Path(source), Path(destination)
    if source.is_symlink() or not source.is_file():
        raise ValueError(f"camera driver config must be a regular file: {source}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        if destination.is_symlink() or _sha256(source) != _sha256(destination):
            raise RuntimeError(
                f"camera driver config changed within this session: {destination}"
            )
        destination.chmod(destination.stat().st_mode | 0o044)
        return
    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{destination.name}-", suffix=".tmp", dir=destination.parent
    )
    os.close(fd)
    temporary = Path(temporary_name)
    try:
        shutil.copyfile(source, temporary)
        with temporary.open("rb") as stream:
            os.fsync(stream.fileno())
        temporary.chmod(0o644)
        os.replace(temporary, destination)
    finally:
        temporary.unlink(missing_ok=True)


def _camera_inventory(devices: dict, camera_config: Path, camera_config_dir: Path,
                      video_profile: Path, shared_config_dir: Path) -> dict:
    deployment = _read_yaml(camera_config)
    profiles = _read_yaml(video_profile).get("cameras")
    if not isinstance(profiles, dict):
        raise ValueError("archive video profile must contain a cameras mapping")
    cameras = deployment.get("camera_bringup")
    if not isinstance(cameras, dict):
        raise ValueError("camera deployment has no camera_bringup mapping")

    role_for_semantic = {"head": "head", "left_wrist": "wrist_left",
                         "right_wrist": "wrist_right"}
    inventory = devices.get("cameras")
    if not isinstance(inventory, dict):
        raise ValueError("devices.yaml has no cameras mapping")
    # Local setup historically called these left_wrist/right_wrist, while the
    # archive contract and H.264 profile use wrist_left/wrist_right. Normalize
    # the inventory once so every emitted shared asset uses canonical roles.
    for alias, canonical in (("left_wrist", "wrist_left"),
                             ("right_wrist", "wrist_right")):
        if alias in inventory:
            if canonical in inventory:
                raise ValueError(
                    f"devices.yaml declares both {alias} and {canonical} camera roles"
                )
            inventory[canonical] = inventory.pop(alias)
    configured_roles = set()
    for camera_name in ("cam0", "cam1", "cam2"):
        entry = cameras.get(camera_name)
        if not isinstance(entry, dict):
            raise ValueError(f"camera deployment is missing {camera_name}")
        semantic = str(entry.get("semantic", ""))
        role = role_for_semantic.get(semantic)
        if role is None or role in configured_roles:
            raise ValueError(f"unknown or duplicate camera semantic: {semantic!r}")
        configured_roles.add(role)
        profile = profiles.get(role)
        camera_device = inventory.get(role)
        if not isinstance(profile, dict) or not isinstance(camera_device, dict):
            raise ValueError(f"camera/profile inventory is incomplete for {role}")
        if str(camera_device.get("serial", "")) != str(entry.get("serial_number", "")):
            raise ValueError(f"{camera_name} serial differs from devices.yaml for {role}")

        config_name = str(entry.get("config_file", ""))
        if not config_name or Path(config_name).name != config_name:
            raise ValueError(f"{camera_name} has an invalid config_file")
        config_source = Path(camera_config_dir) / config_name
        params = _read_yaml(config_source)
        _snapshot_camera_config(config_source, Path(shared_config_dir) / config_name)
        width, height, fps = (profile.get("width"), profile.get("height"), profile.get("fps"))
        if (width, height, fps) != (params.get("color_width"), params.get("color_height"),
                                    params.get("color_fps")):
            raise ValueError(f"{camera_name} archive profile differs from its driver dimensions/rate")
        if params.get("enable_color") is not True:
            raise ValueError(f"{camera_name} colour stream is disabled")

        camera_device.update({"sensor_id": role, "semantic": semantic,
                              "driver_config_file": f"configs/{config_name}"})
        camera_device["color"] = {
            "width": int(width), "height": int(height), "frame_rate_hz": int(fps),
            "input_encoding": None,
            "input_encoding_null_reason": "captured from the encoder input when the episode is closed",
            "upstream_codec": (params.get("color_format")
                               if params.get("color_format") not in (None, "ANY") else None),
            "upstream_codec_null_reason": (
                None if params.get("color_format") not in (None, "ANY") else
                "driver config requests automatic format selection; ROS Image does not expose source codec"
            ),
            "driver_requested_format": params.get("color_format"),
            "auto_exposure": params.get("enable_color_auto_exposure"),
            "exposure_driver_value": params.get("color_exposure"),
            "gain_driver_value": params.get("color_gain"),
            "archive": {
                "codec": "libx264", "preset": DEFAULT_ARCHIVE_H264_PRESET,
                "pixel_format": "yuv420p",
                "crf": 18 if role == "head" else 16, "gop": 30, "closed_gop": True,
                "b_frames": 0, "color_range": profile.get("color_range"),
                "matrix": profile.get("matrix"), "primaries": profile.get("primaries"),
                "transfer": profile.get("transfer"), "color_source": profile.get("color_source"),
            },
        }
        if params.get("enable_depth") is True:
            camera_device["depth"] = {
                "width": params.get("depth_width"), "height": params.get("depth_height"),
                "frame_rate_hz": params.get("depth_fps"), "input_encoding": params.get("depth_format"),
                "unit": "mm", "invalid_value": 0,
            }

    if configured_roles != set(profiles) or configured_roles != set(inventory):
        raise ValueError("camera deployment, profile and devices.yaml roles must match")
    return inventory


def _write_clock_mapping(path: Path, record_config: Path) -> None:
    config = _read_yaml(record_config)
    params = (config.get("teleop_data_collector") or {}).get("ros__parameters") or {}
    origins = (params.get("device_identities") or {})
    unix_reference_ns = time.time_ns()
    raw_reference = time.monotonic_ns()

    def unknown_mapping(source_clock_id: str, reason: str) -> dict:
        return {
            "source_clock_id": source_clock_id,
            "method": None,
            "valid_from_ns": None,
            "raw_reference": None,
            "unix_reference_ns": None,
            "scale_ns_per_tick": None,
            "sync_state": "unknown",
            "uncertainty_ns": None,
            "method_null_reason": reason,
            "offset_null_reason": reason,
        }

    payload = {
        "schema_version": 1,
        "policy": params.get("timestamp_policy", "preserve_source_header_and_bag_receive_time"),
        "source_clock_id": "host.monotonic_ns",
        "method": "monotonic_anchor",
        "valid_from_ns": unix_reference_ns,
        "raw_reference": raw_reference,
        "unix_reference_ns": unix_reference_ns,
        "scale_ns_per_tick": 1.0,
        "sync_state": "unknown",
        "uncertainty_ns": None,
        "null_reason": "The host anchor is sampled locally; NTP/PTP lock and uncertainty were not measured.",
        "streams": {
            "orbbec_cameras": unknown_mapping(
                "orbbec.camera_global",
                "The camera global clock to host UTC offset was not measured.",
            ),
            "gello_arms": {
                **unknown_mapping(
                    "gello.bridge_receive",
                    "GELLO timestamps are bridge receive time, not hardware capture time.",
                ),
                "timestamp_origin": origins.get("gello_arm_source_time_origin"),
            },
            "franka_hand": {
                **unknown_mapping(
                    "franka_hand.monotonic",
                    "The monotonic-to-ROS conversion is estimated at receipt; its offset was not measured.",
                ),
                "timestamp_origin": origins.get("right_hand_source_time_origin"),
            },
            "franka_arms": unknown_mapping(
                "franka.ros_header",
                "The robot header clock to host UTC offset was not measured.",
            ),
        },
    }
    _atomic_yaml(path, payload)


def _recording_channel_policies(record_config: Path) -> dict[str, dict[str, Any]]:
    """Map configured recorder channels to enabled/optional archive declarations."""
    document = _read_yaml(record_config)
    collector = document.get("teleop_data_collector") or {}
    params = collector.get("ros__parameters") or {}
    if not isinstance(params, dict):
        raise ValueError("record config ros__parameters must be a mapping")
    policies: dict[str, dict[str, Any]] = {}
    for section in ("topics", "static_topics"):
        entries = params.get(section) or {}
        if not isinstance(entries, dict):
            raise ValueError(f"record config {section} must be a mapping")
        for name, entry in entries.items():
            if not isinstance(entry, dict):
                raise ValueError(f"record config {section}.{name} must be a mapping")
            topic, type_name = entry.get("topic"), entry.get("type")
            if not isinstance(topic, str) or not topic.startswith("/") or not isinstance(type_name, str):
                raise ValueError(f"record config {section}.{name} has an invalid topic or type")
            if topic in policies:
                raise ValueError(f"record config declares duplicate topic {topic}")
            required = entry.get("required", True)
            if not isinstance(required, bool):
                raise ValueError(f"record config {section}.{name}.required must be boolean")
            policies[topic] = {
                "type": type_name,
                "recording": "enabled" if required else "optional",
            }
    return policies


def prepare_shared_assets(
    repo_root: Path,
    output_root: Path,
    camera_config: Path,
    record_config: Path,
    video_profile: Path,
    data_root: Path,
    camera_config_dir: Path,
) -> dict[str, dict[str, str]]:
    repo = Path(repo_root).resolve()
    session_root = Path(output_root).resolve()
    shared = session_root / "_shared"
    shared.mkdir(parents=True, exist_ok=True)
    devices_path = repo / "config/local_dual/devices.yaml"
    left_baseline = repo / "config/local_dual/left-baseline"
    right_mapping = repo / "config/local_dual/right-proposed.yaml"
    hand_config = repo / "config/local_dual/franka-hand.yaml"
    workcell = repo / "config/local_dual/workcell-dual.yaml"
    generated_gello = repo / "config/local_dual/gello-runtime.yaml"
    writer = repo / "data_collection/config/local_dual_mcap_writer.yaml"

    devices = _read_yaml(devices_path)
    _camera_inventory(
        devices, camera_config, camera_config_dir, video_profile, shared / "configs"
    )
    arm_joints_left = [f"left_fr3v2_joint{index}" for index in range(1, 8)]
    arm_joints_right = [f"right_fr3v2_joint{index}" for index in range(1, 8)]
    channel_specs = [
        {"topic": "/devices/fr3_left/state/joints", "type": "sensor_msgs/msg/JointState", "origin": "measured"},
        {"topic": "/devices/fr3_right/state/joints", "type": "sensor_msgs/msg/JointState", "origin": "measured"},
        {"topic": "/devices/fr3_left/action/command", "type": "sensor_msgs/msg/JointState", "origin": "command"},
        {"topic": "/devices/fr3_right/action/command", "type": "sensor_msgs/msg/JointState", "origin": "command"},
        {"topic": "/devices/gello_left/action/source", "type": "sensor_msgs/msg/JointState", "origin": "operator_source"},
        {"topic": "/devices/gello_right/action/source", "type": "sensor_msgs/msg/JointState", "origin": "operator_source"},
        {"topic": "/devices/gello_right_gripper/action/source", "type": "sensor_msgs/msg/JointState", "origin": "operator_source"},
        {"topic": "/devices/franka_hand_right/state/gripper/width", "type": "sensor_msgs/msg/JointState", "origin": "measured"},
        {"topic": "/devices/franka_hand_right/state/gripper/engaged", "type": "sensor_msgs/msg/JointState", "origin": "derived"},
        {"topic": "/devices/franka_hand_right/action/command", "type": "sensor_msgs/msg/JointState", "origin": "command"},
        {"topic": "/recording/events", "type": "std_msgs/msg/String", "origin": "action_event",
         "event_types": ["franka_hand_accepted", "franka_hand_result"]},
        {"topic": "/devices/fr3_dual/state/diagnostics", "type": "diagnostic_msgs/msg/DiagnosticArray", "origin": "derived"},
        {"topic": "/tf", "type": "tf2_msgs/msg/TFMessage", "origin": "measured"},
        {"topic": "/tf_static", "type": "tf2_msgs/msg/TFMessage", "origin": "static_transform"},
        {"topic": "/devices/orbbec_head/cameras/head/color/image_h264", "type": "foxglove_msgs/msg/CompressedVideo", "origin": "encoded"},
        {"topic": "/devices/orbbec_left/cameras/wrist_left/color/image_h264", "type": "foxglove_msgs/msg/CompressedVideo", "origin": "encoded"},
        {"topic": "/devices/orbbec_right/cameras/wrist_right/color/image_h264", "type": "foxglove_msgs/msg/CompressedVideo", "origin": "encoded"},
        {"topic": "/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth", "type": "sensor_msgs/msg/CompressedImage", "origin": "lossless_rvl"},
        {"topic": "/devices/orbbec_head/cameras/head/color/camera_info", "type": "sensor_msgs/msg/CameraInfo", "origin": "calibration"},
        {"topic": "/devices/orbbec_head/cameras/head/depth/camera_info", "type": "sensor_msgs/msg/CameraInfo", "origin": "calibration"},
        {"topic": "/devices/orbbec_left/cameras/wrist_left/color/camera_info", "type": "sensor_msgs/msg/CameraInfo", "origin": "calibration"},
        {"topic": "/devices/orbbec_right/cameras/wrist_right/color/camera_info", "type": "sensor_msgs/msg/CameraInfo", "origin": "calibration"},
    ]
    policies = _recording_channel_policies(record_config)
    declared_topics = {channel["topic"] for channel in channel_specs}
    if declared_topics != set(policies):
        missing = sorted(set(policies) - declared_topics)
        unconfigured = sorted(declared_topics - set(policies))
        raise ValueError(
            f"archive channel declarations differ from record config; missing={missing}, "
            f"unconfigured={unconfigured}"
        )

    profiles = _read_yaml(video_profile).get("cameras") or {}
    profile_by_topic = {}
    for role, profile in profiles.items():
        if not isinstance(profile, dict) or not isinstance(profile.get("output_topic"), str):
            raise ValueError(f"archive video profile has an invalid output topic for {role}")
        profile_by_topic[profile["output_topic"]] = (role, profile)

    camera_role_topics = {
        "/devices/orbbec_head/cameras/head/color/camera_info": "head",
        "/devices/orbbec_head/cameras/head/depth/camera_info": "head",
        "/devices/orbbec_left/cameras/wrist_left/color/camera_info": "wrist_left",
        "/devices/orbbec_right/cameras/wrist_right/color/camera_info": "wrist_right",
        "/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth": "head",
    }
    grouped_channels: dict[str, list[dict[str, Any]]] = {}
    for channel in channel_specs:
        topic = channel["topic"]
        policy = policies[topic]
        if channel["type"] != policy["type"]:
            raise ValueError(
                f"record config type differs from archive declaration for {topic}: "
                f"{policy['type']} != {channel['type']}"
            )
        channel["recording"] = policy["recording"]
        if channel.get("origin") in {"measured", "estimated", "derived"}:
            channel["value_origin"] = channel["origin"]

        video_entry = profile_by_topic.get(topic)
        if video_entry is not None:
            role, profile = video_entry
            channel.update({
                "role": role,
                "crf": 18 if role == "head" else 16,
                "width": int(profile["width"]),
                "height": int(profile["height"]),
                "frame_rate_hz": int(profile["fps"]),
                "color": {
                    "range": profile.get("color_range"),
                    "matrix": profile.get("matrix"),
                    "primaries": profile.get("primaries"),
                    "transfer": profile.get("transfer"),
                    "source": profile.get("color_source"),
                },
            })
        elif topic in camera_role_topics:
            role = camera_role_topics[topic]
            channel["role"] = role
            camera = (devices.get("cameras") or {}).get(role) or {}
            if topic.endswith("/depth/camera_info") or topic.endswith("/compressedDepth"):
                size = camera.get("depth") or {}
                channel["encoding"] = "16UC1; compressedDepth rvl" if topic.endswith("/compressedDepth") else None
            else:
                size = camera.get("color") or {}
            if size.get("width") is not None and size.get("height") is not None:
                channel["width"], channel["height"] = int(size["width"]), int(size["height"])
            if size.get("frame_rate_hz") is not None:
                channel["frame_rate_hz"] = int(size["frame_rate_hz"])

        parts = topic.strip("/").split("/")
        if len(parts) > 1 and parts[0] == "devices":
            device_id = parts[1]
        elif parts and parts[0] == "recording":
            device_id = "recording_system"
        else:
            device_id = "robot_transforms"
        grouped_channels.setdefault(device_id, []).append(channel)

    devices["devices"] = [
        {"device_id": device_id, "channels": sorted(channels, key=lambda item: item["topic"])}
        for device_id, channels in sorted(grouped_channels.items())
    ]
    devices.pop("channels", None)
    devices["action_spaces"] = {
        "left_arm": {"representation": "joint position", "joint_names": arm_joints_left,
                     "unit": "rad", "source_topic": "/devices/gello_left/action/source",
                     "command_topic": "/devices/fr3_left/action/command", "mode": "absolute"},
        "right_arm": {"representation": "joint position", "joint_names": arm_joints_right,
                      "unit": "rad", "source_topic": "/devices/gello_right/action/source",
                      "command_topic": "/devices/fr3_right/action/command", "mode": "absolute"},
        "right_franka_hand": {"representation": "gripper width", "joint_names": ["right_franka_hand_width_m"],
                              "unit": "m", "source_topic": "/devices/gello_right_gripper/action/source",
                              "command_topic": "/devices/franka_hand_right/action/command",
                              "mode": "absolute", "max_width_m": 0.08,
                              "max_speed_m_s": 0.1},
    }

    device_copy = shared / "devices.yaml"
    if device_copy.exists():
        existing_devices = _read_yaml(device_copy)
        for role in ("head", "wrist_left", "wrist_right"):
            previous = ((existing_devices.get("cameras") or {}).get(role) or {}).get("color") or {}
            current = ((devices.get("cameras") or {}).get(role) or {}).get("color") or {}
            for key in ("input_encoding", "observed_step_bytes", "observed_bigendian", "frame_id"):
                if previous.get(key) is not None:
                    current[key] = previous[key]
            if previous.get("input_encoding") is not None:
                current.pop("input_encoding_null_reason", None)
        device_hash = hashlib.sha256(_yaml_bytes(devices)).hexdigest()
        if _sha256(device_copy) != device_hash:
            raise RuntimeError(
                f"shared devices.yaml changed during this session: {device_copy}; "
                "start a new collection session"
            )
    else:
        _atomic_yaml(device_copy, devices)
    device_hash = _sha256(device_copy)

    clock_mapping = shared / "configs/clock_mapping.yaml"
    clock_mapping.parent.mkdir(parents=True, exist_ok=True)
    _write_clock_mapping(clock_mapping, record_config)
    model_ref = _snapshot_model(repo, Path(data_root).resolve(), session_root)
    calibration_ref = _bundle(
        shared, "calibration", "local_dual_calibration",
        ((left_baseline, left_baseline.name), (right_mapping, right_mapping.name),
         (hand_config, hand_config.name)),
    )
    camera_deployment = _read_yaml(camera_config)
    driver_sources = []
    seen_driver_configs = set()
    for entry in (camera_deployment.get("camera_bringup") or {}).values():
        if isinstance(entry, dict) and entry.get("config_file"):
            config_name = entry["config_file"]
            if config_name not in seen_driver_configs:
                driver_sources.append((Path(camera_config_dir) / config_name, config_name))
                seen_driver_configs.add(config_name)
    config_sources = [
        (workcell, workcell.name), (generated_gello, generated_gello.name),
        (hand_config, hand_config.name), (Path(camera_config).resolve(), "cameras.yaml"),
        (Path(record_config).resolve(), "record_local_dual_franka_hand.yaml"),
        (Path(video_profile).resolve(), "archive_video.yaml"), (writer, writer.name),
        (clock_mapping, clock_mapping.name), *driver_sources,
    ]
    config_ref = _bundle(shared, "configs", "local_dual_config", tuple(config_sources))
    return {
        "model_ref": model_ref,
        "calibration_ref": calibration_ref,
        "devices_ref": {"path": f"../_shared/{device_copy.name}", "sha256": device_hash},
        "config_ref": config_ref,
    }


def update_shared_observations(output_root: Path, repo_root: Path,
                               validation_report: dict,
                               video_source_metadata: dict) -> dict[str, dict[str, str]]:
    """Record observed image formats and camera calibration from the finalized bag."""
    shared = Path(output_root) / "_shared"
    devices_path = shared / "devices.yaml"
    devices = _read_yaml(devices_path)
    original_devices = _yaml_bytes(devices)
    inventory_was_observed = all(
        (((devices.get("cameras") or {}).get(role) or {}).get("color") or {}).get("input_encoding") is not None
        for role in ("head", "wrist_left", "wrist_right")
    )
    streams = validation_report.get("streams") or {}
    topic_for_role = {
        "head": "/cam0/color/image_raw",
        "wrist_left": "/cam1/color/image_raw",
        "wrist_right": "/cam2/color/image_raw",
    }
    for role, topic in topic_for_role.items():
        descriptor = video_source_metadata.get(role)
        color = (devices.get("cameras") or {}).get(role, {}).get("color")
        if not isinstance(descriptor, dict) or not isinstance(color, dict):
            raise ValueError(f"camera image metadata is unavailable for {role}")
        if (descriptor.get("width"), descriptor.get("height")) != (color.get("width"), color.get("height")):
            raise ValueError(f"recorded native image size differs from device inventory for {role}")
        previous_encoding = color.get("input_encoding")
        if previous_encoding not in (None, descriptor.get("encoding")):
            raise ValueError(f"recorded input encoding changed during this session for {role}")
        color["input_encoding"] = descriptor.get("encoding")
        color.pop("input_encoding_null_reason", None)
        color["observed_step_bytes"] = descriptor.get("step")
        color["observed_bigendian"] = descriptor.get("is_bigendian")
        color["frame_id"] = descriptor.get("frame_id")
    if inventory_was_observed and _yaml_bytes(devices) != original_devices:
        raise RuntimeError("camera observations changed; choose a new collection directory")
    camera_info_topics = {
        "head_color": "/devices/orbbec_head/cameras/head/color/camera_info",
        "head_depth": "/devices/orbbec_head/cameras/head/depth/camera_info",
        "wrist_left_color": "/devices/orbbec_left/cameras/wrist_left/color/camera_info",
        "wrist_right_color": "/devices/orbbec_right/cameras/wrist_right/color/camera_info",
    }
    calibration = {}
    for name, topic in camera_info_topics.items():
        descriptor = (streams.get(topic) or {}).get("camera_info")
        if not isinstance(descriptor, dict):
            raise ValueError(f"CameraInfo calibration is unavailable for {name}")
        calibration[name] = {"topic": topic, **descriptor}
    calibration_path = shared / "calibration/camera_info.yaml"
    calibration_path.parent.mkdir(parents=True, exist_ok=True)
    if calibration_path.exists():
        if yaml.safe_load(calibration_path.read_text(encoding="utf-8")) != calibration:
            raise RuntimeError("camera calibration changed during this session; start a new session")
    else:
        _atomic_yaml(calibration_path, calibration)

    repo = Path(repo_root)
    calibration_ref = _bundle(
        shared, "calibration", "local_dual_calibration",
        ((repo / "config/local_dual/left-baseline", "left-baseline"),
         (repo / "config/local_dual/right-proposed.yaml", "right-proposed.yaml"),
         (repo / "config/local_dual/franka-hand.yaml", "franka-hand.yaml"),
         (calibration_path, calibration_path.name)),
    )
    # Commit the shared inventory only after all observations and the
    # calibration bundle have been validated successfully.
    _atomic_yaml(devices_path, devices)
    return {
        "devices_ref": {"path": f"../_shared/{devices_path.name}", "sha256": _sha256(devices_path)},
        "calibration_ref": calibration_ref,
    }


def _recorder_identity(repo_root: Path) -> dict[str, str]:
    package = Path(repo_root) / "ros_ws/src/teleop_data_collector/package.xml"
    try:
        version = ET.parse(package).getroot().findtext("version") or "unknown"
    except (OSError, ET.ParseError):
        version = "unknown"
    try:
        commit = subprocess.run(
            ["git", "-c", f"safe.directory={Path(repo_root).resolve()}",
             "-C", str(repo_root), "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True, timeout=3,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        commit = "unknown"
    return {"name": "teleop_data_collector", "version": version, "commit": commit}


def write_episode_metadata(
    bag_dir: Path,
    *,
    repo_root: Path,
    recording_id: str,
    session_id: str,
    assets: dict[str, dict[str, str]],
    interrupted: bool,
    start_time_ns: int | None = None,
    end_time_ns: int | None = None,
) -> Path:
    root = Path(bag_dir)
    metadata = yaml.safe_load((root / "metadata.yaml").read_text(encoding="utf-8"))
    info = metadata["rosbag2_bagfile_information"]
    bag_start_ns = int(info["starting_time"]["nanoseconds_since_epoch"])
    bag_end_ns = bag_start_ns + int(info["duration"]["nanoseconds"])
    if start_time_ns is None or end_time_ns is None:
        start_ns, end_ns = bag_start_ns, bag_end_ns
    else:
        start_ns, end_ns = int(start_time_ns), int(end_time_ns)
    if start_ns <= 0 or end_ns < start_ns:
        raise ValueError("episode source-time boundaries must be positive and increasing")
    task_result = os.environ.get("COLLECTION_TASK_RESULT", "unknown").strip().lower()
    if task_result not in {"success", "failure", "unknown"}:
        raise ValueError("COLLECTION_TASK_RESULT must be success, failure, or unknown")
    payload = {
        "schema_version": 1,
        "episode_id": root.name,
        "episode_uid": recording_id,
        "session_id": session_id or root.parent.name,
        "recording_id": recording_id,
        "task_id": os.environ.get("COLLECTION_TASK_ID", "local_dual_teleop"),
        "task_description": os.environ.get(
            "COLLECTION_TASK_DESCRIPTION", "Dual-arm Franka teleoperation"
        ),
        "task_result": task_result,
        "source_type": "teleoperator",
        "source_id": "gello_dual",
        "start_time_ns": start_ns,
        "end_time_ns": end_ns,
        "end_reason": "interrupted" if interrupted else "operator_stop",
        "recorder": _recorder_identity(repo_root),
        "assets": assets,
    }
    destination = root / "episode.json"
    temporary = destination.with_name(".episode.json.tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        stream.write(json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, destination)
    return destination
