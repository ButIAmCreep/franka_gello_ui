import json
import os
from pathlib import Path
import zipfile

import yaml
from teleop_data_collector import archive_compliance as compliance


def test_scope_observations_do_not_block_a_structurally_complete_archive(tmp_path, monkeypatch):
    monkeypatch.setattr(compliance, "REQUIRED_TOPICS", {})
    monkeypatch.setattr(compliance, "REQUIRED_FILES", ())
    monkeypatch.setattr(compliance, "RAW_CAMERA_TOPICS", frozenset())
    monkeypatch.setattr(compliance, "NONCANONICAL_RUNTIME_TOPICS", frozenset())
    data_root = tmp_path / "data"
    episode = data_root / "bags/local_dual/20261201/session1/episode0"
    episode.mkdir(parents=True)
    shared = episode.parent / "_shared"
    config_dir = shared / "configs"
    calibration_dir = shared / "calibration"
    config_dir.mkdir(parents=True)
    calibration_dir.mkdir(parents=True)
    device_file = shared / "devices.yaml"
    device_file.write_text("devices: []\n")
    calibration_file = calibration_dir / "calibration.zip"
    calibration_file.write_bytes(b"calibration")
    model_dir = data_root / "assets/models/fr3_v1"
    model_dir.mkdir(parents=True)
    (model_dir / "robot.urdf").write_text("<robot/>\n")
    bundle = config_dir / "writer.zip"
    writer = {
        "noChunking": False, "noChunkCRC": False, "noSummaryCRC": False,
        "noMessageIndex": False, "noChunkIndex": False, "noSummary": False,
        "noStatistics": False, "compression": "Zstd", "forceCompression": True,
    }
    with zipfile.ZipFile(bundle, "w") as archive:
        archive.writestr("local_dual_mcap_writer.yaml", yaml.safe_dump(writer))
    assets = {
        "model_ref": {
            "path": os.path.relpath(model_dir, episode),
            "sha256": compliance._tree_sha256(model_dir),
            "digest_scope": "sorted_relative_paths_sizes_and_file_sha256",
        },
        "calibration_ref": {
            "path": "../_shared/calibration/calibration.zip",
            "sha256": compliance._sha256(calibration_file),
        },
        "devices_ref": {
            "path": "../_shared/devices.yaml",
            "sha256": compliance._sha256(device_file),
        },
        "config_ref": {
            "path": "../_shared/configs/writer.zip",
            "sha256": compliance._sha256(bundle),
        },
    }
    (episode / "episode.json").write_text(json.dumps({
        "schema_version": 1, "episode_id": episode.name, "episode_uid": "uid-0",
        "session_id": "session1", "recording_id": "recording0", "task_id": "task0",
        "task_description": "test", "task_result": "unknown", "source_type": "teleoperator",
        "source_id": "gello", "start_time_ns": 100, "end_time_ns": 200,
        "end_reason": "operator_stop", "recorder": {"name": "test", "version": "1", "commit": "abc"},
        "assets": assets,
    }))
    depth_topic = "/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth"
    (episode / "data.mcap").write_bytes(b"mcap")
    (episode / "metadata.yaml").write_text(yaml.safe_dump({
        "rosbag2_bagfile_information": {
            "storage_identifier": "mcap",
            "relative_file_paths": ["data.mcap"],
            "topics_with_message_count": [{"topic_metadata": {
                "name": depth_topic, "type": "sensor_msgs/msg/CompressedImage"
            }, "message_count": 1}],
        }
    }))
    streams = {topic: {"video": {"bitstream": {}}} for topic in (
        "/devices/orbbec_head/cameras/head/color/image_h264",
        "/devices/orbbec_left/cameras/wrist_left/color/image_h264",
        "/devices/orbbec_right/cameras/wrist_right/color/image_h264",
    )}
    streams[depth_topic] = {"message_count": 1}

    result = compliance.inspect_archive_structure(episode, validation_report={"streams": streams})

    assert result["issues"] == []
    assert result["status"] == "complete"
    assert any("clock offsets" in item for item in result["observations"])
    assert any("static TF" in item for item in result["observations"])
