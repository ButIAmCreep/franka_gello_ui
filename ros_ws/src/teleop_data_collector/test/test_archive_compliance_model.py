import os
from teleop_data_collector import archive_compliance


def test_asset_audit_resolves_model_from_shared_data_root(tmp_path):
    data_root = tmp_path / "data"
    episode = data_root / "bags/local_dual/20261201/session1/episode0"
    episode.mkdir(parents=True)
    model = data_root / "assets/models/fr3_v1"
    model.mkdir(parents=True)
    (model / "robot.urdf").write_text("<robot/>")
    shared = episode.parent / "_shared"
    (shared / "calibration").mkdir(parents=True)
    (shared / "configs").mkdir(parents=True)
    (shared / "devices.yaml").write_text("devices: []\n")
    (shared / "calibration/calibration.zip").write_bytes(b"calibration")
    (shared / "configs/config.zip").write_bytes(b"config")
    assets = {
        "model_ref": {"path": os.path.relpath(model, episode),
                      "sha256": archive_compliance._tree_sha256(model),
                      "digest_scope": "sorted_relative_paths_sizes_and_file_sha256"},
        "calibration_ref": {"path": "../_shared/calibration/calibration.zip",
                            "sha256": archive_compliance._sha256(shared / "calibration/calibration.zip")},
        "devices_ref": {"path": "../_shared/devices.yaml",
                         "sha256": archive_compliance._sha256(shared / "devices.yaml")},
        "config_ref": {"path": "../_shared/configs/config.zip",
                        "sha256": archive_compliance._sha256(shared / "configs/config.zip")},
    }
    issues = []

    archive_compliance._verify_asset_references(episode, assets, issues)

    assert issues == []


def test_structural_audit_rejects_oversized_unsharded_mcap(tmp_path):
    import yaml
    bag = tmp_path / "episode0"
    bag.mkdir()
    mcap = bag / "data.mcap"
    with mcap.open("wb") as stream:
        stream.truncate(2_000_000_001)
    (bag / "metadata.yaml").write_text(yaml.safe_dump({
        "rosbag2_bagfile_information": {
            "storage_identifier": "mcap",
            "relative_file_paths": ["data.mcap"],
            "topics_with_message_count": [],
        }
    }))

    result = archive_compliance.inspect_archive_structure(bag)

    assert any("single MCAP exceeds 2 GB" in issue for issue in result["issues"])
