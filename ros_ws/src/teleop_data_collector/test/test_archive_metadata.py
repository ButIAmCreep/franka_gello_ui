from pathlib import Path
import pytest
import yaml

from teleop_data_collector import archive_metadata as metadata


def test_missing_camera_calibration_does_not_change_shared_inventory(tmp_path):
    shared = tmp_path / '_shared'
    shared.mkdir()
    inventory = shared / 'devices.yaml'
    cameras = {role: {'color': {'width': 640, 'height': 400, 'input_encoding': None}}
               for role in ('head', 'wrist_left', 'wrist_right')}
    inventory.write_text(yaml.safe_dump({'cameras': cameras}), encoding='utf-8')
    before = inventory.read_bytes()
    sources = {role: {'width': 640, 'height': 400, 'encoding': 'rgb8',
                      'step': 1920, 'is_bigendian': 0, 'frame_id': role}
               for role in cameras}
    with pytest.raises(ValueError, match='CameraInfo calibration is unavailable'):
        metadata.update_shared_observations(tmp_path, tmp_path, {'streams': {}}, sources)
    assert inventory.read_bytes() == before


def test_model_ref_resolves_from_session_episode(tmp_path, monkeypatch):
    repo = tmp_path / "repo"
    model_source = repo / "ros_ws/src/lychee_fr3_description"
    model_source.mkdir(parents=True)
    (model_source / "package.xml").write_text(
        "<package><name>lychee_fr3_description</name><version>1.2.3</version></package>"
    )
    (model_source / "robot.urdf").write_text("<robot/>")
    vendor_source = tmp_path / "vendor/franka_description"
    vendor_source.mkdir(parents=True)
    (vendor_source / "package.xml").write_text("<package/>")
    (vendor_source / "meshes.stl").write_bytes(b"mesh")

    real_path = metadata.Path
    def mapped_path(value):
        if str(value) == "/opt/vendor_ws/src/franka_description":
            return real_path(vendor_source)
        return real_path(value)
    monkeypatch.setattr(metadata, "Path", mapped_path)

    data_root = tmp_path / "data"
    session_root = data_root / "bags/local_dual/20261201/session1"
    episode_root = session_root / "episode0"
    assets = metadata._snapshot_model(repo, data_root, session_root)

    expected = data_root / "assets/models/lychee_fr3_description_1.2.3"
    assert expected.stat().st_mode & 0o005 == 0o005
    expected.chmod(0o700)
    metadata._snapshot_model(repo, data_root, session_root)
    assert expected.stat().st_mode & 0o005 == 0o005
    for episode_name in ("episode0", "episode7"):
        resolved = (session_root / episode_name / assets["path"]).resolve()
        assert resolved == expected
        assert resolved.is_dir()


def test_shared_bundle_readable_by_other_users(tmp_path):
    source = tmp_path / 'config.yaml'
    source.write_text('value: 1\n')
    shared = tmp_path / '_shared'
    ref = metadata._bundle(shared, 'configs', 'config', ((source, 'config.yaml'),))
    bundle = shared / 'configs' / Path(ref['path']).name
    assert bundle.stat().st_mode & 0o004
    bundle.chmod(0o600)
    metadata._bundle(shared, 'configs', 'config', ((source, 'config.yaml'),))
    assert bundle.stat().st_mode & 0o004


def test_camera_snapshot_readable_when_reused(tmp_path):
    source = tmp_path / 'camera.yaml'
    source.write_text('value: 1\n')
    destination = tmp_path / 'shared' / 'camera.yaml'
    metadata._snapshot_camera_config(source, destination)
    assert destination.stat().st_mode & 0o004
    destination.chmod(0o600)
    metadata._snapshot_camera_config(source, destination)
    assert destination.stat().st_mode & 0o004
