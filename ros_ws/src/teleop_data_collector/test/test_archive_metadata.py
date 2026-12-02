from pathlib import Path

from teleop_data_collector import archive_metadata as metadata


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
    for episode_name in ("episode0", "episode7"):
        resolved = (session_root / episode_name / assets["path"]).resolve()
        assert resolved == expected
        assert resolved.is_dir()
