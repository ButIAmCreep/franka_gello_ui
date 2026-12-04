import json
import os
from pathlib import Path
import stat
import yaml

from teleop_data_collector.archive_mcap_files import (
    MAX_UNSHARDED_MCAP_BYTES,
    normalize_mcap_names,
    retime_mcap_publish_times,
    validate_mcap_layout,
)


def write_metadata(bag, names):
    (bag / "metadata.yaml").write_text(yaml.safe_dump({
        "rosbag2_bagfile_information": {
            "storage_identifier": "mcap",
            "relative_file_paths": list(names),
            "files": [{"path": name, "starting_time": {"nanoseconds_since_epoch": i + 1}}
                      for i, name in enumerate(names)],
        }
    }))


def test_normalize_multi_shard_names_and_rosbag_metadata(tmp_path):
    bag = tmp_path / "episode0"
    bag.mkdir()
    for name in ("episode0_0.mcap", "episode0_1.mcap"):
        (bag / name).write_bytes(name.encode())
    write_metadata(bag, ["episode0_0.mcap", "episode0_1.mcap"])

    normalize_mcap_names(bag)

    names = ["data_00000.mcap", "data_00001.mcap"]
    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    assert info["relative_file_paths"] == names
    assert [entry["path"] for entry in info["files"]] == names
    assert [(bag / name).read_bytes() for name in names] == [b"episode0_0.mcap", b"episode0_1.mcap"]
    assert not (bag / "episode0_0.mcap").exists()


def test_normalize_single_shard_to_data_mcap(tmp_path):
    bag = tmp_path / "episode0"
    bag.mkdir()
    (bag / "episode0_0.mcap").write_bytes(b"data")
    write_metadata(bag, ["episode0_0.mcap"])

    normalize_mcap_names(bag)

    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    assert info["relative_file_paths"] == ["data.mcap"]
    assert (bag / "data.mcap").read_bytes() == b"data"


def test_layout_shards_only_above_two_gb():
    assert validate_mcap_layout(["data.mcap"], [MAX_UNSHARDED_MCAP_BYTES]) == ()
    large_single = validate_mcap_layout(["data.mcap"], [MAX_UNSHARDED_MCAP_BYTES + 1])
    assert any("exceeds 2 GB" in issue for issue in large_single)
    proper_shards = validate_mcap_layout(
        ["data_00000.mcap", "data_00001.mcap"],
        [MAX_UNSHARDED_MCAP_BYTES, 1],
    )
    assert proper_shards == ()
    premature_shards = validate_mcap_layout(
        ["data_00000.mcap", "data_00001.mcap"],
        [MAX_UNSHARDED_MCAP_BYTES - 1, 1],
    )
    assert any("does not exceed 2 GB" in issue for issue in premature_shards)
    misnumbered = validate_mcap_layout(["data_00001.mcap", "data_00002.mcap"], [1, 2])
    assert any("contiguous" in issue for issue in misnumbered)


def test_retime_processes_every_shard_before_replacing_sources(tmp_path):
    bag = tmp_path / "episode0"
    bag.mkdir()
    names = ["episode0_0.mcap", "episode0_1.mcap"]
    for name in names:
        (bag / name).write_bytes(name.encode())
    write_metadata(bag, names)
    executable = tmp_path / "retime"
    executable.write_text(
        "#!/usr/bin/env python3\n"
        "import pathlib, sys\n"
        "pathlib.Path(sys.argv[2]).write_bytes(pathlib.Path(sys.argv[1]).read_bytes() + b'-retimed')\n"
        "print(pathlib.Path(sys.argv[1]).name)\n"
    )
    executable.chmod(executable.stat().st_mode | stat.S_IXUSR)

    summary = retime_mcap_publish_times(bag, executable)

    assert all((bag / name).read_bytes() == name.encode() + b"-retimed" for name in names)
    assert all(name in summary for name in names)
    assert not list(bag.glob("*.retimed.mcap"))
