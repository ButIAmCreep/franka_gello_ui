"""Safe MCAP shard retiming and archive naming helpers (no ROS dependency)."""
from __future__ import annotations

import os
from pathlib import Path
import stat
import subprocess
import uuid
from typing import Sequence

import yaml

MAX_UNSHARDED_MCAP_BYTES = 2_000_000_000


def validate_mcap_layout(relative_paths: Sequence[str], sizes: Sequence[int]) -> tuple[str, ...]:
    """Check the data-format single-file/shard naming and size rules."""
    paths = list(relative_paths)
    file_sizes = list(sizes)
    issues = []
    if not paths:
        return ("MCAP file list must be nonempty",)
    if len(paths) != len(file_sizes):
        return ("MCAP path and size counts differ",)
    if len(paths) == 1:
        if paths[0] != "data.mcap":
            issues.append("single MCAP must be named data.mcap")
        if file_sizes[0] > MAX_UNSHARDED_MCAP_BYTES:
            issues.append("single MCAP exceeds 2 GB and must be sharded")
        return tuple(issues)

    expected = [f"data_{index:05d}.mcap" for index in range(len(paths))]
    if paths != expected:
        issues.append("sharded MCAP names must be contiguous data_00000.mcap sequence")
    if sum(file_sizes) <= MAX_UNSHARDED_MCAP_BYTES:
        issues.append("sharding used although the episode does not exceed 2 GB")
    return tuple(issues)


def _load_bag_metadata(bag_dir: Path):
    root = Path(bag_dir)
    metadata_path = root / "metadata.yaml"
    metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    if not isinstance(metadata, dict):
        raise ValueError("rosbag metadata must be a mapping")
    info = metadata.get("rosbag2_bagfile_information")
    if not isinstance(info, dict):
        raise ValueError("rosbag metadata is missing rosbag2_bagfile_information")
    paths = info.get("relative_file_paths")
    if not isinstance(paths, list) or not paths:
        raise ValueError("rosbag metadata must list at least one MCAP shard")
    if any(not isinstance(name, str) or Path(name).name != name or not name.endswith(".mcap") for name in paths):
        raise ValueError(f"invalid MCAP relative_file_paths: {paths!r}")
    if len(set(paths)) != len(paths):
        raise ValueError("rosbag metadata contains duplicate MCAP paths")
    sources = [root / name for name in paths]
    for source in sources:
        if source.is_symlink() or not source.is_file():
            raise FileNotFoundError(f"MCAP shard is missing or unsafe: {source}")
    return root, metadata_path, metadata, info, paths, sources


def _fsync_directory(path: Path) -> None:
    fd = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _write_metadata(metadata_path: Path, metadata: dict) -> None:
    temporary = metadata_path.with_name(f".{metadata_path.name}.{uuid.uuid4().hex}.tmp")
    try:
        with temporary.open("w", encoding="utf-8") as stream:
            yaml.safe_dump(metadata, stream, sort_keys=False, allow_unicode=True)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, metadata_path)
        _fsync_directory(metadata_path.parent)
    finally:
        temporary.unlink(missing_ok=True)


def normalize_mcap_names(bag_dir: Path) -> str:
    """Use data.mcap or data_00000.mcap names and keep metadata paths in sync."""
    root, metadata_path, metadata, info, paths, sources = _load_bag_metadata(bag_dir)
    if len(paths) == 1:
        desired = ["data.mcap"]
    else:
        desired = [f"data_{index:05d}.mcap" for index in range(len(paths))]
    if paths == desired:
        return "MCAP shard names already comply"
    source_names = set(paths)
    for name in desired:
        if name not in source_names and (root / name).exists():
            raise FileExistsError(root / name)

    token = uuid.uuid4().hex
    staged = []
    moved = []
    metadata_written = False
    original_metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    try:
        for name, source in zip(paths, sources):
            temporary = root / f".{name}.{token}.rename"
            os.replace(source, temporary)
            staged.append((name, temporary))
        for (old_name, temporary), new_name in zip(staged, desired):
            destination = root / new_name
            os.replace(temporary, destination)
            moved.append((old_name, destination))

        mapping = dict(zip(paths, desired))
        info["relative_file_paths"] = desired
        for entry in info.get("files", []) or []:
            if isinstance(entry, dict) and entry.get("path") in mapping:
                entry["path"] = mapping[entry["path"]]
        metadata_written = True
        _write_metadata(metadata_path, metadata)
        return ", ".join(f"{old} -> {new}" for old, new in zip(paths, desired))
    except Exception:
        if metadata_written:
            _write_metadata(metadata_path, original_metadata)
        for old_name, destination in reversed(moved):
            if destination.exists():
                os.replace(destination, root / old_name)
        for old_name, temporary in reversed(staged):
            if temporary.exists():
                os.replace(temporary, root / old_name)
        _fsync_directory(root)
        raise


def retime_mcap_publish_times(bag_dir: Path, executable: Path) -> str:
    """Retime every listed shard, replacing sources only after all outputs succeed."""
    root, _metadata_path, _metadata, _info, paths, sources = _load_bag_metadata(bag_dir)
    executable = Path(executable)
    if not executable.is_file() or not os.access(executable, os.X_OK):
        raise FileNotFoundError(f"MCAP timestamp rewriter is unavailable: {executable}")

    token = uuid.uuid4().hex
    temporary_outputs = []
    backups = {}
    installed = []
    summaries = []
    try:
        for name, source in zip(paths, sources):
            temporary = root / f".{name}.{token}.retimed.mcap"
            result = subprocess.run(
                [str(executable), str(source), str(temporary)],
                capture_output=True, text=True, timeout=900, check=False,
            )
            if result.returncode != 0:
                detail = (result.stderr or result.stdout or "no diagnostic output").strip()
                raise RuntimeError(f"retimer failed for {name} with exit {result.returncode}: {detail}")
            if not temporary.is_file() or temporary.stat().st_size == 0:
                raise RuntimeError(f"retimer returned success without a nonempty output for {name}")
            os.chmod(temporary, stat.S_IMODE(source.stat().st_mode))
            with temporary.open("rb") as stream:
                os.fsync(stream.fileno())
            temporary_outputs.append((source, temporary))
            summaries.append((result.stdout or "").strip())

        for source, _temporary in temporary_outputs:
            backup = root / f".{source.name}.{token}.original.mcap"
            os.replace(source, backup)
            backups[source] = backup
        for source, temporary in temporary_outputs:
            os.replace(temporary, source)
            installed.append(source)
        _fsync_directory(root)
    except Exception:
        for source in reversed(installed):
            source.unlink(missing_ok=True)
        for source, backup in reversed(list(backups.items())):
            if backup.exists():
                os.replace(backup, source)
        _fsync_directory(root)
        raise
    else:
        for backup in backups.values():
            backup.unlink()
        _fsync_directory(root)
        return "; ".join(summaries)
    finally:
        for _source, temporary in temporary_outputs:
            temporary.unlink(missing_ok=True)
