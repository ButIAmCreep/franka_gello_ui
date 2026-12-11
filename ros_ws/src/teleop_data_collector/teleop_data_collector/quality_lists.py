"""Human quality labels, stored as converter-compatible episode number lists."""

from __future__ import annotations

import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import tempfile


DEFAULT_QUALITY_DIR = Path("/home/user/franka_teleop_data/数据分类")
QUALITY_LABELS = ("优等", "一般", "报错", "放弃")
QUALITY_FILES = {"优等": "A", "一般": "B", "报错": "C", "放弃": "C"}


def migrate_quality_lists(directory: Path) -> None:
    """Convert legacy lists under the caller's quality lock, preserving backups."""
    directory = Path(directory)
    letters = {key: directory / f"{key}.txt" for key in ("A", "B", "C")}
    existing = [p.exists() for p in letters.values()]
    if all(existing):
        return
    if any(existing):
        raise ValueError("A/B/C 分类文件不完整，请检查后重试")
    groups = {key: set() for key in letters}
    comments = {key: [] for key in letters}
    for old, key in QUALITY_FILES.items():
        lines, numbers = _read_numbers(directory / f"{old}.txt")
        groups[key].update(numbers)
        comments[key].extend(lines)
    conflicts = (groups['A'] & groups['B']) | (groups['A'] & groups['C']) | (groups['B'] & groups['C'])
    if conflicts:
        raise ValueError("分类编号冲突：" + ", ".join(map(str, sorted(conflicts))))
    legacy = [directory / f"{name}.txt" for name in QUALITY_FILES if (directory / f"{name}.txt").exists()]
    if legacy:
        backup = directory / "旧分类备份"
        backup.mkdir(exist_ok=True)
        for source in legacy:
            target = backup / source.name
            if target.exists() and target.read_bytes() != source.read_bytes():
                raise ValueError(f"已有不同内容的旧分类备份：{target}")
            if not target.exists():
                shutil.copy2(source, target)
    staged = []
    try:
        for key, path in letters.items():
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=directory, prefix='.quality-', delete=False) as stream:
                temp = Path(stream.name)
                staged.append((temp, path))
                stream.write(''.join(line + '\n' for line in comments[key] + [str(n) for n in sorted(groups[key])]))
                stream.flush()
                os.fsync(stream.fileno())
            os.chmod(temp, 0o644)
        for temp, path in staged:
            os.replace(temp, path)
        for old in legacy:
            old.unlink()
    finally:
        for temp, _ in staged:
            temp.unlink(missing_ok=True)


def save_episode_quality(bag_dir: Path, quality: str) -> Path:
    """Store a recording-specific rating outside the checksummed episode."""
    if quality not in QUALITY_LABELS:
        raise ValueError(f"未知数据质量：{quality}")
    bag_dir = Path(bag_dir)
    try:
        identity = json.loads((bag_dir / "episode.json").read_text(encoding="utf-8"))
        uid = identity.get("episode_uid")
    except FileNotFoundError:
        uid = None
    if uid is not None and not isinstance(uid, str):
        raise ValueError("episode.json 中的录制身份无效")
    folder = bag_dir.parent / "_quality"
    folder.mkdir(parents=True, exist_ok=True)
    destination = folder / f"{bag_dir.name}.json"
    fd, temp_name = tempfile.mkstemp(prefix=".quality-", dir=folder)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump({"episode": bag_dir.name, "episode_uid": uid, "quality": quality}, stream, ensure_ascii=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.chmod(temp_name, 0o644)
        os.replace(temp_name, destination)
    finally:
        Path(temp_name).unlink(missing_ok=True)
    return destination


def _read_numbers(path: Path) -> tuple[list[str], set[int]]:
    comments: list[str] = []
    numbers: set[int] = set()
    if not path.exists():
        return comments, numbers
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        content, separator, comment = line.partition("#")
        if separator:
            comments.append("#" + comment)
        for token in re.split(r"[\s,，]+", content.strip()):
            if not token:
                continue
            match = re.fullmatch(r"(?:episode)?(\d+)(?:-(?:episode)?(\d+))?", token)
            if not match:
                raise ValueError(f"{path.name} 中的编号格式无效：{token}")
            start = int(match[1])
            end = int(match[2]) if match[2] is not None else start
            if end < start:
                raise ValueError(f"{path.name} 中的编号范围无效：{token}")
            numbers.update(range(start, end + 1))
    return comments, numbers


def save_quality(directory: Path, episode: str, quality: str) -> Path:
    """Stage all files before replacing any; repeated saves are idempotent.

    A filesystem failure is propagated so callers retain the pending rating and
    can retry. A retry also repairs a partially completed move between lists.
    """
    if quality not in QUALITY_LABELS:
        raise ValueError(f"未知数据质量：{quality}")
    match = re.fullmatch(r".*?(\d+)", episode)
    if not match or "/" in episode or "\\" in episode:
        raise ValueError(f"无法提取数据编号：{episode}")
    number = int(match[1])
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / ".quality.lock").open("a", encoding="utf-8") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        migrate_quality_lists(directory)
        contents = {}
        for label in ("A", "B", "C"):
            path = directory / f"{label}.txt"
            comments, numbers = _read_numbers(path)
            numbers.discard(number)
            if label == QUALITY_FILES[quality]:
                numbers.add(number)
            contents[path] = "".join(
                line + "\n" for line in comments + [str(n) for n in sorted(numbers)]
            )
        staged = []
        try:
            for path, content in contents.items():
                with tempfile.NamedTemporaryFile(
                    mode="w", encoding="utf-8", dir=directory,
                    prefix=".quality-", delete=False,
                ) as stream:
                    temporary = Path(stream.name)
                    staged.append((temporary, path))
                    stream.write(content)
                    stream.flush()
                    os.fsync(stream.fileno())
                os.chmod(temporary, path.stat().st_mode & 0o777 if path.exists() else 0o644)
            for temporary, path in staged:
                os.replace(temporary, path)
        finally:
            for temporary, _ in staged:
                temporary.unlink(missing_ok=True)
    return directory / f"{QUALITY_FILES[quality]}.txt"
