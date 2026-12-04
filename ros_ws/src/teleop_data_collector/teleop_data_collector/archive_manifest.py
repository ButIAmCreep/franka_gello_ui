"""Generate a conservative file inventory for a finished local recording."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path


def _digest(path: Path) -> tuple[int, str]:
    with path.open('rb') as stream:
        before = os.fstat(stream.fileno())
        digest = hashlib.sha256()
        while block := stream.read(1024 * 1024):
            digest.update(block)
        after = os.fstat(stream.fileno())
    if (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns) != (
            after.st_dev, after.st_ino, after.st_size, after.st_mtime_ns):
        raise RuntimeError(f'file changed while calculating SHA-256: {path}')
    return after.st_size, digest.hexdigest()


def _atomic_write(path: Path, data: bytes) -> None:
    temporary = path.with_name('.' + path.name + '.tmp')
    with temporary.open('wb') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def write_manifest(root: Path, *, status: str = "incomplete", reason: str | None = None) -> Path:
    """Write a content inventory with the status decided by archive compliance."""
    if status not in {"incomplete", "complete"}:
        raise ValueError("manifest status must be incomplete or complete")
    root = Path(root)
    files = []
    for current, dirs, names in os.walk(root, followlinks=False):
        parent = Path(current)
        if any((parent / name).is_symlink() for name in dirs + names):
            raise ValueError('symbolic links are not allowed in episode inventories')
        for name in names:
            path = parent / name
            relative = path.relative_to(root).as_posix()
            if relative in {'manifest.json', 'checksums.sha256'}:
                continue
            if '\n' in relative or '\r' in relative or '\\' in relative:
                raise ValueError('unsupported character in episode filename')
            if not path.is_file():
                raise ValueError(f'non-regular episode payload: {relative}')
            size, digest = _digest(path)
            files.append({'path': relative, 'size': size, 'sha256': digest})
    files.sort(key=lambda item: item['path'])
    if not files:
        raise ValueError('cannot inventory an empty episode')
    manifest = {'schema_version': 1, 'status': status, 'files': files}
    if status == "incomplete":
        manifest["reason"] = reason or "native archive compliance has not yet been fully verified"
    manifest_bytes = (json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=True) + '\n').encode()
    _atomic_write(root / 'manifest.json', manifest_bytes)
    entries = [(item['path'], item['sha256']) for item in files]
    entries.append(('manifest.json', hashlib.sha256(manifest_bytes).hexdigest()))
    checksums = ''.join(f'{digest}  {path}\n' for path, digest in sorted(entries)).encode()
    _atomic_write(root / 'checksums.sha256', checksums)
    return root / 'manifest.json'


def write_incomplete_manifest(root: Path) -> Path:
    """Compatibility helper for interrupted or not-yet-audited archives."""
    return write_manifest(root, status="incomplete")


def verify_manifest(root: Path) -> dict:
    """Check inventory and hashes without asserting archive-format compliance."""
    root = Path(root)
    manifest_path = root / 'manifest.json'
    checksum_path = root / 'checksums.sha256'
    if manifest_path.is_symlink() or checksum_path.is_symlink():
        raise ValueError('manifest and checksum files must not be symbolic links')
    manifest_bytes = manifest_path.read_bytes()
    manifest = json.loads(manifest_bytes)
    if not isinstance(manifest, dict):
        raise ValueError('manifest root must be a JSON object')
    if manifest.get('status') not in {'incomplete', 'complete'}:
        raise ValueError('manifest has an invalid status')
    entries = manifest.get('files')
    if not isinstance(entries, list) or not entries:
        raise ValueError('manifest has no payload entries')
    expected = {}
    for entry in entries:
        if not isinstance(entry, dict) or not isinstance(entry.get('path'), str):
            raise ValueError('manifest payload entry must contain a path')
        name = entry['path']
        relative = Path(name)
        if (not isinstance(name, str) or relative.is_absolute() or '..' in relative.parts
                or name in expected or name in {'manifest.json', 'checksums.sha256'}):
            raise ValueError(f'invalid manifest path: {name!r}')
        path = root
        for part in relative.parts:
            path = path / part
            if path.is_symlink():
                raise ValueError(f'symbolic link in payload path: {name}')
        if type(entry.get('size')) is not int or not isinstance(entry.get('sha256'), str):
            raise ValueError(f'invalid size or SHA-256 in manifest entry: {name!r}')
        size, digest = _digest(path)
        if size != entry['size'] or digest != entry['sha256']:
            raise ValueError(f'payload checksum mismatch: {name}')
        expected[name] = digest
    actual = set()
    for current, dirs, names in os.walk(root, followlinks=False):
        parent = Path(current)
        if any((parent / name).is_symlink() for name in dirs + names):
            raise ValueError('symbolic links are not allowed in episode inventories')
        actual.update((parent / name).relative_to(root).as_posix() for name in names)
    if actual != set(expected) | {'manifest.json', 'checksums.sha256'}:
        raise ValueError('episode files do not match manifest')
    expected['manifest.json'] = hashlib.sha256(manifest_bytes).hexdigest()
    canonical = ''.join(f'{digest}  {name}\n' for name, digest in sorted(expected.items()))
    if checksum_path.read_text(encoding='utf-8') != canonical:
        raise ValueError('checksums.sha256 does not match manifest')
    return {'status': manifest.get('status'), 'verified_files': len(entries),
            'format_compliance_verified': False}
