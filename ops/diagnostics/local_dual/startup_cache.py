"""Cache successful static startup work by file content, never hardware state."""
from __future__ import annotations

import argparse
import fcntl
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time


def fingerprint(paths, key=""):
    result = hashlib.sha256(key.encode())
    for item in paths:
        path = Path(item).resolve()
        result.update(str(path).encode() + b"\0")
        result.update(path.read_bytes() if path.is_file() else b"<missing>")
        result.update(b"\0")
    return result.hexdigest()


def run_cached(stamp, inputs, outputs, command, key=""):
    stamp = Path(stamp)
    stamp.parent.mkdir(parents=True, exist_ok=True)
    # Both launch branches may arrive together. Only one prepares the files.
    with stamp.with_suffix('.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        inputs_before = fingerprint(inputs, key)
        current = fingerprint([*inputs, *outputs], key)
        if stamp.is_file() and stamp.read_text() == current:
            print(f"[启动] 复用已通过的静态准备：{stamp.stem}", flush=True)
            return 0
        stamp.unlink(missing_ok=True)
        started = time.monotonic()
        status = subprocess.run(command).returncode
        if status:
            return status
        if fingerprint(inputs, key) != inputs_before:
            print("Startup inputs changed during preparation; retry startup.", file=sys.stderr)
            return 2
        if any(not Path(p).is_file() for p in outputs):
            print("Startup preparation did not produce all output files.", file=sys.stderr)
            return 2
        with tempfile.NamedTemporaryFile(mode='w', dir=stamp.parent, delete=False) as out:
            out.write(fingerprint([*inputs, *outputs], key))
        os.replace(out.name, stamp)
        print(f"[启动计时] {stamp.stem}：{time.monotonic() - started:.2f} 秒", flush=True)
        return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stamp', required=True)
    parser.add_argument('--key', default='')
    parser.add_argument('--file', action='append', default=[])
    parser.add_argument('--tree', action='append', default=[])
    parser.add_argument('--output', action='append', default=[])
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('command is required after --')
    files = [Path(__file__), *map(Path, args.file)]
    for tree in args.tree:
        root = Path(tree)
        files.extend(p for p in sorted(root.rglob('*')) if p.is_file() and p.suffix in {'.py', '.yaml', '.yml', '.xml', '.json'})
    return run_cached(args.stamp, files, args.output, command, args.key)


if __name__ == '__main__':
    raise SystemExit(main())
