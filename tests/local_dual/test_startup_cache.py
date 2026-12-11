"""Startup preparation caching, using temporary files and no hardware."""
import importlib.util
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('startup_cache', ROOT / 'ops/diagnostics/local_dual/startup_cache.py')


def module():
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def test_reuse_and_invalidate_inputs_outputs_and_image(tmp_path):
    cache = module()
    source, output, count, stamp = [tmp_path / n for n in ('source', 'out', 'count', 'stamp')]
    source.write_text('input')
    command = [sys.executable, '-c', 'from pathlib import Path; import sys; p=Path(sys.argv[1]); p.write_text(p.read_text()+"x" if p.exists() else "x"); Path(sys.argv[2]).write_text("generated")', str(count), str(output)]
    def run(key='image1'):
        return cache.run_cached(stamp, [source], [output], command, key)
    assert run() == 0
    assert run() == 0
    assert count.read_text() == 'x'
    source.write_text('changed')
    assert run() == 0
    output.write_text('tampered')
    assert run() == 0
    assert run('image2') == 0
    assert count.read_text() == 'xxxx'


def test_failed_command_never_creates_success_stamp(tmp_path):
    cache = module()
    stamp = tmp_path / 'stamp'
    assert cache.run_cached(stamp, [], [], [sys.executable, '-c', 'raise SystemExit(7)'], '') == 7
    assert not stamp.exists()


def test_input_change_during_check_is_rejected(tmp_path):
    cache = module()
    source, stamp = tmp_path / 'source', tmp_path / 'stamp'
    source.write_text('old')
    command = [sys.executable, '-c', 'from pathlib import Path; import sys; Path(sys.argv[1]).write_text("new")', str(source)]
    assert cache.run_cached(stamp, [source], [], command, '') != 0
    assert not stamp.exists()


def test_different_session_always_prepares_again(tmp_path):
    cache = module()
    count = tmp_path / 'count'
    command = [sys.executable, '-c', 'from pathlib import Path; import sys; p=Path(sys.argv[1]); p.write_text(p.read_text()+"x" if p.exists() else "x")', str(count)]
    for session in ('session1', 'session2'):
        assert cache.run_cached(tmp_path / session / 'stamp', [], [], command, '') == 0
    assert count.read_text() == 'xx'


def test_concurrent_prepare_runs_command_only_once(tmp_path):
    import subprocess
    stamp, count = tmp_path / 'stamp', tmp_path / 'count'
    command = [sys.executable, str(spec.origin), '--stamp', str(stamp), '--', sys.executable, '-c', 'import time,sys; from pathlib import Path; time.sleep(.2); p=Path(sys.argv[1]); p.write_text(p.read_text()+"x" if p.exists() else "x")', str(count)]
    a = subprocess.Popen(command, stdout=subprocess.PIPE)
    b = subprocess.Popen(command, stdout=subprocess.PIPE)
    assert a.wait(timeout=5) == b.wait(timeout=5) == 0
    assert count.read_text() == 'x'
