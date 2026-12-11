"""Exercise real startup shell helpers with mocked readiness, no hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]


def fake_executable(path, text):
    path.write_text('#!/usr/bin/env bash\n' + text)
    path.chmod(0o755)


def test_collector_wait_blocks_until_ready_and_rejects_dead_process(tmp_path):
    marker = tmp_path / 'ready'
    fake_executable(tmp_path / 'ss', '[[ -f "$READY_FILE" ]] && echo listening\nexit 0\n')
    env = dict(os.environ, READY_FILE=str(marker), PATH=str(tmp_path)+':'+os.environ['PATH'])
    script = str(ROOT / 'ops/run/wait_local_dual_collector.sh')
    child = subprocess.Popen(['sleep', '5'])
    waiter = subprocess.Popen(['bash', script, str(child.pid)], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        time.sleep(.3)
        assert waiter.poll() is None
        marker.touch()
        assert waiter.wait(timeout=3) == 0
        child.terminate()
        child.wait(timeout=3)
        result = subprocess.run(['bash', script, str(child.pid)], env=env, capture_output=True, text=True, timeout=3)
        assert result.returncode != 0
        assert 'Collector exited' in result.stderr
    finally:
        if waiter.poll() is None:
            waiter.kill()
        if child.poll() is None:
            child.terminate()
        waiter.wait()
        child.wait()


def test_runtime_wrapper_reuses_only_matching_session(tmp_path):
    for directory in ('ops/run', 'ops/diagnostics/local_dual', 'config/local_dual', 'data_collection/config'):
        (tmp_path / directory).mkdir(parents=True, exist_ok=True)
    for name in ('ops/run/prepare_local_dual_runtime.sh', 'ops/diagnostics/local_dual/startup_cache.py'):
        shutil.copy(ROOT / name, tmp_path / name)
    # Replace the generator in this temporary repo only.
    (tmp_path / 'ops/diagnostics/local_dual/prepare_runtime_config.py').write_text('''from pathlib import Path
root=Path(__file__).resolve().parents[3]
p=root/'count'
p.write_text(p.read_text()+'x' if p.exists() else 'x')
for output in ['config/local_dual/gello-runtime.yaml','config/local_dual/workcell-dual.yaml','config/local_dual/franka-hand.yaml','data_collection/config/cameras.yaml']:
    (root/output).write_text('generated')
''')
    env = dict(os.environ, LOCAL_DUAL_STARTUP_DIR=str(tmp_path / 'session'))
    command = ['bash', str(tmp_path / 'ops/run/prepare_local_dual_runtime.sh')]
    for _ in range(2):
        subprocess.run(command, env=env, check=True, capture_output=True)
    assert (tmp_path / 'count').read_text() == 'x'
    (tmp_path / 'config/local_dual/right-proposed.yaml').write_text('changed')
    subprocess.run(command, env=env, check=True, capture_output=True)
    assert (tmp_path / 'count').read_text() == 'xx'
    env.pop('LOCAL_DUAL_STARTUP_DIR')
    subprocess.run(command, env=env, check=True, capture_output=True)
    assert (tmp_path / 'count').read_text() == 'xxx'
