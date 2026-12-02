"""Read the dedicated foot switch and send local control requests.

Linux input events from this device are independent of keyboard focus. Only
key-down events are used; repeats and releases cannot trigger commands.
"""
from __future__ import annotations

import json
import socket
import struct
import sys
import threading
from pathlib import Path

DEVICE = Path('/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd')
EVENT = struct.Struct('@llHHi')
KEY_A, KEY_B, KEY_C = 30, 48, 46
_operator_socket = None
_operator_stream = None
_request_lock = threading.Lock()


def request(port: int, command: str) -> dict:
    payload = {'id': 1, 'command': command, 'arguments': {}}
    with socket.create_connection(('127.0.0.1', port), timeout=3) as sock:
        # Finalization may scan and hash a multi-gigabyte bag. Keep waiting for
        # the actual result instead of misreporting a timeout as failure.
        sock.settimeout(None if command == 'stop' else 180)
        sock.sendall((json.dumps(payload) + '\n').encode())
        with sock.makefile('rb') as stream:
            response = json.loads(stream.readline(65537))
    if not response.get('ok'):
        raise RuntimeError(response.get('error', 'request rejected'))
    return response.get('result') or {}


def move_ready() -> None:
    # The operator server aborts movement when its final client disconnects.
    # Keep this connection alive for the life of the foot-switch process.
    global _operator_socket, _operator_stream
    if _operator_socket is None:
        _operator_socket = socket.create_connection(('127.0.0.1', 5590), timeout=3)
        _operator_socket.settimeout(10)
        _operator_stream = _operator_socket.makefile('rb')
    try:
        _operator_socket.sendall(b'{"id":1,"command":"move_ready","arguments":{}}\n')
        response = json.loads(_operator_stream.readline(65537))
        if not response.get('ok'):
            raise RuntimeError(response.get('error', 'request rejected'))
    except (OSError, ValueError):
        _operator_stream.close()
        _operator_socket.close()
        _operator_socket = _operator_stream = None
        raise


def handle_key(code: int) -> None:
    if code == KEY_A:
        state = request(5592, 'status')
        if state.get('active'):
            print('[pedal] 已在录制，踩右踏板结束', flush=True)
        elif state.get('can_start'):
            request(5592, 'start')
            print('[pedal] 开始录制', flush=True)
        else:
            raise RuntimeError('采集器尚未准备好或正在处理上一条数据')
    elif code == KEY_C:
        print('[pedal] 正在结束录制并校验，请等待结果', flush=True)
        result = request(5592, 'stop')
        if result.get('finalized'):
            print('[pedal] 录制已结束，采集校验通过', flush=True)
        else:
            print(f"[pedal] 录制已结束，状态：{result.get('state', 'unknown')}；请检查采集日志", flush=True)
    elif code == KEY_B:
        move_ready()
        print('[pedal] 已请求双臂返回 Ready；请查看控制器反馈', flush=True)


def dispatch_key(code: int) -> None:
    # Never queue foot presses while a slow stop/validation request runs.
    # A queued middle-pedal press could otherwise move the arms much later.
    if not _request_lock.acquire(blocking=False):
        print('[pedal] 上一请求处理中，本次踩踏未执行', file=sys.stderr, flush=True)
        return

    def worker() -> None:
        try:
            handle_key(code)
        except (OSError, ValueError, RuntimeError) as exc:
            print(f'[pedal] 请求失败：{exc}', file=sys.stderr, flush=True)
        finally:
            _request_lock.release()

    threading.Thread(target=worker, name='foot-pedal-request', daemon=True).start()


def main() -> int:
    try:
        with DEVICE.open('rb', buffering=0) as device:
            print('[pedal] 左 A：开始录制；中 B：Ready；右 C：结束录制', flush=True)
            while True:
                data = device.read(EVENT.size)
                if len(data) != EVENT.size:
                    raise OSError('脚踏设备断开')
                _, _, event_type, code, value = EVENT.unpack(data)
                if event_type == 1 and value == 1 and code in (KEY_A, KEY_B, KEY_C):
                    dispatch_key(code)
    except (OSError, KeyboardInterrupt) as exc:
        if isinstance(exc, OSError):
            print(f'[pedal] 无法读取 {DEVICE}: {exc}', file=sys.stderr, flush=True)
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
