"""Read two dedicated PCsensor pedals and dispatch local controls.

The devices have identical USB identifiers, so their USB interface paths
identify the existing recording pedal and the newly added teleop pedal.
Each keyboard device is grabbed exclusively to keep A/B/C out of GUI shortcuts.
"""
from __future__ import annotations

import json
import socket
import sys
import threading
from pathlib import Path

from evdev import InputDevice, ecodes

OLD_PEDAL = Path('/dev/input/by-path/platform-a80aa10000.usb-usb-0:4.2:1.0-event-kbd')
NEW_PEDAL = Path('/dev/input/by-path/platform-a80aa10000.usb-usb-0:4.1.3:1.0-event-kbd')
KEY_A, KEY_B, KEY_C = ecodes.KEY_A, ecodes.KEY_B, ecodes.KEY_C
PEDAL_NAMES = {'old': '原踏板', 'new': '新踏板'}
_operator_socket = None
_operator_stream = None
_locks = {'old': threading.Lock(), 'new': threading.Lock()}


def request(port: int, command: str, arguments: dict | None = None) -> dict:
    payload = {'id': 1, 'command': command, 'arguments': arguments or {}}
    with socket.create_connection(('127.0.0.1', port), timeout=3) as sock:
        # Episode finalization can hash large files; wait for its actual result.
        sock.settimeout(None if command == 'stop' else 180)
        sock.sendall((json.dumps(payload) + '\n').encode())
        with sock.makefile('rb') as stream:
            response = json.loads(stream.readline(65537))
    if not response.get('ok'):
        raise RuntimeError(response.get('error', 'request rejected'))
    return response.get('result') or {}


def move_ready() -> None:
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


def toggle_arm(side: str, *, with_hand: bool = False) -> None:
    state = request(5590, 'status')
    arms = state.get('active', {})
    if with_hand:
        hands = state.get('hand_active', {})
        enabled = bool(arms.get(side)) and bool(hands.get(side))
        command = 'disengage' if enabled else 'engage'
    else:
        enabled = bool(arms.get(side))
        command = 'disengage_arm' if enabled else 'engage_arm'
    request(5590, command, {'side': side})
    if with_hand:
        print(f"[pedal] 右臂和 Franka Hand 已{'关闭' if enabled else '启动'}", flush=True)
    else:
        print(f"[pedal] {side}臂跟随已{'关闭' if enabled else '启动'}", flush=True)


def handle_old_pedal(code: int) -> None:
    if code == KEY_A:
        state = request(5592, 'status')
        if state.get('active'):
            print('[原踏板] 已在录制，请踩右侧踏板结束', flush=True)
        elif state.get('can_start'):
            request(5592, 'start')
            print('[原踏板] 开始录制', flush=True)
        else:
            raise RuntimeError('采集器尚未准备好或正在处理上一条数据')
    elif code == KEY_C:
        print('[原踏板] 正在结束录制并校验，请等待结果', flush=True)
        result = request(5592, 'stop')
        if result.get('finalized'):
            print('[原踏板] 录制结束，校验通过', flush=True)
        else:
            print(f"[原踏板] 录制结束，状态：{result.get('state', 'unknown')}；请检查采集日志", flush=True)
    elif code == KEY_B:
        move_ready()
        print('[原踏板] 已请求双臂返回 Ready；请查看控制器反馈', flush=True)


def dispatch(pedal_id: str, code: int) -> None:
    label = PEDAL_NAMES.get(pedal_id)
    lock = _locks.get(pedal_id)
    if label is None or lock is None:
        print(f'[踏板] 未知踏板编号：{pedal_id}', file=sys.stderr, flush=True)
        return
    if not lock.acquire(blocking=False):
        print(f'[{label}] 上一请求处理中，本次踩踏未执行', file=sys.stderr, flush=True)
        return

    def worker() -> None:
        try:
            if pedal_id == 'old':
                handle_old_pedal(code)
            elif code == KEY_A:
                toggle_arm('left')
            elif code == KEY_C:
                toggle_arm('right', with_hand=True)
            elif code == KEY_B:
                print('[新踏板] 中间键未绑定', flush=True)
        except (OSError, ValueError, RuntimeError) as exc:
            print(f'[{label}] 请求失败：{exc}', file=sys.stderr, flush=True)
        finally:
            lock.release()

    threading.Thread(target=worker, name=f'{pedal_id}-pedal-request', daemon=True).start()


def listen(pedal_id: str, device: InputDevice) -> None:
    label = PEDAL_NAMES[pedal_id]
    print(f'[{label}] 独占监听：{device.path} ({device.name})', flush=True)
    try:
        for event in device.read_loop():
            if event.type == ecodes.EV_KEY and event.value == 1:
                if event.code in (KEY_A, KEY_B, KEY_C):
                    dispatch(pedal_id, event.code)
    except OSError as exc:
        print(f'[{label}] 设备断开或读取失败：{exc}', file=sys.stderr, flush=True)
    finally:
        try:
            device.ungrab()
        except OSError:
            pass
        device.close()


def main() -> int:
    devices = []
    try:
        for pedal_id, path in (('old', OLD_PEDAL), ('new', NEW_PEDAL)):
            label = PEDAL_NAMES[pedal_id]
            if not path.exists():
                raise OSError(f'{label}节点不存在：{path}（检查 USB 插口是否与配置一致）')
            device = InputDevice(str(path))
            device.grab()
            devices.append((pedal_id, device))
        print('[踏板] 旧踏板：左 A 录制开始、中 B 返回 Ready、右 C 录制结束', flush=True)
        print('[踏板] 新踏板：左 A 切换左臂、右 C 同时切换右臂和 Franka Hand', flush=True)
        threads = [
            threading.Thread(target=listen, args=(pedal_id, device), name=f'{pedal_id}-listener')
            for pedal_id, device in devices
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
    except (OSError, PermissionError) as exc:
        print(f'[踏板] 启动失败：{exc}', file=sys.stderr, flush=True)
        for _, device in devices:
            try:
                device.ungrab()
                device.close()
            except OSError:
                pass
        return 1
    except KeyboardInterrupt:
        for _, device in devices:
            try:
                device.ungrab()
                device.close()
            except OSError:
                pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
