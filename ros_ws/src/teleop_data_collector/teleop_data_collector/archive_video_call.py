"""Call the archive video lifecycle service and report explicit failure."""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger


def wait_for_head_depth(node: Node, timeout_sec: float) -> str:
    state = {'summary': None, 'error': None}

    def receive(message):
        payload = bytes(message.data)
        if message.format != '16UC1; compressedDepth rvl' or len(payload) < 24:
            state['error'] = 'head depth relay emitted an invalid compressedDepth message'
            return
        depth_format, _, _, width, height = struct.unpack_from('<iffII', payload)
        if depth_format != 0 or (width, height) != (640, 400) or (len(payload) - 20) % 4:
            state['error'] = 'head depth relay emitted an invalid RVL header or payload length'
            return
        state['summary'] = {
            'format': message.format,
            'width': width,
            'height': height,
            'payload_bytes': len(payload),
        }

    subscription = node.create_subscription(
        CompressedImage,
        '/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth',
        receive,
        qos_profile_sensor_data,
    )
    try:
        deadline = time.monotonic() + timeout_sec
        while state['summary'] is None and state['error'] is None:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=min(0.25, remaining))
        if state['error']:
            raise RuntimeError(state['error'])
        if state['summary'] is None:
            raise RuntimeError(
                f'no valid head compressedDepth frame arrived within {timeout_sec:.1f}s'
            )
        return json.dumps(state['summary'], sort_keys=True, separators=(',', ':'))
    finally:
        node.destroy_subscription(subscription)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=('start', 'stop'))
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--depth-timeout', type=float, default=12.0)
    args = parser.parse_args()
    rclpy.init()
    node = Node('archive_video_lifecycle_client')
    try:
        client = node.create_client(Trigger, f'/local_dual_archive_video/{args.operation}')
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            if not client.wait_for_service(timeout_sec=min(1.0, max(0.0, remaining))):
                continue
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=max(0.0, deadline-time.monotonic()))
            if not future.done():
                raise RuntimeError('video lifecycle service response timed out; state is unknown')
            result = future.result()
            if result is None:
                raise RuntimeError('video lifecycle service returned no result')
            if not result.success and args.operation == 'start' and result.message == 'MCAP video subscriptions not connected':
                time.sleep(0.2)
                continue
            try:
                payload = json.loads(result.message)
                if not isinstance(payload, dict):
                    payload = {'result': payload}
            except json.JSONDecodeError:
                payload = {'message': result.message}
            payload['operation'] = args.operation
            payload['success'] = bool(result.success)
            if args.operation == 'start' and result.success:
                payload['head_depth_readiness'] = json.loads(
                    wait_for_head_depth(node, args.depth_timeout)
                )
            print(json.dumps(payload, sort_keys=True, separators=(',', ':')), flush=True)
            # A negative service response is returned as structured data. The
            # recorder decides whether it is fatal after preserving the stop
            # boundary and camera counters.
            return 0
        raise RuntimeError('video lifecycle service unavailable or MCAP subscriptions not connected')
    except Exception as exc:
        print(f'archive video {args.operation}: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
