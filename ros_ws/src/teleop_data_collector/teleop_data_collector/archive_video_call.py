"""Call the archive video lifecycle service and report explicit failure."""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=('start', 'stop'))
    parser.add_argument('--timeout', type=float, default=20.0)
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
            if result.success:
                print(result.message, flush=True)
                return 0
            if args.operation != 'start' or result.message != 'MCAP video subscriptions not connected':
                raise RuntimeError(result.message)
            time.sleep(0.2)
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
