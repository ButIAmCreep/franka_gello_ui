"""Wait concurrently for actual messages on the configured camera topics."""
import argparse
import time


class ReadinessTracker:
    def __init__(self, topics):
        self.pending = set(topics)

    @property
    def complete(self):
        return not self.pending

    def mark(self, topic):
        if topic not in self.pending:
            return False
        self.pending.remove(topic)
        return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, required=True)
    parser.add_argument('topics', nargs='+', help='topic|ROS message type')
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error('--timeout must be positive')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    entries = [entry.split('|', 1) for entry in args.topics]
    if any(len(entry) != 2 or not all(entry) for entry in entries):
        parser.error('each topic must have form topic|ROS message type')
    names = [entry[0] for entry in entries]
    if len(set(names)) != len(names):
        parser.error('duplicate topic')
    tracker = ReadinessTracker(names)
    started = time.monotonic()
    rclpy.init()
    node = Node('local_dual_camera_readiness')
    subscriptions = []
    try:
        def callback_for(topic):
            def callback(_message):
                if tracker.mark(topic):
                    print(f'[PASS] camera stream ready: {topic} ({time.monotonic() - started:.1f}s)', flush=True)
            return callback
        for topic, type_name in entries:
            subscriptions.append(node.create_subscription(get_message(type_name), topic, callback_for(topic), qos_profile_sensor_data))
        deadline = started + args.timeout
        while rclpy.ok() and not tracker.complete:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=min(0.2, remaining))
        if not tracker.complete:
            print('Required camera streams did not produce a frame before timeout: ' + ', '.join(sorted(tracker.pending)), flush=True)
            return 1
        print(f'[启动计时] 相机数据就绪：{time.monotonic() - started:.1f} 秒', flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
