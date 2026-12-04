"""Read-only standard-message relays for the local dual-arm archive."""
from __future__ import annotations

import json
import math
from threading import Lock
import time
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from std_msgs.msg import String
from teleop_interfaces.msg import ArmCommandStatus
from .archive_depth import ArchiveDepthEncoder
from .archive_arm_input import subscribe_arm_source
from .collector_contract import (
    ARCHIVE_ARM_STATUS_TOPIC,
    FRANKA_HAND_ACTION_TOPIC,
    FRANKA_HAND_ENGAGED_TOPIC,
    FRANKA_HAND_EVENT_TOPIC,
    FRANKA_HAND_STATE_TOPIC,
    LEFT_ARM_ACTION_TOPIC,
    RIGHT_ARM_ACTION_TOPIC,
)


class ArchiveRelays(Node):
    def __init__(self):
        super().__init__('local_dual_archive_relays')
        self.publishers_by_topic = {}
        self._archive_subscriptions = []
        # Franka state/action publishers in this workcell are RELIABLE. Keep
        # a bounded reliable reader queue so the archive relay does not shed
        # state samples while other callbacks are briefly busy.
        self._reliable_state_qos = QoSProfile(
            depth=32,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.depth_encoder = ArchiveDepthEncoder(
            '/workspace/franka_upper_body_teleop/vendor/ros_rvl/build/libarchive_rvl.so')
        self._depth_callback_group = MutuallyExclusiveCallbackGroup()
        self._depth_metrics_lock = Lock()
        self._depth_metrics = {
            'input_frames': 0,
            'published_frames': 0,
            'failures': 0,
            'last_input_monotonic': None,
            'last_error': None,
        }
        self.depth_publisher = self.create_publisher(
            CompressedImage, '/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth', 10)
        self._archive_subscriptions.append(self.create_subscription(
            Image, '/cam0/depth/image_raw', self._depth, qos_profile_sensor_data,
            callback_group=self._depth_callback_group))
        self._depth_status_timer = self.create_timer(10.0, self._log_depth_status)
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray, ARCHIVE_ARM_STATUS_TOPIC,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        routes = (
            ('/left/franka/joint_states', '/devices/fr3_left/state/joints', JointState),
            ('/right/franka/joint_states', '/devices/fr3_right/state/joints', JointState),
            ('/teleop/franka_hand/right/measured_width', FRANKA_HAND_STATE_TOPIC, JointState),
            ('/teleop/franka_hand/right/accepted_command', FRANKA_HAND_ACTION_TOPIC, JointState),
            ('/teleop/franka_hand/right/engaged', FRANKA_HAND_ENGAGED_TOPIC, JointState),
            ('/cam0/color/camera_info', '/devices/orbbec_head/cameras/head/color/camera_info', CameraInfo),
            ('/cam0/depth/camera_info', '/devices/orbbec_head/cameras/head/depth/camera_info', CameraInfo),
            ('/cam1/color/camera_info', '/devices/orbbec_left/cameras/wrist_left/color/camera_info', CameraInfo),
            ('/cam2/color/camera_info', '/devices/orbbec_right/cameras/wrist_right/color/camera_info', CameraInfo),
        )
        for source, destination, message_type in routes:
            publisher = self.create_publisher(message_type, destination, 10)
            self.publishers_by_topic[destination] = publisher
            source_qos = (
                self._reliable_state_qos
                if message_type is JointState
                else qos_profile_sensor_data
            )
            self._archive_subscriptions.append(self.create_subscription(
                message_type, source, publisher.publish, source_qos))
        self.arm_publishers = {
            side: self.create_publisher(
                JointState,
                LEFT_ARM_ACTION_TOPIC if side == 'left' else RIGHT_ARM_ACTION_TOPIC,
                10,
            )
            for side in ('left', 'right')
        }
        self.source_publishers = {
            side: self.create_publisher(JointState, f'/devices/gello_{side}/action/source', 10)
            for side in ('left', 'right')
        }
        self._archive_subscriptions.append(self.create_subscription(
            JointState, '/teleop/validated_arm_commands', self._arm_command,
            self._reliable_state_qos))
        self._archive_subscriptions.append(self.create_subscription(
            ArmCommandStatus, '/teleop/arm_command_status', self._arm_status,
            self._reliable_state_qos))
        self._archive_subscriptions.append(subscribe_arm_source(self, self._arm_source))
        self.event_publisher = self.create_publisher(String, FRANKA_HAND_EVENT_TOPIC, 10)
        for source_topic, event_type in (
            ('/teleop/franka_hand/right/accepted_event', 'franka_hand_accepted'),
            ('/teleop/franka_hand/right/result_event', 'franka_hand_result'),
        ):
            self._archive_subscriptions.append(self.create_subscription(
                String,
                source_topic,
                lambda message, kind=event_type: self._hand_event(kind, message),
                10,
            ))

    def _hand_event(self, event_type, message):
        try:
            event = json.loads(str(message.data))
        except (json.JSONDecodeError, TypeError) as exc:
            self.get_logger().error(f'Rejected malformed Franka Hand event: {exc}')
            return
        if not isinstance(event, dict):
            self.get_logger().error('Rejected non-object Franka Hand event')
            return
        goal_id = event.get('goal_id')
        if not isinstance(goal_id, str) or not goal_id or len(goal_id) > 128:
            self.get_logger().error('Rejected Franka Hand event with invalid goal_id')
            return
        stamp_ns = event.get(
            'accepted_ros_ns' if event_type == 'franka_hand_accepted' else 'result_ros_ns'
        )
        if type(stamp_ns) is not int or stamp_ns <= 0:
            self.get_logger().error('Rejected Franka Hand event with invalid ROS timestamp')
            return
        succeeded = event.get('succeeded')
        cancelled = event.get('cancelled', False)
        severity = (
            'error' if event_type == 'franka_hand_result' and not succeeded and not cancelled
            else 'warning' if event_type == 'franka_hand_result' and cancelled
            else 'info'
        )
        if event.get('event_type') not in (None, event_type):
            event['driver_event_type'] = event['event_type']
        if not isinstance(event.get('event_id'), str) or not event['event_id']:
            event['event_id'] = f'{goal_id}:{event_type}'
        event['event_type'] = event_type
        event['phase'] = 'instant'
        event['severity'] = severity
        event['stamp_ns'] = stamp_ns
        event['device_id'] = 'franka_hand_right'
        event['topic'] = FRANKA_HAND_ACTION_TOPIC
        if not isinstance(event.get('error_code'), str):
            event['error_code'] = str(event.get('error_code', ''))
        if not isinstance(event.get('description'), str):
            event['description'] = (
                'Franka Hand goal accepted' if event_type == 'franka_hand_accepted'
                else 'Franka Hand goal cancelled' if cancelled
                else 'Franka Hand goal succeeded' if succeeded
                else 'Franka Hand goal failed'
            )
        archived = String()
        archived.data = json.dumps(event, sort_keys=True, separators=(',', ':'))
        self.event_publisher.publish(archived)

    def _depth(self, message):
        with self._depth_metrics_lock:
            self._depth_metrics['input_frames'] += 1
            self._depth_metrics['last_input_monotonic'] = time.monotonic()
        try:
            compressed = self.depth_encoder.compress(message)
            self.depth_publisher.publish(compressed)
            with self._depth_metrics_lock:
                self._depth_metrics['published_frames'] += 1
                self._depth_metrics['last_error'] = None
        except (ValueError, RuntimeError) as exc:
            with self._depth_metrics_lock:
                self._depth_metrics['failures'] += 1
                self._depth_metrics['last_error'] = str(exc)
            # Let the collector supervisor terminate the episode instead of
            # silently recording incomplete or altered depth.
            self.get_logger().error(f'Archive depth encoding failed: {exc}')
            raise

    def _log_depth_status(self):
        with self._depth_metrics_lock:
            metrics = dict(self._depth_metrics)
        last_input = metrics.pop('last_input_monotonic')
        metrics['last_input_age_sec'] = (
            None if last_input is None else round(max(0.0, time.monotonic() - last_input), 3)
        )
        self.get_logger().info(
            'Head depth archive status: '
            + json.dumps(metrics, sort_keys=True, separators=(',', ':'))
        )

    def _arm_source(self, message):
        # This is an observation-only copy of the pre-gateway operator target;
        # it is never published on a robot command topic.
        if message.source != 'gello':
            return
        # GELLO emits empty idle heartbeats while neither arm is engaged. They
        # are not operator targets and should not flood logs at the source rate.
        if not message.active_sides:
            return
        names = list(message.joint_names)
        if (not names or len(names) != len(message.positions) or len(set(names)) != len(names)
                or any(not math.isfinite(value) for value in message.positions)):
            self.get_logger().error('Rejected malformed operator arm source')
            return
        index = {name: i for i, name in enumerate(names)}
        pending = []
        for side in message.active_sides:
            if side not in self.source_publishers:
                self.get_logger().error('Rejected operator arm source with unknown side')
                return
            expected = [f'{side}_fr3v2_joint{i}' for i in range(1, 8)]
            if any(name not in index for name in expected):
                self.get_logger().error('Rejected incomplete operator arm source')
                return
            output = JointState()
            output.header = message.header
            output.name = expected
            output.position = [message.positions[index[name]] for name in expected]
            pending.append((side, output))
        for side, output in pending:
            self.source_publishers[side].publish(output)

    def _arm_status(self, message):
        # Publish each gateway status as a standard diagnostic so offline
        # action freshness and engagement validation retain the original cadence.
        output = DiagnosticArray()
        output.header = message.header
        item = DiagnosticStatus()
        unknown = set(message.accepted_sides) - {'left', 'right'}
        faults = list(message.faults)
        if unknown:
            faults.append('unknown accepted sides: ' + ', '.join(sorted(unknown)))
        item.level = DiagnosticStatus.ERROR if faults else DiagnosticStatus.OK
        item.name = 'dual_arm_command_gateway'
        item.message = '; '.join(faults) if faults else 'command status'
        item.hardware_id = 'fr3_dual'
        item.values = [
            KeyValue(key='source', value=str(message.source)),
            KeyValue(key='left_accepted', value=str('left' in message.accepted_sides).lower()),
            KeyValue(key='right_accepted', value=str('right' in message.accepted_sides).lower()),
        ]
        output.status = [item]
        self.diagnostics_publisher.publish(output)

    def _arm_command(self, message):
        count = len(message.name)
        if (not count or len(message.position) != count or
                any(len(values) not in (0, count) for values in (message.velocity, message.effort))):
            self.get_logger().error('Rejected malformed arm command relay message')
            return
        for side, publisher in self.arm_publishers.items():
            expected = [f'{side}_fr3v2_joint{i}' for i in range(1, 8)]
            index = {name: i for i, name in enumerate(message.name)}
            if any(name not in index for name in expected):
                continue
            indices = [index[name] for name in expected]
            output = JointState()
            output.header = message.header
            output.name = expected
            output.position = [message.position[i] for i in indices]
            output.velocity = [message.velocity[i] for i in indices] if message.velocity else []
            output.effort = [message.effort[i] for i in indices] if message.effort else []
            publisher.publish(output)


def main():
    rclpy.init()
    node = ArchiveRelays()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
