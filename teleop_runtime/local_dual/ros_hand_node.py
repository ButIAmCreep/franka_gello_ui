#!/usr/bin/env python3
"""Opt-in right Franka Hand ROS action bridge; never starts a robot controller.

This program is disabled until local physical calibration and limits have been
independently verified. ROS Move controls position only and is not force grasp.
Use only after offline and supervised hardware validation.
"""
from __future__ import annotations
import argparse
import json
import socket
import sys
import time
from pathlib import Path

from .bridge_config import parse_bridge_config
from .hand_bridge_core import HandBridgeCore
from .hand_feedback import measured_width
from .hand_gate import HandGate
from .hand_supervisor import HandSupervisor
from .input_sender import load_secret_file
from .ros_hand_adapter import RosHandAdapter


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, type=Path)
    parser.add_argument('--secret', required=True, type=Path)
    parser.add_argument('--enable-motion', action='store_true', help='explicitly enable verified hand motion')
    parser.add_argument('--port', type=int, default=5603)
    args = parser.parse_args(argv)
    if not args.enable_motion:
        parser.error('hand motion is disabled; explicit --enable-motion and verified configuration are required')
    if not 1 <= args.port <= 65535:
        parser.error('port must be in 1..65535')
    import yaml
    try:
        calibration, limits, joint_names = parse_bridge_config(yaml.safe_load(args.config.read_text()))
        secret = load_secret_file(args.secret)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from franka_msgs.action import Move
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from unique_identifier_msgs.msg import UUID

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', args.port))
    sock.setblocking(False)
    rclpy.init()
    node = rclpy.create_node('local_right_franka_hand_bridge')
    adapter = None
    supervisor = None
    try:
        action = ActionClient(node, Move, '/right/franka_gripper/move')
        stop = node.create_client(Trigger, '/right/franka_gripper/stop')
        adapter = RosHandAdapter(action, stop, Move, Trigger, UUID,
            max_width_m=limits.max_width_m, max_speed_m_s=limits.max_speed_m_s)
        command_pub = node.create_publisher(JointState, '/teleop/franka_hand/right/accepted_command', 10)
        source_pub = node.create_publisher(JointState, '/devices/gello_right_gripper/action/source', 10)
        event_pub = node.create_publisher(String, '/teleop/franka_hand/right/accepted_event', 10)
        width_pub = node.create_publisher(JointState, '/teleop/franka_hand/right/measured_width', 10)
        engaged_pub = node.create_publisher(JointState, '/teleop/franka_hand/right/engaged', 10)
        result_pub = node.create_publisher(String, '/teleop/franka_hand/right/result_event', 10)

        accepted_times_ns = {}

        def accepted(goal_id, width):
            node.get_logger().info(f'Hand goal accepted: target_width_m={width:.6f}')
            stamp = node.get_clock().now()
            message = JointState()
            message.header.stamp = stamp.to_msg()
            message.name = ['right_franka_hand_width_m']
            message.position = [float(width)]
            event = String()
            event.data = json.dumps({'goal_id': goal_id, 'width_m': width,
                                     'accepted_ros_ns': stamp.nanoseconds}, separators=(',', ':'))
            accepted_times_ns[goal_id] = stamp.nanoseconds
            event_pub.publish(event)
            command_pub.publish(message)

        def result(goal_id, succeeded, *, cancelled=False):
            node.get_logger().info(f'Hand goal result: succeeded={bool(succeeded)} cancelled={cancelled}')
            stamp = node.get_clock().now()
            event = String()
            event_data = {'goal_id': goal_id, 'succeeded': bool(succeeded), 'cancelled': bool(cancelled),
                          'result_ros_ns': stamp.nanoseconds}
            accepted_ns = accepted_times_ns.pop(goal_id, None)
            if accepted_ns is not None:
                event_data['accepted_ros_ns'] = accepted_ns
            event.data = json.dumps(event_data, separators=(',', ':'))
            result_pub.publish(event)

        supervisor = HandSupervisor(HandGate(limits), adapter, accepted,
                                    result_callback=result)
        core = HandBridgeCore(secret, calibration, supervisor,
                              input_max_age_ns=int(limits.source_timeout_s * 1e9))

        def feedback(message):
            try:
                width = measured_width(message, joint_names,
                    now_ros_ns=node.get_clock().now().nanoseconds,
                    max_age_ns=int(limits.state_timeout_s * 1e9), max_width_m=limits.max_width_m)
                core.feedback(width, now_ns=time.monotonic_ns())
                measured = JointState()
                measured.header.stamp = message.header.stamp
                measured.name = ['right_franka_hand_width_m']
                measured.position = [float(width)]
                width_pub.publish(measured)
            except ValueError as exc:
                core._fault('invalid hand feedback: ' + str(exc))

        # The Franka gripper publishes this state reliably with KEEP_LAST(1).
        # Match reliability so state samples are not deliberately delivered
        # best-effort to the hand feedback loop during active moves.
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        subscription = node.create_subscription(
            JointState,
            '/right/franka_gripper/joint_states',
            feedback,
            state_qos,
        )

        last_fault = None
        last_source_sample_ns = 0

        def tick():
            nonlocal last_fault, last_source_sample_ns
            for _ in range(32):
                try:
                    data, address = sock.recvfrom(1024)
                except BlockingIOError:
                    break
                if address[0] != '127.0.0.1':
                    core._fault('nonlocal hand input')
                    continue
                received_ns = time.monotonic_ns()
                if core.receive(data, now_ns=received_ns):
                    frame = core._input
                    if frame.sample_monotonic_ns > last_source_sample_ns:
                        try:
                            fraction = calibration.open_fraction(frame.raw_ticks)
                            # Both monotonic clocks are on the same host. The
                            # UTC stamp is an estimate anchored at receipt;
                            # the source itself remains independent of engage.
                            source_ns = (node.get_clock().now().nanoseconds -
                                         (time.monotonic_ns() - frame.sample_monotonic_ns))
                            if source_ns <= 0:
                                raise ValueError('invalid source timestamp')
                            source = JointState()
                            source.header.stamp.sec = source_ns // 1_000_000_000
                            source.header.stamp.nanosec = source_ns % 1_000_000_000
                            # This scalar width has no spatial coordinate frame;
                            # timestamp provenance belongs in session metadata.
                            source.header.frame_id = ''
                            source.name = ['right_franka_hand_target_width']
                            source.position = [fraction * limits.max_width_m]
                            source_pub.publish(source)
                            last_source_sample_ns = frame.sample_monotonic_ns
                        except ValueError:
                            # The control path below handles invalid calibration
                            # and input; do not fabricate a source value.
                            pass
            # Refresh input and its deadline before processing action ACKs.
            # An ACK must not be judged against the previous polling cycle.
            core.tick(now_ns=time.monotonic_ns())
            adapter.drain(supervisor, now=time.monotonic())
            fault = supervisor.gate.fault
            if fault != last_fault:
                if fault:
                    frame = core._input
                    ticks = None if frame is None else frame.raw_ticks
                    width = core._width
                    node.get_logger().warning(
                        f'Hand safety gate stopped input: {fault}; '
                        f'input_ticks={ticks}; measured_width_m={width}; '
                        f'calibrated_closed={calibration.closed_ticks}; '
                        f'calibrated_open={calibration.open_ticks}'
                    )
                elif last_fault:
                    node.get_logger().info('Hand safety gate reset after release')
                last_fault = fault
            engagement = JointState()
            engagement.header.stamp = node.get_clock().now().to_msg()
            engagement.name = ['right_franka_hand_engaged']
            engagement.position = [1.0 if core.input_engaged(now_ns=time.monotonic_ns()) else 0.0]
            engaged_pub.publish(engagement)

        # Poll input and action callbacks at 100 Hz to reduce scheduling delay.
        timer = node.create_timer(0.01, tick)
        node.get_logger().info('Right hand bridge enabled with verified settings; waiting for released input and real feedback.')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if supervisor is not None:
            try:
                supervisor._stop()
                # Give asynchronous stop and cancellation a brief chance to be sent.
                end = time.monotonic() + 0.5
                while time.monotonic() < end and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.05)
            except Exception as exc:
                print(f'Hand stop request failed; physical state unknown: {exc}', file=sys.stderr)
        sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
