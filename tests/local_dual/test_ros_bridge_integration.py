"""Fake ROS-only integration. Never runs outside a network-isolated container."""
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import socket
import json
import signal
import pytest

if os.environ.get('LOCAL_DUAL_FAKE_ROS') != '1' or set(os.listdir('/sys/class/net')) != {'lo'}:
    pytest.skip('requires explicit fake-ROS mode and network isolation', allow_module_level=True)

import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from franka_msgs.action import Move
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from teleop_runtime.local_dual.input_transport import InputFrame, encode_authenticated


def test_fake_hand_server_receives_only_authenticated_goals(tmp_path):
    config=tmp_path/'config.yaml'; secret=tmp_path/'secret'
    secret.write_bytes(b'k'*32);secret.chmod(0o600)
    config.write_text('''gello:
  right:
    direction_and_zero_verified: true
    hand_input_verified: true
    gripper_endpoints: {open_raw_ticks: 2000, closed_raw_ticks: 1000, motor_id: 8, verified_for_motion: true}
right_gripper:
  model: franka_hand
  control_verified: true
  telemetry_verified: true
  max_width_m: 0.08
  max_speed_m_s: 0.1
  source_timeout_s: 0.25
  state_timeout_s: 0.25
  max_initial_delta_m: 0.005
  joint_names: [fr3_finger_joint1, fr3_finger_joint2]
''')
    rclpy.init()
    node=rclpy.create_node('fake_franka_hand_integration')
    positions={'width':.04}; goals=[]; events=[]; measured=[]; engagement_messages=[]; results=[]
    pub=node.create_publisher(JointState,'/right/franka_gripper/joint_states',10)
    def publish():
        m=JointState();m.header.stamp=node.get_clock().now().to_msg()
        m.name=['fr3_finger_joint1','fr3_finger_joint2'];m.position=[positions['width']/2]*2
        pub.publish(m)
    timer=node.create_timer(.02,publish)
    def execute(handle):
        goals.append((handle.request.width,handle.request.speed))
        positions['width']=handle.request.width
        handle.succeed();result=Move.Result();result.success=True;return result
    action=ActionServer(node,Move,'/right/franka_gripper/move',execute_callback=execute)
    def stop(_request,response):response.success=True;return response
    service=node.create_service(Trigger,'/right/franka_gripper/stop',stop)
    sub=node.create_subscription(String,'/teleop/franka_hand/right/accepted_event',lambda m:events.append(json.loads(m.data)),10)
    node.create_subscription(JointState,'/teleop/franka_hand/right/measured_width',measured.append,10)
    node.create_subscription(JointState,'/teleop/franka_hand/right/engaged',engagement_messages.append,10)
    node.create_subscription(String,'/teleop/franka_hand/right/result_event',lambda m:results.append(json.loads(m.data)),10)
    executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    proc=subprocess.Popen([sys.executable,'-m','teleop_runtime.local_dual.ros_hand_node',
       '--config',str(config),'--secret',str(secret),'--enable-motion'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        time.sleep(2.0)
        assert proc.poll() is None, proc.stdout.read()
        seq=0
        for engaged,ticks,duration in [(False,1500,1.0),(True,1500,.5),(True,2000,1.5)]:
            until=time.monotonic()+duration
            while time.monotonic()<until:
                frame=InputFrame('testsession',seq,ticks,time.monotonic_ns(),engaged);seq+=1
                sock.sendto(encode_authenticated(frame,b'k'*32),('127.0.0.1',5603))
                time.sleep(.03)
        until=time.monotonic()+2
        while time.monotonic()<until and not results:time.sleep(.05)
        assert goals and events, f'goals={goals!r} events={events!r}'
        assert any(abs(width - .08) < 1e-6 and speed == .1 for width,speed in goals)
        assert results and results[-1]['succeeded'] is True
        assert any(list(sample.position) == [1.0] for sample in engagement_messages)
        assert measured and measured[-1].name == ['right_franka_hand_width_m']
        assert list(measured[-1].position) == [positions['width']]
        assert all(0 <= width <= .08 and 0 < speed <= .1 for width,speed in goals)
        assert all(len(event['goal_id'])==32 for event in events)
    finally:
        sock.close()
        proc.send_signal(signal.SIGINT)
        try: proc.communicate(timeout=4)
        except subprocess.TimeoutExpired: proc.kill();proc.communicate(timeout=2)
        executor.shutdown();thread.join(timeout=2);action.destroy();node.destroy_node();rclpy.shutdown()
