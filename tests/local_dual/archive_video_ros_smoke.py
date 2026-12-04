import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from foxglove_msgs.msg import CompressedVideo
from std_srvs.srv import Trigger
from teleop_data_collector.archive_video_node import ArchiveVideoNode
rclpy.init()
roles=('head','wrist_left','wrist_right')
profiles={r:dict(source_topic='/input/'+r,output_topic='/devices/'+r+'/color/image_h264',width=64,height=48,fps=20,color_range='limited',matrix='bt709',primaries='bt709',transfer='bt709',color_source='synthetic') for r in roles}
enc=ArchiveVideoNode(profiles)
client=rclpy.create_node('archive_smoke_test')
received={r:[] for r in roles}
pubs={r:client.create_publisher(Image,'/input/'+r,qos_profile_sensor_data) for r in roles}
subs=[client.create_subscription(CompressedVideo,profiles[r]['output_topic'],lambda m,role=r:received[role].append(m),10) for r in roles]
start=client.create_client(Trigger,'/local_dual_archive_video/start')
stop=client.create_client(Trigger,'/local_dual_archive_video/stop')
ex=SingleThreadedExecutor(); ex.add_node(enc); ex.add_node(client)
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end: ex.spin_once(timeout_sec=.01)
def call(c):
 f=c.call_async(Trigger.Request()); end=time.monotonic()+10
 while not f.done() and time.monotonic()<end: ex.spin_once(timeout_sec=.02)
 assert f.done(), 'service timeout'
 result=f.result(); assert result.success,result.message
spin(1); call(start)
for i in range(4):
 for role in roles:
  msg=Image(); msg.header.stamp.sec=1700000000; msg.header.stamp.nanosec=i*50000000; msg.header.frame_id=role; msg.height=48; msg.width=64; msg.encoding='rgb8'; msg.step=192; msg.data=bytes([i*20,80,140])*(64*48); pubs[role].publish(msg)
 spin(.1)
call(stop); spin(.5)
for role, messages in received.items():
 assert len(messages)==4,(role,len(messages))
 assert [m.timestamp.nanosec for m in messages]==[0,50000000,100000000,150000000]
 assert all(m.format=='h264' and m.frame_id==role and len(m.data)>0 for m in messages)
print('ROS video lifecycle passed: 3 cameras, 4 encoded frames each, timestamps preserved')
ex.shutdown(); client.destroy_node(); enc.destroy_node(); rclpy.shutdown()
