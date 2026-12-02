import os, signal, subprocess, time
import rclpy
from sensor_msgs.msg import JointState,Image,CompressedImage,CameraInfo
from diagnostic_msgs.msg import DiagnosticArray
from foxglove_msgs.msg import CompressedVideo
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
msgs=[JointState(),Image(),CompressedImage(),CameraInfo(),DiagnosticArray(),CompressedVideo(),TFMessage(),String()]
for msg in msgs[:5]: msg.header.stamp.sec=1700000000;msg.header.stamp.nanosec=123456789
msgs[5].timestamp.sec=1700000000;msgs[5].timestamp.nanosec=123456789;msgs[5].format='h264';msgs[5].data=[1,2,3]
msgs[7].data='event'
rclpy.init();node=rclpy.create_node('multi_publisher'); pubs=[node.create_publisher(type(m),'/sample'+str(i),qos_profile_sensor_data) for i,m in enumerate(msgs)]
p=subprocess.Popen(['ros2','bag','record','-s','mcap','--storage-config-file','/work/data_collection/config/local_dual_mcap_writer.yaml','-o','/tmp/mcap_retime/multi_bag']+['/sample'+str(i) for i in range(len(msgs))],start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT)
try:
 end=time.monotonic()+15
 while min(pub.get_subscription_count() for pub in pubs)==0 and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
 assert min(pub.get_subscription_count() for pub in pubs)>0
 for m,pub in zip(msgs,pubs):pub.publish(m)
 time.sleep(1)
finally:
 os.killpg(p.pid,signal.SIGINT);p.wait(timeout=15);node.destroy_node();rclpy.shutdown()
assert p.returncode==0
