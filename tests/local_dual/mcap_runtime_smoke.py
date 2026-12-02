import os, signal, struct, subprocess, tempfile, time, ctypes, zlib
from pathlib import Path
import rclpy
from sensor_msgs.msg import JointState
root=Path(tempfile.mkdtemp(prefix='mcap-smoke-')); bag=root/'bag'
rclpy.init(); node=rclpy.create_node('mcap_smoke_publisher'); publisher=node.create_publisher(JointState,'/mcap_smoke/joints',10)
process=subprocess.Popen(['ros2','bag','record','-s','mcap','--storage-config-file','/work/data_collection/config/local_dual_mcap_writer.yaml','-o',str(bag),'/mcap_smoke/joints'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,start_new_session=True)
try:
 deadline=time.monotonic()+12
 while publisher.get_subscription_count()==0 and time.monotonic()<deadline:
  if process.poll() is not None: raise RuntimeError(process.stdout.read().decode())
  rclpy.spin_once(node,timeout_sec=.05)
 if not publisher.get_subscription_count(): raise RuntimeError('recorder did not subscribe')
 for i in range(30):
  m=JointState(); m.header.stamp=node.get_clock().now().to_msg(); m.name=['joint']; m.position=[float(i)]; publisher.publish(m); rclpy.spin_once(node,timeout_sec=.03)
 time.sleep(.5)
finally:
 if process.poll() is None: os.killpg(process.pid,signal.SIGINT)
 try: output=process.communicate(timeout=15)[0].decode()
 except subprocess.TimeoutExpired:
  os.killpg(process.pid,signal.SIGKILL); output=process.communicate()[0].decode(); raise RuntimeError('recorder did not exit')
 node.destroy_node(); rclpy.shutdown()
if process.returncode: raise RuntimeError('record failed: '+output)
files=list(bag.glob('*.mcap')); assert len(files)==1,files
with files[0].open('rb') as f:
 assert f.read(8)==b'\x89MCAP0\r\n'
 chunks=[]; footer=None; counts={}; timings=[]
 while True:
  record_offset=f.tell(); head=f.read(9)
  if head==b'\x89MCAP0\r\n' or not head: break
  assert len(head)==9
  op,n=struct.unpack('<BQ',head); data=f.read(n); assert len(data)==n
  counts[op]=counts.get(op,0)+1
  if op==6:
   size=struct.unpack_from('<Q',data,16)[0]; crc=struct.unpack_from('<I',data,24)[0]; length=struct.unpack_from('<I',data,28)[0]; codec=data[32:32+length].decode()
   compressed_size=struct.unpack_from('<Q',data,32+length)[0]; compressed=data[40+length:]
   assert len(compressed)==compressed_size
   zstd=ctypes.CDLL('libzstd.so.1'); zstd.ZSTD_decompress.restype=ctypes.c_size_t
   dest=ctypes.create_string_buffer(size); actual=zstd.ZSTD_decompress(dest,size,compressed,len(compressed))
   assert actual==size and zlib.crc32(dest.raw)==crc, 'chunk CRC mismatch'
   raw=dest.raw; offset=0
   while offset < len(raw):
    inner_op, inner_size=struct.unpack_from('<BQ',raw,offset); offset+=9
    payload=raw[offset:offset+inner_size]; offset+=inner_size
    if inner_op==5:
     _,_,log_ns,publish_ns=struct.unpack_from('<HIQQ',payload)
     sec,nsec=struct.unpack_from('<iI',payload,22+4)
     timings.append((log_ns,publish_ns,sec*1_000_000_000+nsec))
   chunks.append((crc,codec))
  if op==2: footer=struct.unpack('<QQI',data); footer_offset=record_offset
 assert chunks and all(crc and codec=='zstd' for crc,codec in chunks),chunks
 assert footer and footer[2] and counts.get(8,0) and counts.get(11,0),(footer,counts)
 f.seek(footer[0]); summary=f.read(footer_offset+9+16-footer[0]); assert zlib.crc32(summary)==footer[2], 'summary CRC mismatch'
print('MCAP runtime check passed: chunk zstd and verified CRC, verified summary CRC, chunk index and statistics; messages published=30')

print('MCAP timestamps:',len(timings),'messages; log_time equals publish_time:',sum(a==b for a,b,c in timings),'; publish_time equals header:',sum(b==c for a,b,c in timings))
assert len(timings)==30, len(timings)
