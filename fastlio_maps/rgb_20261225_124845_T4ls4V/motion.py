import rosbag,numpy as np,struct
a=[];times=[]
with rosbag.Bag('fastlio.bag') as b:
 for k,m,_ in b.read_messages(topics=['/livox/imu']):
  w=m.angular_velocity;a.append([m.header.stamp.to_sec(),w.x,w.y,w.z])
 for _,m,_ in b.read_messages(topics=['/livox/lidar'],raw=True):
  s=m[1];off=16+struct.unpack_from('<I',s,12)[0]
  times.append(struct.unpack_from('<Q',s,off)[0]*1e-9)
np.savez('motion.npz',a=a,times=times)
