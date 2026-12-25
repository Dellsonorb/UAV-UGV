import rosbag,numpy as np,struct
from pathlib import Path
out=Path('static_20261225_1341');out.mkdir(exist_ok=True)
for j,run in enumerate(['rgb_20261225_133851_tKXjiD','rgb_20261225_134012_PnbKlJ','rgb_20261225_134058_0p9jOF'],1):
 p=[];imu=[];odo=[]
 with rosbag.Bag(run+'/fastlio.bag') as b:
  print(run,b.get_end_time()-b.get_start_time())
  for k,m,t in b.read_messages(topics=['/livox/imu','/Odometry']):
   if k=='/livox/imu':
    a=m.linear_acceleration;w=m.angular_velocity;imu.append([a.x,a.y,a.z,w.x,w.y,w.z])
   else:
    a=m.pose.pose.position;odo.append([a.x,a.y,a.z])
  for i,(_,m,_) in enumerate(b.read_messages(topics=['/livox/lidar'],raw=True)):
   s=m[1];off=16+struct.unpack_from('<I',s,12)[0]
   base,n=struct.unpack_from('<QI',s,off)
   assert len(s)==off+20+19*n
   a=np.ndarray((n,3),'<f4',s,off+24,(19,4))
   d=np.linalg.norm(a,axis=1)
   p.append(a[(d>.4)&(d<30)])
 print(len(p),len(imu),len(odo),np.ptp(odo,axis=0),np.mean(imu,0),np.std(imu,0))
 np.savez(out/('S%d.npz'%j),imu=imu,odo=odo,**{str(i):a for i,a in enumerate(p) if i%10==5})
