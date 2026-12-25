import rosbag,numpy as np,struct
from scipy.spatial.transform import Rotation as R
with rosbag.Bag('rgb_20261225_134058_0p9jOF/fastlio.bag') as b:
 g=np.mean([[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z] for _,m,_ in b.read_messages(topics=['/livox/imu'])],axis=0)
 g=R.from_euler('y',10,degrees=True).apply(g)
 v=np.cross(g,[0,0,1]);rot=R.from_rotvec(v/np.linalg.norm(v)*np.arctan2(np.linalg.norm(v),g[2]))
 rows=[]
 for i,(_,m,_) in enumerate(b.read_messages(topics=['/livox/lidar'],raw=True)):
  s=m[1];off=36+struct.unpack_from('<I',s,12)[0]
  p=np.ndarray(((len(s)-off)//19,3),'<f4',s,off+4,(19,4))
  x,y,z=rot.apply(p).T
  a=.136276234;r=np.hypot(1,a);l=(x+a*y)/r;d=(y-a*x+3.56446188)/r
  j=(abs(l)<10)&(z>-.3)&(z<2.1)
  k=j&(abs(y-.0114191856*x-5.01181)<.15)
  rows.append([k.sum(),(j&(abs(d-12.8)<.2)).sum(),(j&(abs(d-12.8)<.5)).sum(),(k&(z>1.65)).sum()])
 print(len(rows),np.sum(rows,0),np.max(rows,0))
