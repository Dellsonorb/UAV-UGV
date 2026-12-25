import rosbag,numpy as np,struct
from scipy.spatial.transform import Rotation
t=np.loadtxt('rebuilt_5cm/trajectory_camera_init.csv',delimiter=',',skiprows=1)
with rosbag.Bag('fastlio.bag') as b:
 for i,(k,m,_) in enumerate(b.read_messages(topics=['/livox/lidar'],raw=True)):
  if i not in (1169,1369,1439,1649,1265,1550):continue
  s=m[1];off=36+struct.unpack_from('<I',s,12)[0]
  p=np.ndarray(((len(s)-off)//19,3),'<f4',s,off+4,(19,4))
  x,y,z=Rotation.from_quat(t[i,4:]).apply(p).T
  w=y[(abs(x)<1.5)&(z>-1.2)&(z<.6)]
  print(i,round(t[i,1],1))
  for v in [w[w<-1],w[w>1]]:
   hist,e=np.histogram(v,bins=np.arange(-16,16,.25))
   j=np.argmax(hist)
   print(round(np.median(v[abs(v-e[j]-.125)<.25]),2),hist[j])

