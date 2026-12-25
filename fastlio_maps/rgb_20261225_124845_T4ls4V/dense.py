import rosbag,numpy as np,struct
from scipy.spatial.transform import Rotation
from pathlib import Path
out=Path('fence_test');out.mkdir(exist_ok=True)
t=np.loadtxt('rebuilt_5cm/trajectory_camera_init.csv',delimiter=',',skiprows=1)
T=(t[:,0]-t[0,0])*1e-9
q=t[:,4:].copy()
q*=np.cumprod(np.r_[1,np.where((q[1:]*q[:-1]).sum(1)<0,-1,1)])[:,None]
data=[];cloud=[]
def add(dst,p,i):
 x,y,z=p.T
 mask=(x>-54)&(x<-7)&(y>-29)&(y<-10)&(z-.03915*x>-.95)&(z-.03915*x<3)
 dst.append(np.column_stack([p[mask],np.full(mask.sum(),i)]).astype('f4'))
with rosbag.Bag('fastlio.bag') as b:
 for i,(_,m,_) in enumerate(b.read_messages(topics=['/livox/lidar'],raw=True)):
  if not 990<=i<=1780:continue
  s=m[1];off=16+struct.unpack_from('<I',s,12)[0]
  base,n=struct.unpack_from('<QI',s,off)
  assert len(s)==off+20+19*n
  a=np.ndarray((n,3),'<f4',s,off+24,(19,4))
  dt=np.ndarray((n,),'<u4',s,off+20,(19,))
  mask=(np.sum(a*a,axis=1)>.09)&(np.sum(a*a,axis=1)<225)
  times=((base-t[0,0])+dt[mask])*1e-9
  j=np.searchsorted(T,times)
  w=((times-T[j-1])/(T[j]-T[j-1]))[:,None]
  rot=Rotation.from_quat(q[j-1]*(1-w)+q[j]*w)
  p=rot.apply(a[mask]+[-.011,-.02329,.04412])+t[j-1,1:4]*(1-w)+t[j,1:4]*w
  add(data,p,i)
 for i,(_,m,_) in enumerate(b.read_messages(topics=['/uav1/mid360_world_point'])):
  if 990<=i<=1780:add(cloud,np.frombuffer(m.data,'<f4').reshape(-1,m.point_step//4)[:,:3],i)
for name,ds in [('raw',data),('registered',cloud)]:
 p=np.concatenate(ds);x,y,z,i=p.T
 d=-12.99-.019*x-y;h=z-.03915*x+.52
 keep=(h>.25)&(h<2.5)
 print(name,len(p),sum(keep&(d>3)&(d<5)))
 np.save(out/(name+'.npy'),p[keep])
