import rosbag,numpy as np,struct
from pathlib import Path
out={}
with rosbag.Bag('fastlio.bag') as b:
 for i,(_,m,_) in enumerate(b.read_messages(topics=['/livox/lidar'],raw=True)):
  if i>1660:break
  if i not in (1169,1265,1369,1439,1550,1649) and (i<1160 or i%20):continue
  s=m[1];off=16+struct.unpack_from('<I',s,12)[0]
  base,n=struct.unpack_from('<QI',s,off)
  assert len(s)==off+20+19*n
  a=np.frombuffer(s,dtype=[('dt','<u4'),('xyz','<f4',3),('r','u1'),('tag','u1'),('line','u1')],offset=off+20)
  p=a['xyz']
  keep=(np.linalg.norm(p,axis=1)>.5)&(np.linalg.norm(p,axis=1)<25)
  out[str(i)]=np.column_stack([p[keep],a['r'][keep],a['dt'][keep]*1e-6]).astype('f4')
  if i==1169: print(s[16:off],n)
np.savez_compressed('raw_audit.npz',**out)
