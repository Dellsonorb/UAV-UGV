import rosbag,numpy as np,struct,cv2
from pathlib import Path
out=Path('fence_test')
out.mkdir(exist_ok=True)
t=np.loadtxt('rebuilt_5cm/trajectory_camera_init.csv',delimiter=',',skiprows=1)
with rosbag.Bag('fastlio.bag') as b:
 for i,(_,m,_) in enumerate(b.read_messages(topics=['/camera/color/image_raw'])):
  if i in (1700,1820,1940,2050,2150,2260,2380,2480):
   im=np.frombuffer(m.data,np.uint8).reshape(480,640,3)
   cv2.imwrite(str(out/(str(i)+'.jpg')),cv2.resize(im[:,:,::-1],(320,240)))
 for _,m,_ in b.read_messages(topics=['/livox/lidar'],raw=True):
  s=m[1];off=16+struct.unpack_from('<I',s,12)[0]
  print(struct.unpack_from('<III',s),struct.unpack_from('<QI',s,off),len(s),off,struct.unpack_from('<IfffBBB',s,off+20),t[0,0]);break
