import numpy as np,json
from pathlib import Path
src=Path('map_camera_init_5cm.pcd').read_bytes()
off=src.index(b'DATA binary\n')+12
p=np.frombuffer(src,'<f4',offset=off).reshape(-1,3)
x,y,z=p.T
m=(x>=-51.5)&(x<=-8.5)&(y<-12)&(y>-19)
x,y,z=p[m].T
rows=[]
for X in range(-50,-9,5):
 s=np.abs(x-X)<1.5
 wall=np.median(y[s&(np.abs(y+12.9+.017*x)<.4)&(z>0)])
 d=wall-y
 a=s&(d>.6)&(d<3)&(np.abs(z-.04*x+.55)<.45)
 h=np.median(z[a])
 b=s&(d>2.8)&(d<5.3)
 rows.append([X,wall,h,b.sum(),(b&(z>h+.25)&(z<h+2)).sum()])
r=np.array(rows)
angle=np.arctan(np.polyfit(r[:,0],r[:,2],1)[0])
c,s=np.cos(angle),np.sin(angle)
R=np.array([[c,0,s],[0,1,0],[-s,0,c]])
out=Path('corridor_level_check')
out.mkdir(exist_ok=True)
q=(p@R.T).astype('<f4')
assert np.isfinite(q).all()
(out/'corridor_level_check.pcd').write_bytes(src[:off]+q.tobytes())
np.savetxt(out/'sections.csv',np.c_[r,-s*r[:,0]+c*r[:,2]],delimiter=',',header='X_m,wall_Y_m,ground_Z_m,band_points,above_ground_points,rotated_Z_m',comments='',fmt='%.5f')
(out/'transform.json').write_text(json.dumps(dict(source='camera_init',target='corridor_level_check',rotation_y_deg=np.degrees(angle),R_target_from_source=R.tolist(),translation_m=[0,0,0],note='Longitudinal reference only. Original trajectory remains in camera_init.'),indent=2))
print(np.degrees(angle),np.ptp(-s*r[:,0]+c*r[:,2]),q.shape)
