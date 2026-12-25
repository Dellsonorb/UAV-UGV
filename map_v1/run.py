import argparse,csv,hashlib,json,sys,tempfile,subprocess,shutil
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
base=Path(__file__).resolve().parent
ap=argparse.ArgumentParser(description='Offline FAST-LIO V1. Without a level reference new runs remain in camera_init.')
ap.add_argument('run',help='Directory name below fastlio_maps')
ap.add_argument('--level',nargs=6,type=float,metavar=('X1','Y1','Z1','X2','Y2','Z2'),help='Two XYZ ground points in metres along a known horizontal segment')
ap.add_argument('--reuse',help='Previous v1 output folder name under this run, for adding a reference without replay')
args=ap.parse_args()
def child(root,name):
    if Path(name).name!=name or name in ('','.','..'): ap.error('Expected a directory name')
    return root/name
run=child(base.parent/'fastlio_maps',args.run)
if not (run/'fastlio.bag').is_file(): ap.error('Missing fastlio.bag')
out=Path(tempfile.mkdtemp(prefix='v1_',dir=str(run)))
print(out,flush=True)
files=['map_camera_init_5cm.pcd','trajectory_camera_init.csv','rebuild_report.json','parameters.json']
if args.reuse:
    prev=child(run,args.reuse)
    for f in files: shutil.copy2(prev/f,out/f)
else:
    shutil.copy2(base/'parameters.json',out)
    flags=[]
    for key,value in json.loads((out/'parameters.json').read_text()).items():
        flags.extend(['--'+key,str(value)])
    subprocess.run([sys.executable,str(base/'rebuild_kdtree.py'),str(run/'fastlio.bag'),str(out)]+flags,check=True)
raw=(out/files[0]).read_bytes()
dest=out/'level'
if args.level:
    pts=np.array(args.level).reshape(2,3)
    v=pts[1]-pts[0]
    length=np.linalg.norm(v[:2])
    if not np.isfinite(pts).all() or length<1: ap.error('Use finite points at least 1 m apart horizontally')
    axis=np.array([-v[1],v[0],0])/length
    rotation=Rotation.from_rotvec(axis*np.arctan2(v[2],length))
    R=rotation.as_matrix() if hasattr(rotation,"as_matrix") else rotation.as_dcm()
    off=raw.index(b'DATA binary\n')+12
    xyz=np.frombuffer(raw,'<f4',offset=off).reshape(-1,3)
    dest.mkdir()
    (dest/'map_level.pcd').write_bytes(raw[:off]+(xyz@R.T).astype('<f4').tobytes())
    (dest/'transform.json').write_text(json.dumps(dict(source='camera_init',target='level',reference_xyz_m=pts.tolist(),R_target_from_source=R.tolist(),translation_m=[0,0,0]),indent=2))
elif args.run=='rgb_20261225_124845_T4ls4V' and hashlib.sha256(raw).hexdigest()=='42a8d2bc0bc514298881fc650df87d71d530c747e5e706ae794a2aa6a194a32e':
    subprocess.run([sys.executable,str(base/'corridor_check.py')],cwd=str(out),check=True)
    dest=out/'corridor_level_check'
    R=np.array(json.loads((dest/'transform.json').read_text())['R_target_from_source'])
else:
    print('Saved camera_init only. For longitudinal correction use --reuse',out.name,'--level X1 Y1 Z1 X2 Y2 Z2')
    sys.exit(0)
with (out/files[1]).open() as f: header,*rows=csv.reader(f)
a=np.array([row[1:] for row in rows],float)
rot=Rotation.from_matrix(R) if hasattr(Rotation,"from_matrix") else Rotation.from_dcm(R)
poses=np.column_stack([rot.apply(a[:,:3]),(rot*Rotation.from_quat(a[:,3:])).as_quat()])
with (dest/('trajectory_'+dest.name+'.csv')).open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(header)
    for row,pose in zip(rows,poses): writer.writerow([row[0],*pose])
print('Aligned map and trajectory:',dest)

