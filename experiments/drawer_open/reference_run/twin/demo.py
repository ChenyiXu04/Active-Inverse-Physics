"""Portable twin verification. Requires only numpy and mujoco, no original object assets."""
from pathlib import Path
import argparse,json,hashlib
import numpy as np,mujoco
ROOT=Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('--verify',action='store_true');parser.add_argument('--view',action='store_true');args=parser.parse_args()
m=mujoco.MjModel.from_xml_path(str(ROOT/'drawer_twin.xml'));d=mujoco.MjData(m)
if args.view:
 import mujoco.viewer
 mujoco.viewer.launch(m,d)
else:
 frozen=json.loads((ROOT/'FROZEN.json').read_text())
 assert all(hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h for f,h in frozen['files'].items())
 p=json.loads((ROOT/'parameters.json').read_text());a=np.load(ROOT/'heldout_force_replay.npz');t=a['time'];q=a['q'];d.qpos[0]=q[0];mujoco.mj_forward(m,d);hist=[[0.,d.qpos[0]]]
 while d.time<t[-1]-.001:
  d.qfrc_applied[0]=float(np.interp(d.time+.001,a['force_time'],a['force']))+p['force_bias_N'];mujoco.mj_step(m,d);hist.append([d.time,d.qpos[0]])
 hist=np.array(hist);pred=np.interp(t,hist[:,0],hist[:,1]);error=pred-q
 result={'rmse_mm':float(np.sqrt(np.mean(error**2))*1000),'max_error_mm':float(np.max(np.abs(error))*1000),'frozen_hash_verified':True,'original_assets_required':False}
 print(json.dumps(result,indent=2));assert result['rmse_mm']<5 and result['max_error_mm']<15
