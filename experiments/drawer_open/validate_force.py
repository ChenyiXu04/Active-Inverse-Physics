"""Frozen B validation: replay A's measured tool force, not its object trajectory."""
from client import BASE
import numpy as np,json,mujoco,hashlib
fit=json.loads((BASE/'twin/parameters.json').read_text());frozen=json.loads((BASE/'twin/FROZEN.json').read_text())
assert all(hashlib.sha256((BASE/'twin'/f).read_bytes()).hexdigest()==h for f,h in frozen['files'].items())
rows=json.loads((BASE/'analysis/heldout_camera_dynamics.json').read_text());times=np.array([r['camera']['time_s'] for r in rows]);q=np.array([r['q_camera_m'] for r in rows]);start=times[0];t=times-start
sensors=[json.loads(l) for l in (BASE/'observations/robot.jsonl').read_text().splitlines()];sensors=[r for r in sensors if start-.011<=r['time_s']<=times[-1]+.001]
ts=np.array([r['time_s']-start for r in sensors]);fs=np.array([-r['applied_contact_load']['force_on_environment_world_N'][0] for r in sensors])
m=mujoco.MjModel.from_xml_path(str(BASE/'twin/drawer_twin.xml'));d=mujoco.MjData(m);jid=m.joint('estimated_slide').id;qa=m.jnt_qposadr[jid];va=m.jnt_dofadr[jid]
d.qpos[qa]=q[0];d.qvel[va]=0.;mujoco.mj_forward(m,d)
# Initial velocity is zero after the preceding unloaded settling action; no fitting to held-out targets.
trajectory=[[0.,float(d.qpos[qa])]]
while d.time<t[-1]-.001:
 d.qfrc_applied[va]=float(np.interp(d.time+.001,ts,fs))+fit['force_bias_N'];mujoco.mj_step(m,d);trajectory.append([float(d.time),float(d.qpos[qa])])
trajectory=np.array(trajectory);pred=np.interp(t,trajectory[:,0],trajectory[:,1]);err=pred-q
metrics={'test':'Frozen independent MuJoCo model, actual contact-force replay','camera_count':len(t),'duration_s':float(t[-1]),'rmse_mm':float(np.sqrt(np.mean(err**2))*1000),'max_error_mm':float(np.max(np.abs(err))*1000),'final_error_mm':float(err[-1]*1000),'observed_q_min_max_m':[float(q.min()),float(q.max())],'pass':bool(np.sqrt(np.mean(err**2))<.005 and np.max(np.abs(err))<.015),'thresholds':{'rmse_mm':5,'max_error_mm':15},'initialization':'First held-out camera displacement and zero velocity after settling; no subsequent state resets','limitation':'Measured contact forces are supplied from A; this does not test B grasp/contact prediction','frozen_hashes_verified':True}
np.savez(BASE/'analysis/heldout_force_replay.npz',time=t,q=q,pred=pred,force_time=ts,force=fs,continuous=trajectory)
(BASE/'analysis/heldout_force_metrics.json').write_text(json.dumps(metrics,indent=2));print(json.dumps(metrics,indent=2))
