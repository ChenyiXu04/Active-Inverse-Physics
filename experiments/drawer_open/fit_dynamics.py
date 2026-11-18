"""Identify an effective 1-D contact-force model from cameras and robot load sensors."""
from client import BASE
import numpy as np,json
from scipy.optimize import least_squares
from scipy.signal import savgol_filter
rows=json.loads((BASE/'analysis/train_camera_dynamics.json').read_text())[5:];t=np.array([r['camera']['time_s'] for r in rows]);q=np.array([r['q_camera_m'] for r in rows]);t=t-t[0]
sensors=[json.loads(l) for l in (BASE/'observations/robot.jsonl').read_text().splitlines()];start=rows[0]['camera']['time_s'];end=rows[-1]['camera']['time_s']
sensors=[r for r in sensors if start-.011<=r['time_s']<=end+.001]
ts=np.array([r['time_s']-start for r in sensors]);fs=np.array([-r['applied_contact_load']['force_on_environment_world_N'][0] for r in sensors])
# Fixed high-rate integration, with interpolated measured force. No object state.
dt=.002;tt=np.arange(0,t[-1]+dt/2,dt);ff=np.interp(tt,ts,fs)

def predict(params):
 mass,damp,v0,bias=params;pos=q[0];vel=v0;qq=np.empty(len(tt));qq[0]=pos
 decay=np.exp(-damp*dt/mass)
 for i in range(1,len(tt)):
  F=(ff[i-1]+ff[i])/2+bias
  nv=vel*decay+F/damp*(1-decay)
  pos+=vel*mass/damp*(1-decay)+F/damp*(dt-mass/damp*(1-decay));vel=nv
  qq[i]=pos
 return np.interp(t,tt,qq)
sol=least_squares(lambda z:(predict(z)-q),[5.,2.,-.08,0.],bounds=([.01,.01,-.3,-.3],[30,50,.3,.3]),max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10)
m,b,v0,bias=sol.x;pred=predict(sol.x)
fit={'model':'m*qdd + b*qd = measured_force_along_opening_axis + bias; empirical hard stops','mass_effective_kg':m,'damping_effective_Ns_m':b,'force_bias_N':bias,'initial_velocity_m_s':v0,'travel_observed_m':.16003,'training_camera_count':len(t),'training_duration_s':float(t[-1]),'train_rmse_mm':float(np.sqrt(np.mean((pred-q)**2))*1000),'train_max_error_mm':float(np.max(np.abs(pred-q))*1000),'training_source':'HD head RGB-D panel positions and actual tool contact force, not commanded force','limitations':['Effective parameters, not independently measured object mass/material properties','Hard stop from repeated force-and-image observation; loaded compliance not modeled','Ideal simulated depth and contact-force sensor without added noise']}
(BASE/'analysis/dynamics_fit.json').write_text(json.dumps(fit,indent=2));np.savez(BASE/'analysis/dynamics_fit.npz',time=t,q=q,pred=pred,force_time=ts,force=fs)
print(json.dumps(fit,indent=2))
