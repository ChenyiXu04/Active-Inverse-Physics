from client import call,BASE
from perception import cloud,green_mask
import numpy as np,json,sys
mode=sys.argv[1] if len(sys.argv)>1 else 'train'

def measure(c):
 p,r,a=cloud(c['rgbd']);mask=green_mask(r)&(p[:,:,1]>-.045)&(p[:,:,1]<.145)&(p[:,:,2]>.79)&(p[:,:,2]<.87)
 pts=p[mask];x=np.quantile(pts[:,0],.1);front=pts[np.abs(pts[:,0]-x)<.001]
 return .600000367-float(np.median(front[:,0]))
rows=[];c=call('camera',label=mode+'_start');q=measure(c);rows.append({'camera':c,'q_camera_m':q,'observation':call('observe')})
rng=np.random.default_rng(613 if mode=='train' else 772)
force=4.;N=100 if mode=='train' else 60
for i in range(N):
 if i%5==0:force=float(rng.choice([-5.,-3.,-1.,0.,1.,3.,5.]))
 if q>.135:force=4.
 if q<.025:force=-4.
 o=call('act',kind='force',force_world_N=[force,0,0],duration_s=.1,label=f'{mode}_{i:03}_F{force:+g}')
 c=call('camera',label=f'{mode}_{i:03}');q=measure(c)
 rows.append({'camera':c,'q_camera_m':q,'observation':o,'requested_force_x_N':force})
 (BASE/f'analysis/{mode}_camera_dynamics.json').write_text(json.dumps(rows))
 if i%5==0:print(json.dumps({'mode':mode,'i':i,'time':o['time_s'],'q_m':q,'F_request':force,'F_actual':o['complete_tool_contact_load']['force_on_environment_world_N'][0]}),flush=True)
print('Completed '+mode,flush=True)
