"""Local simulator service. Public API exports cameras and robot-owned sensors only."""
import sys,json,traceback,time
from http.server import BaseHTTPRequestHandler,HTTPServer
from pathlib import Path
import numpy as np,mujoco
from PIL import Image
from loader import BASE,ROBOT,build
from config import PORT
sys.path.insert(0,str(ROBOT))
import robot_env
from control import AstribotObject
if (BASE/'observations/robot.jsonl').exists():
 raise RuntimeError('Existing observations detected. Set DRAWER_RUN_DIR to a fresh output directory.')
for folder in ['service','observations','analysis','twin','media','report']:(BASE/folder).mkdir(parents=True,exist_ok=True)
build();robot_env.ROOT=BASE/'service'
# The upstream Robot uses scene.xml; point that name at service-private assembled scene.
scene=BASE/'service/scene.xml'
if not scene.exists():scene.symlink_to('scene_private.xml')
class ServiceRobot(AstribotObject):
 def __init__(self):
  super().__init__();self.home=np.array([.116202,.292057,-.923080,1.327912,1.342603,-.570959,.438749]);self.renderer=mujoco.Renderer(self.m,height=720,width=1280);self.high=mujoco.Renderer(self.m,height=1080,width=1920)
  self.opt=mujoco.MjvOption();self.opt.geomgroup[3]=0;self.opt.sitegroup[:]=0
  self.record=False;self.frame=0;self.cam_index=0;self.next_frame=0.;self.log=open(BASE/'observations/robot.jsonl','a');self.frame_log=open(BASE/'observations/frames.jsonl','a')
 def snapshot(self,name):pass
 def step(self,tau):
  super().step(tau)
  row=self.rows[-1]
  if round(self.d.time/self.m.opt.timestep)%5==0:self.log.write(json.dumps(row)+'\n')
  if self.record and self.d.time>=self.next_frame:
   self.renderer.update_scene(self.d,camera='onboard_rgbd',scene_option=self.opt)
   Image.fromarray(self.renderer.render()).save(BASE/f'media/frame_{self.frame:06}.jpg',quality=90)
   self.frame_log.write(json.dumps({'frame':self.frame,'time_s':float(self.d.time),'phase':self.phase})+'\n');self.frame+=1;self.next_frame=float(self.d.time)+.1
  self.rows.clear()
 def capture(self,label):
  label=''.join(c for c in label if c.isalnum() or c in '_-')
  prefix=BASE/f'observations/cam_{self.cam_index:04}_{label}';self.cam_index+=1
  self.high.update_scene(self.d,camera='onboard_rgbd',scene_option=self.opt)
  rgb=self.high.render();Image.fromarray(rgb).save(str(prefix)+'.png')
  self.high.enable_depth_rendering();depth=self.high.render();self.high.disable_depth_rendering()
  cid=self.m.camera('onboard_rgbd').id;f=(1080/2)/np.tan(np.deg2rad(self.m.cam_fovy[cid]/2))
  np.savez_compressed(str(prefix)+'.npz',depth=depth,camera_origin=self.d.cam_xpos[cid],camera_rotation=self.d.cam_xmat[cid].reshape(3,3),intrinsics=np.array([f,f,959.5,539.5]),time_s=float(self.d.time))
  return {'image':str(prefix)+'.png','rgbd':str(prefix)+'.npz','camera':'onboard_rgbd','parent':'astribot_head_link_2','width':1920,'height':1080,'depth_kind':'optical_axis_z','time_s':float(self.d.time)}
 def dispatch(self,req):
  kind=req.pop('request')
  if kind=='observe':return self.obs()
  if kind=='camera':return self.capture(req.get('label','capture'))
  if kind=='record':self.record=bool(req['enabled']);return {'recording':self.record}
  if kind=='act':
   self.record=True
   try:out=self.act(req)
   finally:
    self.log.flush();self.frame_log.flush();(BASE/'observations/actions.json').write_text(json.dumps(self.actions,indent=2))
   return out
  if kind=='head':
   # Named robot head actuator, no camera teleportation.
   for n,v in req['joints'].items():
    if n not in ['astribot_head_joint_1','astribot_head_joint_2']:raise ValueError('Only robot head joints')
    a=self.m.actuator('servo_'+n).id;lo,hi=self.m.actuator_ctrlrange[a]
    if not lo<=v<=hi:raise ValueError('Head target outside robot range')
    self.d.ctrl[a]=v
   self.hold(1.,req.get('label','head_view'));return self.obs()
  raise ValueError('Unknown request')
r=ServiceRobot()
class Handler(BaseHTTPRequestHandler):
 def do_POST(self):
  try:
   req=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
   with open(BASE/'observations/requests.jsonl','a') as f:f.write(json.dumps(req)+'\n')
   result={'ok':True,'result':r.dispatch(req)}
  except Exception as e:result={'ok':False,'error':str(e),'observation':r.obs()}
  payload=json.dumps(result).encode();self.send_response(200);self.end_headers();self.wfile.write(payload)
 def log_message(self,*args):pass
print(f'Ready: public RGB-D and robot-only interface at 127.0.0.1:{PORT}',flush=True)
HTTPServer(('127.0.0.1',PORT),Handler).serve_forever()
