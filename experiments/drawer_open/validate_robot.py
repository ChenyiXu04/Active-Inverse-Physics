"""Replay new Astribot commands in B, entirely without the original object asset."""
from pathlib import Path
import json,sys,xml.etree.ElementTree as E,numpy as np,mujoco,hashlib
from PIL import Image
from client import BASE
from config import ROBOT
rows=json.loads((BASE/'analysis/heldout_camera_dynamics.json').read_text());start=rows[0]['observation'];q0=rows[0]['q_camera_m']
out=BASE/'twin/robot_validation';out.mkdir(exist_ok=True);(out/'frames').mkdir(exist_ok=True)
root=E.parse(ROBOT/'robot.xml').getroot();root.find('compiler').set('meshdir',str(ROBOT/'robot_meshes'));root.find('option').set('timestep','.002')
for geom in root.findall('.//geom'):
 if geom.get('name')!='floor':geom.set('contype','0');geom.set('conaffinity','1')
tr=E.parse(BASE/'twin/drawer_twin.xml').getroot()
for body in tr.find('worldbody').findall('body'):root.find('worldbody').append(body)
xml=E.tostring(root,encoding='unicode');model=mujoco.MjModel.from_xml_string(xml);data=mujoco.MjData(model)
for n,v in {'astribot_torso_joint_1':.8,'astribot_torso_joint_2':-1.3,'astribot_torso_joint_3':.5,'astribot_arm_right_joint_4':1.2,'estimated_slide':q0}.items():data.qpos[model.joint(n).qposadr]=v
for i in range(7):data.qpos[model.joint(f'astribot_arm_left_joint_{i+1}').qposadr]=start['arm_q_rad'][i]
for i,s in enumerate(['a','b']):data.qpos[model.joint('left_finger_'+s).qposadr]=start['finger_q_m'][i]
keys=E.SubElement(root,'keyframe');E.SubElement(keys,'key',name='home',qpos=' '.join(map(str,data.qpos)))
E.ElementTree(root).write(out/'scene.xml',encoding='unicode')
sys.path.insert(0,str(ROBOT));import robot_env;from control import AstribotObject
robot_env.ROOT=out
class BRobot(AstribotObject):
 def __init__(self):
  super().__init__();self.ren=mujoco.Renderer(self.m,height=720,width=1280);self.opt=mujoco.MjvOption();self.opt.geomgroup[3]=0;self.opt.sitegroup[:]=0;self.next_frame=0.;self.n=0;self.records=[]
  for s in ['a','b']:self.d.ctrl[self.m.actuator('servo_left_finger_'+s).id]=-.02
 def snapshot(self,name):pass
 def step(self,tau):
  super().step(tau)
  # B state is a prediction, not source-object ground truth.
  if self.d.time>=self.next_frame:
   self.ren.update_scene(self.d,camera='onboard_rgbd',scene_option=self.opt);Image.fromarray(self.ren.render()).save(out/f'frames/frame_{self.n:05}.jpg',quality=90);self.n+=1;self.next_frame=self.d.time+.1
  self.rows.clear()
r=BRobot();result=[{'time_s':0.,'q_B_m':float(q0)}];failure=None
for i,row in enumerate(rows[1:]):
 try:
  obs=r.act({'kind':'force','force_world_N':[row['requested_force_x_N'],0,0],'duration_s':.1,'label':f'heldout_{i:03}'})
  result.append({'time_s':float(r.d.time),'q_B_m':float(r.d.qpos[r.m.joint('estimated_slide').qposadr][0]),'observation':obs})
  if i%10==0:print(json.dumps({'i':i,'q_B':result[-1]['q_B_m'],'q_A':row['q_camera_m']}),flush=True)
 except Exception as e:failure=str(e);break
(out/'predictions.json').write_text(json.dumps(result));n=len(result);qA=np.array([x['q_camera_m'] for x in rows[:n]]);qB=np.array([x['q_B_m'] for x in result]);err=qB-qA
metrics={'test':'Same held-out Astribot joint-torque controller commands in independent B','completed_actions':n-1,'planned_actions':len(rows)-1,'failure':failure,'rmse_mm':float(np.sqrt(np.mean(err**2))*1000),'max_error_mm':float(np.max(np.abs(err))*1000),'final_error_mm':float(err[-1]*1000),'pass':bool(failure is None and np.sqrt(np.mean(err**2))<.005 and np.max(np.abs(err))<.015),'thresholds':{'rmse_mm':5,'max_error_mm':15},'initialization':'Camera q and robot proprioception at validation start; prescribed torso posture; zero initial velocity','limitation':'Reconstructed contact shape and friction are approximate; no retuning on held-out data'}
(BASE/'analysis/heldout_robot_metrics.json').write_text(json.dumps(metrics,indent=2));np.savez(BASE/'analysis/heldout_robot_replay.npz',time=np.arange(n)*.1,q=qA,pred=qB);print(json.dumps(metrics,indent=2))
