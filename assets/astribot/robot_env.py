"""Robot actuation only. No external force, no object state writes or grasp welds.
Simulator has internal access to the scene; exported observations are robot proprioception and wrist wrench.
"""
from pathlib import Path
import xml.etree.ElementTree as E
import json,copy
import numpy as np,mujoco
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from tactile import FingerTactile
from contact_load_sensor import ContactLoadSensor
ROOT=Path(__file__).resolve().parent  # Rebound internally by trusted service
def make_scene():
 pass  # Scene is built once; no runtime object modifications.
class Robot:
 def __init__(self):
  make_scene();self.m=mujoco.MjModel.from_xml_path(str(ROOT/'scene.xml'));self.d=mujoco.MjData(self.m);mujoco.mj_resetDataKeyframe(self.m,self.d,0);mujoco.mj_forward(self.m,self.d)
  self.tactile=FingerTactile(self.m);self.contact_load_sensor=ContactLoadSensor(self.m);self.applied_contact_load=None
  self.names=[f'astribot_arm_left_joint_{i}' for i in range(1,8)];self.jids=np.array([self.m.joint(n).id for n in self.names]);self.qa=self.m.jnt_qposadr[self.jids];self.va=self.m.jnt_dofadr[self.jids];self.aids=np.array([self.m.actuator('servo_'+n).id for n in self.names]);self.sid=self.m.site('left_grasp_center').id;self.tool=self.m.body('astribot_arm_left_tool_link').id
  self.bounds=self.m.jnt_range[self.jids];self.home=self.d.qpos[self.qa].copy();self.rows=[];self.actions=[];self.snapshots={};self.phase='initial';self.last_goal=self.home.copy();self.bias=np.zeros(6)
 def pose(self):return self.d.site_xpos[self.sid].copy(),self.d.site_xmat[self.sid].reshape(3,3).copy()
 def wrench(self):
  local=np.r_[self.d.sensor('left_wrist_force').data,self.d.sensor('left_wrist_torque').data].copy();R=self.d.xmat[self.tool].reshape(3,3);return np.r_[R@local[:3],R@local[3:]]
 def obs(self):
  p,R=self.pose();w=self.wrench();finger=[];ncontacts=0
  wp=self.d.xpos[self.tool].copy();gw=np.zeros(6)
  for name in ['astribot_arm_left_tool_link','left_finger_a','left_finger_b']:
   # Robot-owned tool inertia only; never cabinet mass or inertia.
   try:b=self.m.body(name).id
   except KeyError:continue
   fg=-self.m.body_mass[b]*self.m.opt.gravity;gw[:3]+=fg;gw[3:]+=np.cross(self.d.xipos[b]-wp,fg)
  for con in self.d.contact:
   n1=mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_GEOM,con.geom1) or '';n2=mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_GEOM,con.geom2) or ''
   for suffix in ['a','b']:
    name=f'left_finger_{suffix}_geom'
    if name in [n1,n2] and not ('left_' in (n2 if n1==name else n1)):
     ncontacts+=1;finger.append(suffix)
  return {'complete_tool_contact_load':self.contact_load_sensor.read(self.d),'applied_contact_load':self.applied_contact_load,'finger_tactile':self.tactile.read(self.d),'time_s':float(self.d.time),'phase':self.phase,'arm_q_rad':self.d.qpos[self.qa].tolist(),'arm_qvel_rad_s':self.d.qvel[self.va].tolist(),'grasp_position_m':p.tolist(),'grasp_rotation':R.tolist(),'wrist_wrench_world':w.tolist(),'wrist_position_m':wp.tolist(),'robot_tool_gravity_wrench_world':gw.tolist(),'wrist_gravity_compensated_world':(w-gw).tolist(),'finger_q_m':[float(self.d.qpos[self.m.joint('left_finger_'+s).qposadr][0]) for s in ['a','b']],'finger_contact_sides':sorted(set(finger)),'finger_contact_count':ncontacts,'robot_actuator_torque_Nm':self.d.actuator_force[self.aids].tolist(),'finger_actuator_force_N':[float(self.d.actuator_force[self.m.actuator('servo_left_finger_'+s).id]) for s in ['a','b']]}
 def step(self,tau):
  tau=np.clip(tau,self.m.actuator_ctrlrange[self.aids,0],self.m.actuator_ctrlrange[self.aids,1]);self.d.ctrl[self.aids]=tau
  t0=float(self.d.time);mujoco.mj_step(self.m,self.d);self.applied_contact_load={'start_time_s':t0,'end_time_s':float(self.d.time),**self.contact_load_sensor.read(self.d)};mujoco.mj_forward(self.m,self.d)
  if not np.isfinite(self.d.qpos).all():raise RuntimeError('Non-finite state')
  if len(self.rows)%1==0:self.rows.append(self.obs())
 def ik(self,pos,R):
  # FK on an independent robot-state copy. No object joints queried or changed.
  kd=mujoco.MjData(self.m);kd.qpos[:]=self.d.qpos;seed=self.d.qpos[self.qa].copy()
  def fun(q):
   kd.qpos[self.qa]=q;mujoco.mj_forward(self.m,kd);cur=kd.site_xmat[self.sid].reshape(3,3);rot=Rotation.from_matrix(R@cur.T).as_rotvec()
   return np.r_[6*(kd.site_xpos[self.sid]-pos),.7*rot,.002*(q-seed)]
  sol=least_squares(fun,np.clip(seed,self.bounds[:,0]+1e-5,self.bounds[:,1]-1e-5),bounds=(self.bounds[:,0]+1e-5,self.bounds[:,1]-1e-5),max_nfev=300)
  # Robot-only alternate seeds, fixed before any object calibration.
  if np.linalg.norm(fun(sol.x)[:3])/6>.003 or np.linalg.norm(fun(sol.x)[3:6])/.7>.04:
   for alternate in [self.home,(self.home+seed)/2]:
    candidate=least_squares(fun,np.clip(alternate,self.bounds[:,0]+1e-5,self.bounds[:,1]-1e-5),bounds=(self.bounds[:,0]+1e-5,self.bounds[:,1]-1e-5),max_nfev=300)
    if np.linalg.norm(fun(candidate.x)[:6])<np.linalg.norm(fun(sol.x)[:6]):sol=candidate

  err=fun(sol.x);return sol.x,float(np.linalg.norm(err[:3])/6),float(np.linalg.norm(err[3:6])/.7)
 def move(self,pos,R,duration,label):
  self.phase=label;target,pe,re=self.ik(np.array(pos),R)
  self.actions.append({'phase':label,'type':'joint_PD_trajectory_from_robot_IK','target_position_m':np.asarray(pos).tolist(),'duration_s':duration,'ik_position_error_m':pe,'ik_orientation_error_rad':re})
  if pe>.012 or re>.12:raise RuntimeError(f'Unreachable requested pose: {pe} m {re} rad')
  start=self.d.qpos[self.qa].copy();N=round(duration/self.m.opt.timestep)
  for i in range(N):
   t=(i+1)/N;s=3*t*t-2*t*t*t;qd=start+(target-start)*s;vd=(target-start)*(6*t-6*t*t)/duration
   self.step(400*(qd-self.d.qpos[self.qa])+8*(vd-self.d.qvel[self.va]))
  self.last_goal=target;self.snapshot(label)
 def hold(self,duration,label,grip=None):
  self.phase=label
  if grip is not None:
   for s in ['a','b']:self.d.ctrl[self.m.actuator('servo_left_finger_'+s).id]=grip
  self.actions.append({'phase':label,'type':'hold_robot_pose','duration_s':duration,'finger_target_m':grip})
  for i in range(round(duration/self.m.opt.timestep)):self.step(400*(self.last_goal-self.d.qpos[self.qa])-8*self.d.qvel[self.va])
  self.snapshot(label)
 def release_fixture(self):
  self.d.eq_active[self.m.equality('setup_door_hold').id]=False
  self.actions.append({'type':'disable_setup_fixture','time_s':float(self.d.time),'note':'No weld, no external force, no object pose write'})
 def force(self,F,duration,label,rot_stiffness=0.):
  self.phase=label;F=np.asarray(F);p0,R0=self.pose();posture=self.d.qpos[self.qa].copy();jp=np.zeros((3,self.m.nv));jr=np.zeros((3,self.m.nv))
  self.actions.append({'phase':label,'type':'robot_joint_torque_from_cartesian_force','requested_world_force_N':F.tolist(),'duration_s':duration,'rotational_stiffness':rot_stiffness})
  for i in range(round(duration/self.m.opt.timestep)):
   mujoco.mj_jacSite(self.m,self.d,jp,jr,self.sid);Jp=jp[:,self.va];Jr=jr[:,self.va];qd=self.d.qvel[self.va];p,R=self.pose()
   v=Jp@qd;omega=Jr@qd;rot=Rotation.from_matrix(R0@R.T).as_rotvec()
   tau=Jp.T@(F-25*v)+Jr.T@(rot_stiffness*rot-.35*omega)
   J=np.vstack([Jp,Jr]);null=np.eye(7)-np.linalg.pinv(J,rcond=1e-4)@J
   tau+=null@(2*(posture-self.d.qpos[self.qa])-2*qd)
   # Joint-range protection applies solely to robot joints.
   q=self.d.qpos[self.qa];tau+=100*np.maximum(0,self.bounds[:,0]+.03-q)-100*np.maximum(0,q-self.bounds[:,1]+.03)
   self.step(tau)
  self.last_goal=self.d.qpos[self.qa].copy();self.snapshot(label)
 def snapshot(self,name):
  self.snapshots[name]={'qpos':self.d.qpos.copy(),'ctrl':self.d.ctrl.copy(),'eq_active':self.d.eq_active.copy()}
 def save(self):
  (ROOT/'data/robot_sensor_samples.jsonl').write_text('\n'.join(json.dumps(r) for r in self.rows)+'\n')
  (ROOT/'data/actions.json').write_text(json.dumps(self.actions,indent=2))
  # Full states are replay-only environment data; not an estimation input.
  np.savez_compressed(ROOT/'data/replay_states.npz',**{name+'__'+k:v for name,d in self.snapshots.items() for k,v in d.items()})
