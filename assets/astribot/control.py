"""Local simulated Astribot control interface; observations exclude object GT.
No network/hardware connection, object forcing, pose writes, or grasp welds.
"""
import numpy as np
import mujoco
from robot_env import Robot

class AstribotObject(Robot):
 def __init__(self):
  super().__init__()
  for a in range(self.m.nu):
   if not self.m.actuator(a).name.startswith('servo_astribot_arm_left_joint_'):
    j=int(self.m.actuator_trnid[a,0]);self.d.ctrl[a]=self.d.qpos[self.m.jnt_qposadr[j]]

 def step(self, tau):
  super().step(tau)
  o=self.rows[-1]
  if not np.isfinite(self.d.qvel).all() or any(x.number for x in self.d.warning):
   raise RuntimeError('Numerical failure')
  if max(abs(v) for v in o['arm_qvel_rad_s'])>8:
   raise RuntimeError('Simulation guard: joint velocity exceeded 8 rad/s')
  if np.linalg.norm(o['complete_tool_contact_load']['force_on_environment_world_N'])>25:
   raise RuntimeError('Simulation guard: tool contact resultant exceeded 25 N')
  if np.any(self.d.qpos[self.qa]<self.bounds[:,0]-.02) or np.any(self.d.qpos[self.qa]>self.bounds[:,1]+.02):
   raise RuntimeError('Simulation guard: arm joint limit exceeded')
  if np.any(self.d.qfrc_applied) or np.any(self.d.xfrc_applied):
   raise RuntimeError('Unexpected direct external force injection')
 def act(self, action):
  """kind: move / force / hold / gripper. Duration in seconds, vectors in world frame."""
  kind=action['kind']; duration=float(action['duration_s']);label=action.get('label',kind)
  if not np.isfinite(duration) or not .01<=duration<=10:raise ValueError('duration_s must be 0.01..10')
  if kind=='move':
   p,R=self.pose();p=np.asarray(action['position_world_m'],dtype=float)
   R=np.asarray(action.get('rotation_world',R),dtype=float)
   if p.shape!=(3,) or not np.isfinite(p).all():raise ValueError('Invalid position')
   if R.shape!=(3,3) or not np.isfinite(R).all() or not np.allclose(R.T@R,np.eye(3),atol=1e-5) or np.linalg.det(R)<.999:raise ValueError('Invalid rotation')
   self.move(p,R,duration,label)
  elif kind=='force':
   F=np.asarray(action['force_world_N'],dtype=float)
   if F.shape!=(3,) or not np.isfinite(F).all() or np.linalg.norm(F)>10:raise ValueError('Requested force must be <=10 N')
   self.force(F,duration,label,rot_stiffness=2)
  elif kind=='gripper':
   target=float(action['target_m'])
   if not -.02<=target<=.025:raise ValueError('Finger coordinate must be -0.02..0.025 m')
   self.hold(duration,label,grip=target)
  elif kind=='hold':self.hold(duration,label)
  else:raise ValueError('Unknown action kind')
  return self.obs()
 def release_fixture(self):
  raise RuntimeError('This scene contains no setup fixture or grasp weld')
