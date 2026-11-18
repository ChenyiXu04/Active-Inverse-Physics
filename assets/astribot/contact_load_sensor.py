"""Ideal complete tool-surface contact wrench, no object state/parameters exposed."""
import numpy as np
import mujoco
class ContactLoadSensor:
 def __init__(self,model,tool_body_name='astribot_arm_left_tool_link'):
  self.m=model;self.tool=model.body(tool_body_name).id
  def below(b,ancestor):
   while b:
    if b==ancestor:return True
    b=int(model.body_parentid[b])
   return False
  self.tool_geoms={i for i,b in enumerate(model.geom_bodyid) if below(int(b),self.tool)}
  self.robot_geoms={i for i,b in enumerate(model.geom_bodyid) if (mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_BODY,int(b)) or '').startswith(('astribot','left_finger','right_finger'))}
 def read(self,data):
  ref=data.xpos[self.tool].copy();w=np.zeros(6);contacts=0;other_arm_contacts=0
  for i,c in enumerate(data.contact):
   if c.efc_address<0:continue
   g1,g2=int(c.geom1),int(c.geom2);t1=g1 in self.tool_geoms;t2=g2 in self.tool_geoms
   if t1==t2:continue
   other=g2 if t1 else g1
   if other in self.robot_geoms:continue
   cf=np.zeros(6);mujoco.mj_contactForce(self.m,data,i,cf);R=c.frame.reshape(3,3).T
   # MuJoCo contact wrench is on geom2. Flip if the tool is geom2.
   sign=1. if t1 else -1.;F=sign*(R@cf[:3]);M=sign*(R@cf[3:]);w[:3]+=F;w[3:]+=M+np.cross(c.pos-ref,F);contacts+=1
  return {'force_on_environment_world_N':w[:3].tolist(),'moment_on_environment_at_reference_world_Nm':w[3:].tolist(),'reference_world_m':ref.tolist(),'contact_count':contacts,'coverage':'All external contact surfaces on robot tool and its finger descendants; object identities are not exported.','sensor_model':'Ideal simulated distributed contact load; no tool inertial contribution; no added noise.'}
