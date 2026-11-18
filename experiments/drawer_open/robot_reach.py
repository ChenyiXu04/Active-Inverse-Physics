# Robot-only planning. No target model is loaded.
import mujoco,numpy as np,json
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from pathlib import Path
from client import call,BASE
from config import ROBOT
model=mujoco.MjModel.from_xml_path(str(ROBOT/'robot.xml'));data=mujoco.MjData(model)
for name,v in {'astribot_torso_joint_1':.25,'astribot_torso_joint_2':-.5,'astribot_torso_joint_3':.25}.items():data.qpos[model.joint(name).qposadr]=v
jids=[model.joint('astribot_arm_left_joint_'+str(i)).id for i in range(1,8)];qa=model.jnt_qposadr[jids];bounds=model.jnt_range[jids];sid=model.site('left_grasp_center').id
rng=np.random.default_rng(8);results=[]
for torso in [[.6,-1.2,.6],[.8,-1.3,.5],[1.,-1.5,.5],[.5,-1.5,1.]]:
 for name,v in zip(['astribot_torso_joint_1','astribot_torso_joint_2','astribot_torso_joint_3'],torso):data.qpos[model.joint(name).qposadr]=v
 R=np.array([[0,-1,0],[0,0,-1],[1,0,0]])
 for p in [[.40,.05,.84],[.54,.05,.84]]:
  def fun(q):
   data.qpos[qa]=q;mujoco.mj_forward(model,data)
   return np.r_[6*(data.site_xpos[sid]-p),.7*Rotation.from_matrix(R@data.site_xmat[sid].reshape(3,3).T).as_rotvec()]
  best=None
  for i in range(5):
   seed=rng.uniform(bounds[:,0]+.001,bounds[:,1]-.001)
   sol=least_squares(fun,seed,bounds=(bounds[:,0]+1e-6,bounds[:,1]-1e-6),max_nfev=150)
   loss=np.linalg.norm(sol.fun)
   if best is None or loss<best['loss']:best={'torso':torso,'p':p,'R':R.tolist(),'q':sol.x.tolist(),'loss':loss}
   if loss<.0001:break
  results.append(best)
print(json.dumps(results,indent=2));(BASE/'analysis/robot_reach.json').write_text(json.dumps(results,indent=2))
