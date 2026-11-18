from client import BASE
from pathlib import Path
from perception import cloud,green_mask
import numpy as np,json,mujoco,hashlib
from scipy.spatial.transform import Rotation
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
report=BASE/'report';report.mkdir(exist_ok=True)
fit=json.loads((BASE/'twin/parameters.json').read_text());vf=json.loads((BASE/'analysis/heldout_force_metrics.json').read_text());vr=json.loads((BASE/'analysis/heldout_robot_metrics.json').read_text())
model=mujoco.MjModel.from_xml_path(str(BASE/'twin/drawer_twin.xml'));data=mujoco.MjData(model);renderer=mujoco.Renderer(model,height=1080,width=1920)
# Set the reconstructed model's camera to the measured head-camera calibration.
def render_match(source,q,label):
 a=np.load(source);cid=model.camera('presentation').id
 model.cam_pos[cid]=a['camera_origin'];quat=Rotation.from_matrix(a['camera_rotation']).as_quat();model.cam_quat[cid]=quat[[3,0,1,2]]
 model.cam_fovy[cid]=2*np.rad2deg(np.arctan(540/a['intrinsics'][1]));data.qpos[model.joint('estimated_slide').qposadr]=q;mujoco.mj_forward(model,data)
 renderer.update_scene(data,camera=cid);rgb=renderer.render();Image.fromarray(rgb).save(report/f'{label}_B.png')
 renderer.enable_depth_rendering();depth=renderer.render();renderer.disable_depth_rendering()
 ar=np.array(Image.open(source.with_suffix('.png')))/255;maskA=green_mask(ar);maskB=green_mask(rgb/255)
 inter=maskA&maskB;valid=inter&(a['depth']<3)
 return {'source':source.name,'silhouette_iou':float(np.sum(inter)/np.sum(maskA|maskB)),'overlap_depth_median_mm':float(np.median(np.abs(depth[valid]-a['depth'][valid]))*1000),'overlap_depth_p90_mm':float(np.quantile(np.abs(depth[valid]-a['depth'][valid]),.9)*1000)}
geo=[]
geo.append(render_match(BASE/'observations/cam_0008_open_c.npz',fit['travel_observed_m'],'open'))
rows=json.loads((BASE/'analysis/heldout_camera_dynamics.json').read_text());rb=json.loads((BASE/'twin/robot_validation/predictions.json').read_text())
geo.append(render_match(BASE/'observations'/Path(rows[-1]['camera']['rgbd']).name,rb[-1]['q_B_m'],'heldout_final'))
(BASE/'analysis/geometry_metrics.json').write_text(json.dumps(geo,indent=2))
# Publication-style numeric plots, actual data only.
a=np.load(BASE/'analysis/dynamics_fit.npz');b=np.load(BASE/'analysis/heldout_force_replay.npz');c=np.load(BASE/'analysis/heldout_robot_replay.npz')
fig,axs=plt.subplots(2,2,figsize=(13.5,8),constrained_layout=True)
axs[0,0].plot(a['time'],a['q']*1000,color='#182d42',label='A: head RGB-D');axs[0,0].plot(a['time'],a['pred']*1000,'--',color='#d08139',label='Fitted model');axs[0,0].set(title='Training: image displacement + measured contact force',xlabel='Time (s)',ylabel='Opening (mm)');axs[0,0].legend()
axs[0,1].plot(c['time'],c['q']*1000,color='#182d42',label='A: head RGB-D');axs[0,1].plot(c['time'],c['pred']*1000,'--',color='#008c88',label='B: same robot commands');axs[0,1].plot(b['time'],b['pred']*1000,':',color='#d08139',label='B: measured force replay');axs[0,1].set(title='Frozen models: new 6-second sequence',xlabel='Time (s)',ylabel='Opening (mm)');axs[0,1].legend()
axs[1,0].plot(c['time'],(c['pred']-c['q'])*1000,color='#008c88',label='Same robot commands');axs[1,0].plot(b['time'],(b['pred']-b['q'])*1000,color='#d08139',label='Measured force replay');axs[1,0].axhline(0,c='grey',lw=.7);axs[1,0].set(title='Prediction error (no intermediate resets)',xlabel='Time (s)',ylabel='B - A (mm)');axs[1,0].legend()
axs[1,1].plot(b['force_time'],b['force'],color='#182d42');axs[1,1].set(title='Actual interaction load in held-out sequence',xlabel='Time (s)',ylabel='Opening-direction contact force (N)')
for ax in axs.flat:ax.grid(alpha=.2)
fig.savefig(report/'validation_curves.png',dpi=160);plt.close(fig)
# Geometry overview: source and independent B under the same camera calibration.
fig,axs=plt.subplots(1,2,figsize=(14,5),constrained_layout=True)
for ax,path,title in zip(axs,[BASE/'observations/cam_0008_open_c.png',report/'open_B.png'],['A: original asset, head camera','B: reconstructed primitives, matched camera']):
 ax.imshow(Image.open(path));ax.set_xlim(700,1100);ax.set_ylim(1080,530);ax.set_title(title);ax.axis('off')
fig.savefig(report/'geometry_comparison.png',dpi=170);plt.close(fig)
print(json.dumps({'geometry':geo,'figures':['validation_curves.png','geometry_comparison.png','open_B.png']},indent=2))
