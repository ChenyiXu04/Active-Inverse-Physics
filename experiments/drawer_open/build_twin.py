"""Independent generative twin: exclusively observed camera surfaces and fitted dynamics."""
from client import BASE
from perception import cloud,green_mask
import numpy as np,json,xml.etree.ElementTree as E,hashlib,datetime
fit=json.loads((BASE/'analysis/dynamics_fit.json').read_text())
p,r,a=cloud(BASE/'observations/cam_0008_open_c.npz');g=p[green_mask(r)]
# Bounds and planes come from the depth image, not from the original XML.
body_bounds=np.quantile(g,[.001,.999],axis=0)
front=float(np.median(g[(g[:,0]<.442)&(g[:,2]>.79)&(g[:,2]<.89),0]));closed=.600000367
travel=closed-front
moving=g[g[:,0]<.598];ymn,ymx=np.quantile(moving[:,1],[.001,.999]);ztop=float(np.quantile(moving[:,2],.999));zbot=.780 # lower exposed panel edge, rounded to image resolution
inside=moving[(moving[:,0]>.46)&(moving[:,1]>-.025)&(moving[:,1]<.125)]
# Largest horizontal interior plane is the observed floor.
zfloor=float(np.median(inside[inside[:,2]<.81,2]));rear=g[(g[:,0]>.46)&(g[:,1]>-.025)&(g[:,1]<.125)&(g[:,2]>.81)&(g[:,2]<.89)]
xrear_inside=float(np.median(rear[:,0])+travel)
parameters={**fit,'travel_observed_m':travel,'axis_world':[-1,0,0],'closed_front_x_m':closed,'geometry':{'all_visible_green_bounds_m':body_bounds.tolist(),'drawer_y_bounds_m':[ymn,ymx],'drawer_top_m':ztop,'drawer_floor_interior_m':zfloor,'drawer_rear_interior_closed_x_m':xrear_inside,'completed_wall_thickness_m':.016,'handle_bar_center_m':[.54,.05,.84],'handle_radius_m':.008},'geometry_caveats':['Hidden underside and back completed with planar walls; not recovered original meshes','Panel lower edge and handle dimensions rounded at millimeter scale','Rigid prismatic constraint is an inferred model class','Rotational inertia is a box approximation and not identified by this experiment']}
root=E.Element('mujoco',model='independent_rgbd_drawer_twin');E.SubElement(root,'compiler',angle='radian',autolimits='true');E.SubElement(root,'option',timestep='.002',integrator='implicitfast',gravity='0 0 -9.81')
vis=E.SubElement(root,'visual');E.SubElement(vis,'global',offwidth='1920',offheight='1080');E.SubElement(vis,'headlight',ambient='.4 .4 .4')
world=E.SubElement(root,'worldbody');E.SubElement(world,'light',pos='0 -1 3',diffuse='.8 .8 .8');E.SubElement(world,'geom',name='floor',type='plane',size='3 3 .1',rgba='.85 .87 .88 1')
E.SubElement(world,'camera',name='presentation',pos='.12 -.6 1.25',xyaxes='.694 -.720 0 .45 .434 .78')
def box(parent,name,lo,hi,color,collision=True):
 lo,hi=np.array(lo),np.array(hi);return E.SubElement(parent,'geom',name=name,type='box',pos=' '.join(map(str,(lo+hi)/2)),size=' '.join(map(str,(hi-lo)/2)),rgba=color,mass='0',contype='1' if collision else '0',conaffinity='1' if collision else '0')
# Internal shell-drawer collisions are disabled by contact masks below; joint carries the constraint.
static=E.SubElement(world,'body',name='reconstructed_cabinet')
lowy,highy=float(body_bounds[0,1]),float(body_bounds[1,1]);back=float(body_bounds[1,0]);top=float(body_bounds[1,2]);bottom=.75
box(static,'cabinet_top',[closed,lowy,.9005],[back,highy,top],'.35 .75 .35 1')
box(static,'cabinet_left',[closed,lowy,bottom],[back,ymn-.001,.9005],'.35 .75 .35 1')
box(static,'cabinet_right',[closed,ymx+.001,bottom],[back,highy,.9005],'.35 .75 .35 1')
box(static,'cabinet_base',[closed,lowy,bottom],[back,highy,zbot-.001],'.35 .75 .35 1')
box(static,'cabinet_back',[back-.016,lowy,bottom],[back,highy,top],'.35 .75 .35 1')
drawer=E.SubElement(world,'body',name='reconstructed_drawer')
E.SubElement(drawer,'joint',name='estimated_slide',type='slide',axis='-1 0 0',range=f'0 {travel}',damping=str(fit['damping_effective_Ns_m']),armature='0')
E.SubElement(drawer,'inertial',pos=f'{(closed+xrear_inside)/2} .05 .84',mass=str(fit['mass_effective_kg']),diaginertia='.04 .04 .04')
color='.4 .8 .4 1';th=.016
box(drawer,'drawer_front',[closed,ymn,zbot],[closed+th,ymx,ztop],color)
box(drawer,'drawer_bottom',[closed+th,ymn,zfloor-th],[xrear_inside+th,ymx,zfloor],color)
box(drawer,'drawer_left',[closed+th,ymn,zfloor],[xrear_inside+th,ymn+th,ztop],color)
box(drawer,'drawer_right',[closed+th,ymx-th,zfloor],[xrear_inside+th,ymx,ztop],color)
box(drawer,'drawer_back',[xrear_inside,ymn,zfloor],[xrear_inside+th,ymx,ztop],color)
for name,ends in [('bar',[.54,0,.84,.54,.1,.84]),('left',[.54,0,.84,.60,0,.84]),('right',[.54,.1,.84,.60,.1,.84])]:E.SubElement(drawer,'geom',name='handle_'+name,type='capsule',fromto=' '.join(map(str,ends)),size='.008',mass='0',rgba='.86 .87 .86 1',friction='1 .005 .0001')
# Only robot contact is relevant. Avoid artificial collisions between reconstructed shell components.
for geom in list(static.iter('geom'))+list(drawer.iter('geom')):geom.set('contype','1');geom.set('conaffinity','0')
E.indent(root);E.ElementTree(root).write(BASE/'twin/drawer_twin.xml',encoding='unicode')
(BASE/'twin/parameters.json').write_text(json.dumps(parameters,indent=2))
# Freeze before collecting any held-out observations.
files=['drawer_twin.xml','parameters.json'];manifest={'frozen_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'files':{f:hashlib.sha256((BASE/'twin'/f).read_bytes()).hexdigest() for f in files},'validation_protocol':{'new_actions_after_freeze':True,'duration_s':6,'camera_period_s':.1,'force_request_N':[-5,-3,-1,0,1,3,5],'primary_metric':'Open-loop displacement error under replay of measured contact load','threshold_rmse_m':.005,'threshold_max_m':.015,'secondary':'Optional same-command Astribot replay is evaluated separately from force-input replay'}}
(BASE/'twin/FROZEN.json').write_text(json.dumps(manifest,indent=2));print(json.dumps(parameters,indent=2))
