"""Robot-mounted calibrated RGB/range sensor. No fixed world camera fallback."""
import numpy as np,mujoco
NAME='onboard_rgbd'
def camera(model,data,index=0,res=160):
 if index!=0:raise ValueError('Only camera 0 exists: robot head-mounted onboard_rgbd')
 if not isinstance(res,int) or not 16<=res<=640:raise ValueError('resolution must be 16..640')
 cid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_CAMERA,NAME)
 if cid<0:raise RuntimeError('Head-mounted camera missing')
 origin=data.cam_xpos[cid].copy();rotation=data.cam_xmat[cid].reshape(3,3).copy();fov=float(model.cam_fovy[cid]);v,u=np.mgrid[0:res,0:res];f=(res/2)/np.tan(np.deg2rad(fov/2));x=(u+.5-res/2)/f;y=-(v+.5-res/2)/f
 local=np.stack([x,y,-np.ones_like(x)],axis=-1).reshape(-1,3);local/=np.linalg.norm(local,axis=1)[:,None];dirs=local@rotation.T
 ids=np.zeros(len(dirs),np.int32);dist=np.zeros(len(dirs));mujoco.mj_multiRay(model,data,origin,dirs.ravel(),np.array([1,1,1,0,1,1],np.uint8),True,-1,ids,dist,None,len(dirs),5.)
 ok=ids>=0;rgb=np.zeros((len(dirs),3));rgb[ok]=model.geom_rgba[ids[ok],:3];dist=np.round(dist,4);pts=origin+dirs*dist[:,None]
 return dict(camera=index,camera_name=NAME,parent_body='astribot_head_link_2',resolution=res,origin=origin.tolist(),camera_to_world_rotation=rotation.tolist(),intrinsics={'fx':f,'fy':f,'cx':res/2-.5,'cy':res/2-.5,'pixel_centers':'integer array indices'},range_kind='radial ray distance, not optical-axis Z depth',directions=dirs.tolist(),range_m=dist.tolist(),rgb=rgb.tolist(),points_world=pts[ok].tolist(),colors=rgb[ok].tolist(),time_s=float(data.time))

def plane(model,data,res=64):
 cam=camera(model,data,res=res);pts=np.array(cam['points_world']);rgb=np.array(cam['colors']);sel=(rgb[:,1]>rgb[:,0]*1.5)&(rgb[:,2]>rgb[:,0]*1.5)&(rgb[:,0]>.03)&(rgb[:,1]>.2);pts=pts[sel]
 count=len(pts)
 if count<12:return {'valid':False,'point_count':count,'camera_name':NAME}
 for k in range(3):
  c=pts.mean(0);_,_,vt=np.linalg.svd(pts-c,full_matrices=False);n=vt[-1];err=np.abs((pts-c)@n);pts=pts[err<max(.001,np.quantile(err,.8))]
 if np.linalg.norm(n[:2])<.1:return {'valid':False,'point_count':count,'reason':'not a vertical plane'}
 n[2]=0;n/=np.linalg.norm(n)
 if n[0]>0:n=-n
 return {'valid':True,'normal':n.tolist(),'offset':float(n@c),'centroid':c.tolist(),'point_count':len(pts),'residual_m':float(np.std(pts@n)),'camera_name':NAME}
