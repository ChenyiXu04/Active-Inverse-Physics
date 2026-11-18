from perception import cloud,green_mask,BASE
import numpy as np,json
rows=[]
for path in sorted((BASE/'observations').glob('cam_*.npz')):
 if any(k in path.name for k in ['initial','setup_object']):continue
 p,r,a=cloud(path);mask=green_mask(r)&(p[:,:,1]>-.045)&(p[:,:,1]<.145)&(p[:,:,2]>.77)&(p[:,:,2]<.87)
 pts=p[mask]
 if len(pts)<100:continue
 x=np.quantile(pts[:,0],.1);front=pts[np.abs(pts[:,0]-x)<.002]
 c=front.mean(0);_,s,vt=np.linalg.svd(front-c,full_matrices=False);n=vt[-1];n*=np.sign(n[0]);
 rows.append({'file':path.name,'time_s':float(a['time_s']),'front_x_m':float(np.median(front[:,0])),'normal':n.tolist(),'rms_plane_m':float(np.std(front@n)),'count':len(front),'visible_front_bounds':np.quantile(front,[.01,.99],axis=0).tolist()})
(BASE/'analysis/camera_measurements.json').write_text(json.dumps(rows,indent=2))
print(json.dumps(rows,indent=2))
