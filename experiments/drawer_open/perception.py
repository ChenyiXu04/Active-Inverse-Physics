"""Learner: camera files only. Never imports simulator or original assets."""
from pathlib import Path
import numpy as np
from PIL import Image
from config import BASE

def cloud(path):
 a=np.load(path);rgb=np.array(Image.open(Path(path).with_suffix('.png')))/255.;z=a['depth'];fx,fy,cx,cy=a['intrinsics'];v,u=np.indices(z.shape)
 local=np.stack([(u-cx)*z/fx,-(v-cy)*z/fy,-z],-1)
 pts=local@a['camera_rotation'].T+a['camera_origin']
 return pts,rgb,a

def green_mask(rgb):return (rgb[:,:,1]>rgb[:,:,0]*1.15)&(rgb[:,:,1]>rgb[:,:,2]*1.15)&(rgb[:,:,1]>.15)
if __name__=='__main__':
 import sys,json
 pts,rgb,a=cloud(sys.argv[1]);mask=green_mask(rgb)
 green=pts[mask];print('Visible green bounds',np.quantile(green,[.01,.5,.99],axis=0).tolist())
 # Image-selected handle ROI, excluding the green panel and distant background by depth continuity.
 v,u=np.indices(mask.shape);roi=(u>845)&(u<980)&(v>770)&(v<838)&(rgb.max(2)-rgb.min(2)<.1)&(rgb.mean(2)>.45)
 handle=pts[roi];good=np.linalg.norm(handle-np.median(green,axis=0),axis=1)<.3;handle=handle[good]
 print('Visible handle bounds',np.quantile(handle,[.01,.5,.99],axis=0).tolist())
 np.savez_compressed(BASE/'analysis/initial_visible_cloud.npz',green=green,handle=handle)
 print('Camera origin',a['camera_origin'].tolist())
