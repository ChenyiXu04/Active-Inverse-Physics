"""Ideal virtual taxel pads on the two robot fingers; no object parameters/state exported.
Contact forces are rendered into a robot-local finite-resolution sensing surface.
"""
import numpy as np
import mujoco

class FingerTactile:
    SHAPE=(8,4)  # local Y then Z; grid spans the robot geom's inward-facing surface
    def __init__(self,model):
        self.model=model
        self.pads={side:model.geom('left_finger_'+side+'_geom').id for side in ('a','b')}

    def read(self,data):
        result={}
        for side,gid in self.pads.items():
            size=self.model.geom_size[gid];rotation=data.geom_xmat[gid].reshape(3,3)
            inward=np.array([-1. if side=='a' else 1.,0.,0.])
            grid=np.zeros(self.SHAPE);shear=np.zeros(2)
            for index,con in enumerate(data.contact):
                if gid not in (con.geom1,con.geom2) or con.efc_address<0:continue
                other=int(con.geom2 if con.geom1==gid else con.geom1)
                other_name=self.model.geom(other).name or ''
                if other_name.startswith(('left_', 'right_', 'robot_geom_')):continue
                local=rotation.T@(con.pos-data.geom_xpos[gid])
                # Sense only the inward pad, not the back or sides of the finger.
                if abs(local[0]-inward[0]*size[0])>.002:continue
                if abs(local[1])>size[1]+.001 or abs(local[2])>size[2]+.001:continue
                ft=np.zeros(6);mujoco.mj_contactForce(self.model,data,index,ft)
                force_world=con.frame.reshape(3,3).T@ft[:3]
                if con.geom1==gid:force_world=-force_world
                force_local=rotation.T@force_world
                normal=max(0.,-float(force_local@inward))
                if normal<=0:continue
                shear+=force_local[1:]
                # Bilinear deposition onto cell centers. Boundaries clip to edge taxels.
                uv=(local[1:]/(2*size[1:])+.5)*np.array(self.SHAPE)-.5
                uv=np.clip(uv,0,np.array(self.SHAPE)-1);lo=np.floor(uv).astype(int);hi=np.minimum(lo+1,np.array(self.SHAPE)-1);f=uv-lo
                for yi,wy in ((lo[0],1-f[0]),(hi[0],f[0])):
                    for zi,wz in ((lo[1],1-f[1]),(hi[1],f[1])):grid[yi,zi]+=normal*wy*wz
            saturated=bool(np.any(grid>20.));grid=np.round(np.clip(grid,0,20),3);total=float(grid.sum())
            yc=(np.arange(self.SHAPE[0])+.5)*2*size[1]/self.SHAPE[0]-size[1]
            zc=(np.arange(self.SHAPE[1])+.5)*2*size[2]/self.SHAPE[1]-size[2]
            touching=total>=.05
            cop=[float((grid*yc[:,None]).sum()/total),float((grid*zc[None,:]).sum()/total)] if touching else None
            result[side]={'contact':touching,'normal_force_N':round(total,3),'shear_force_yz_N':np.round(shear,3).tolist(),'center_of_pressure_yz_m':cop,'normal_taxels_N':grid.tolist(),'saturated':saturated}
        return result
