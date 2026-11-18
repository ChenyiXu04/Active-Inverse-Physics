"""Trusted environment loader. Asset contents never exported to the learner.
XML handling below is solely scene assembly, not parameter estimation.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import copy
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from config import BASE,ROBOT,ASSETS

def expand(path):
    root=ET.parse(path).getroot()
    def visit(node):
        for child in list(node):
            if child.tag=='include':
                sub=expand(path.parent/child.attrib['file']); idx=list(node).index(child);node.remove(child)
                for item in list(sub):node.insert(idx,item);idx+=1
            else:
                if child.tag in ('mesh','texture','hfield') and 'file' in child.attrib:
                    target=path.parent/child.attrib['file']
                    if target.exists():child.set('file',str(target.resolve()))
                visit(child)
    visit(root)
    return root

def build():
    (BASE/'service').mkdir(parents=True,exist_ok=True)
    root=expand(ROBOT/'robot.xml')
    # Robot self-geometry is unchanged. Camera is physically head mounted.
    root.find('compiler').set('meshdir',str(ROBOT/'robot_meshes'))
    root.find('visual/global').set('offwidth','1920');root.find('visual/global').set('offheight','1080')
    root.find('option').set('timestep','.002')
    # Disable collisions between robot-owned geometries; retain robot/object contact.
    for el in root.findall('.//geom'):
        if el.get('name','')!='floor':el.set('contype','0');el.set('conaffinity','1')
    # Fixed public placement, chosen before any observations.
    wrapper=ET.SubElement(root.find('worldbody'),'body',name='task_mount',pos='.70 .05 .75',quat='.7071067812 0 0 -.7071067812')
    obj=expand(ASSETS/'objects/assets/drawer.xml')
    dependency=expand(ASSETS/'objects/assets/drawer_dependencies.xml')
    for item in list(dependency):obj.append(item)
    names={el.get('name') for el in obj.iter() if el.get('name')}
    for el in obj.iter():
        for attr,value in list(el.attrib.items()):
            if attr!='file':el.set(attr,' '.join('target_'+v if v in names else v for v in value.split()))
    for child in list(obj):
        if child.tag=='worldbody':
            for item in list(child):wrapper.append(item)
        elif child.tag in ('body','geom','site'):wrapper.append(child)
        elif child.tag in ('asset','default','contact','equality','tendon','actuator','sensor'):
            dest=root.find(child.tag)
            if dest is None:root.append(child)
            else:
                for item in list(child):dest.append(item)
    # Resolve any remaining asset relative names without returning their contents.
    for el in root.iter():
        if el.tag in ('mesh','texture','hfield') and 'file' in el.attrib and not Path(el.attrib['file']).is_absolute():
            candidates=list(ASSETS.rglob(Path(el.attrib['file']).name))
            if len(candidates)==1:el.set('file',str(candidates[0]))
    # Persist scene only inside the service; prohibited as learner input.
    ET.ElementTree(root).write(BASE/'service/scene_private.xml')
    model=mujoco.MjModel.from_xml_path(str(BASE/'service/scene_private.xml'))
    data=mujoco.MjData(model)
    # Initialize only named robot joints; object remains at the asset's default.
    values={'astribot_torso_joint_1':.8,'astribot_torso_joint_2':-1.3,'astribot_torso_joint_3':.5,
            'astribot_arm_left_joint_1':0.,'astribot_arm_left_joint_2':.0,'astribot_arm_left_joint_3':0.,'astribot_arm_left_joint_4':1.2,
            'astribot_arm_right_joint_4':1.2}
    for name,val in values.items():data.qpos[model.joint(name).qposadr]=val
    mujoco.mj_forward(model,data)
    # Existing controller expects a home keyframe.
    key=ET.SubElement(root,'keyframe');ET.SubElement(key,'key',name='home',qpos=' '.join(map(str,data.qpos)))
    ET.ElementTree(root).write(BASE/'service/scene_private.xml')
    return BASE/'service/scene_private.xml'
if __name__=='__main__':
    build();print('Environment compiled. No object values exported.')
