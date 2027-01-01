# SPDX-License-Identifier: Apache-2.0
"""Build a warehouse world and its reference geometry from one survey."""
import math
import random
import re
import xml.etree.ElementTree as ET
from .control import facing

def tag(parent, element, value=None, **attr):
    node = ET.SubElement(parent, element, **attr)
    if value is not None:
        node.text = str(value)
    return node

def numbers(values):
    return ' '.join(str(x) for x in values)

def model(parent, name, x, y, fixed=True):
    m = tag(parent,'model',name=name)
    tag(m,'static',str(fixed).lower())
    tag(m,'pose',f'{x} {y} 0 0 0 0')
    return tag(m,'link',name='body')

def box(link, name, center, size, color, solid=True):
    for kind in (['collision','visual'] if solid else ['visual']):
        item=tag(link,kind,name=name)
        tag(item,'pose',numbers(center)+' 0 0 0')
        tag(tag(tag(item,'geometry'),'box'),'size',numbers(size))
        if kind=='visual':
            material=tag(item,'material')
            for key in ('ambient','diffuse'): tag(material,key,color+' 1')

def marker(link, ident, x, y, yaw, assets):
    v=tag(link,'visual',name='tag'+str(ident))
    tag(v,'pose',f'{x} {y} 0.18 1.570796 0 {yaw+math.pi/2}')
    plane=tag(tag(v,'geometry'),'plane')
    tag(plane,'normal','0 0 1')
    tag(plane,'size','0.3 0.3')
    mat=tag(v,'material')
    tag(mat,'ambient','1 1 1 1')
    tag(mat,'diffuse','1 1 1 1')
    metal=tag(tag(mat,'pbr'),'metal')
    tag(metal,'metalness',0)
    tag(metal,'albedo_map',str(assets/f'{ident}.png'))

def scenario(f,kind,seed,assets):
    root=ET.Element('sdf',version='1.9')
    x,y=f['scenarios'][kind]
    x+=random.Random(seed).uniform(-.08,.08)
    l=model(root,'sx_'+kind,x,y,kind not in ('cart','yellow'))
    # 'pair' puts the yellow and the red crate in one model.
    color={'red':'0.95 0.015 0.02','yellow':'1 0.78 0.01','pair':'1 0.78 0.01'}.get(kind,'0.24 0.35 0.5')
    box(l,'crate',(0,0,.18),(.32,1.72 if kind=='blocked' else .32,.36),color)
    if kind=='pair':
        (a,b),(c,d)=f['scenarios']['yellow'],f['scenarios']['red']
        box(l,'second',(c-a,d-b,.18),(.32,.32,.36),'0.95 0.015 0.02')
    if kind=='tagged': marker(l,30,-.162,0,math.pi,assets)
    if kind=='cart':
        plugin=tag(root[0],'plugin',filename='gz-sim-velocity-control-system',name='gz::sim::systems::VelocityControl')
        tag(plugin,'topic','/cart')
    return ET.tostring(root,encoding='unicode')

def generate(f,assets,spawn):
    root=ET.Element('sdf',version='1.9')
    w=tag(root,'world',name='sentinel')
    phys=tag(w,'physics',type='ignored',name='physics')
    tag(phys,'max_step_size',.002)
    tag(phys,'real_time_factor',1)
    for key,lib in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster'),('Sensors','sensors'),('Imu','imu'),('Contact','contact')]:
        p=tag(w,'plugin',filename=f'gz-sim-{lib}-system',name='gz::sim::systems::'+key)
        if key=='Sensors': tag(p,'render_engine','ogre2')
    scene=tag(w,'scene')
    tag(scene,'ambient','0.77 0.77 0.77 1')
    tag(scene,'shadows','false')
    sun=tag(w,'light',name='skylight',type='directional')
    tag(sun,'direction','0.2 0.4 -1')
    tag(sun,'diffuse','0.56 0.56 0.56 1')
    g=model(w,'facility',0,0)
    a,b,c,d=f['bounds']
    steel='.18 .33 .46'
    wall='.68 .73 .78'
    box(g,'floor',((a+c)/2,(b+d)/2,-.06),(c-a,d-b,.12),'.45 .49 .51')
    for i,x in enumerate((a,c)):box(g,'end'+str(i),(x,(b+d)/2,1.6),(.1,d-b,3.2),wall)
    for i,y in enumerate((b,d)):box(g,'wall'+str(i),((a+c)/2,y,1.6),(c-a,.1,3.2),wall)
    # Lower than the outer walls, so the camera above still shows the robot behind them.
    for name,(x,y,u,v) in f.get('walls',{}).items():box(g,'inner_'+name,((x+u)/2,(y+v)/2,.6),(u-x,v-y,1.2),wall)
    for name,(x,y,u,v) in f['zones'].items():
        box(g,name,((x+u)/2,(y+v)/2,.001),(u-x,v-y,.002),'.45 .22 .38' if name=='Restricted' else '.22 .48 .58',False)
    width,depth=f['rack_size']
    for rid,(x,y,*_) in f['racks'].items():
        l=model(w,rid,x,y)
        h=facing(f,rid)
        # The parts are laid out for a rack that faces north or south. One that faces east or west swaps both axes.
        turn=(lambda u,v,z:(v,u,z)) if abs(math.cos(h))>.7 else (lambda u,v,z:(u,v,z))
        box(l,'plinth',(0,0,.09),turn(width,depth,.18),steel)
        for side in [-1,1]:
            for end in [-1,1]: box(l,f'post{side}_{end}',turn(side*(width/2-.04),end*(depth/2-.04),1.1),(.08,.08,2.2),steel)
        for j in range(3):
            box(l,f'beam{j}',(0,0,.21+.75*j),turn(width,depth,.09),'.64 .36 .19')
            for k in [-1,1]: box(l,f'pallet{j}_{k}',turn(.29*k,0,.48+.75*j),turn(.54,.83,.44),'.55 .42 .32')
        marker(l,int(rid[1:]),round((depth/2+.005)*math.cos(h),6),round((depth/2+.005)*math.sin(h),6),h,assets)
    x,y,h=f.get('sign',(8.6,4.28,-90))
    for name,x,y,yaw in [('dock',*f['dock']),('restricted',x,y,math.radians(h))]:
        l=model(w,name,x,y)
        box(l,'panel',(0,0,.21),(.13,.54,.42) if abs(math.cos(yaw))>.7 else (.54,.13,.42),steel)
        marker(l,f['markers'][name],.07*math.cos(yaw),.07*math.sin(yaw),yaw,assets)
    robot=ET.parse(assets/'waffle.sdf').getroot()[0]
    x,y,h=spawn
    robot.find('pose').text=f'{x} {y} 0.012 0 0 {h}'
    # The bumper on the base misses the tires, which are the widest part.
    for side in ('left','right'):
        link=robot.find(f"link[@name='wheel_{side}_link']")
        s=tag(link,'sensor',name='bumper_'+side,type='contact')
        tag(s,'always_on','true');tag(s,'update_rate',10)
        tag(tag(s,'contact'),'collision',link.find('collision').get('name'))
    w.append(robot)
    ET.indent(root)
    return ET.tostring(root,encoding='unicode')

def overview(f,text):
    """The Gazebo window layout with its camera above the middle of this warehouse."""
    a,b,c,d=f['bounds']
    k=max((c-a)/11.2,(d-b)/9)  # 1 for West 01, which the layout file is written for
    spot=f'<camera_pose>{(a+c)/2:.2f} {(b+d)/2-5.5*k:.2f} {11*k:.2f} 0 1.13 1.57</camera_pose>'
    return re.sub('<camera_pose>.*?</camera_pose>',spot,text)
