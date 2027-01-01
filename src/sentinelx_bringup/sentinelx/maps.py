# SPDX-License-Identifier: Apache-2.0
"""Occupancy geometry, exploration and immutable revision storage."""
import json,math,re,tempfile,time
from pathlib import Path
import cv2,numpy as np,yaml
from .control import LIDAR,transform,inverse,permitted,keepouts,wrap
from .common import xy,F,DATA,SHARE,surveyed

def valid_id(name):
    if not isinstance(name,str) or not re.fullmatch('[a-zA-Z0-9][a-zA-Z0-9_-]{0,47}',name):raise ValueError('Invalid revision')
    return name
def revision(name):
    rel=valid_id(name)
    d=DATA/'maps'/rel
    if not d.exists():d=SHARE/'resources/maps'/rel
    meta=json.loads((d/'revision.json').read_text())
    if surveyed(meta['facility'])!=surveyed() or meta['revision']!=name or meta['anchor']!=[0,0,0]:raise ValueError('Map registration mismatch')
    desc=validate(d)
    if desc['origin']!=meta['origin'] or desc['resolution']!=meta['resolution']:raise ValueError('Map metadata changed')
    return d/'map.yaml'
def validate(d):
    info=yaml.safe_load((d/'map.yaml').read_text())
    if info['image']!='map.pgm' or not .01<=info['resolution']<=.2 or len(info['origin'])!=3 or not all(map(math.isfinite,info['origin'])):raise ValueError('Invalid map geometry')
    image=cv2.imread(str(d/'map.pgm'),0)
    if image is None or image.size>4000000 or not (image<60).any() or not (image>245).any():raise ValueError('Map needs occupied and free space')
    for ext in ('posegraph','data'):
        if not (d/f'map.{ext}').stat().st_size:raise ValueError('Empty SLAM graph')
    return info

def save(name):
    from slam_toolbox.srv import SerializePoseGraph
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    import subprocess
    valid_id(name)
    parent=DATA/'maps'
    parent.mkdir(parents=True,exist_ok=True)
    if (parent/name).exists() or (SHARE/'resources/maps'/name).exists():raise ValueError('Choose a new revision')
    d=Path(tempfile.mkdtemp(dir=parent,prefix='.pending-'))
    subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(d/'map'),'--ros-args','-p','save_map_timeout:=6.0'],timeout=15,check=True)
    node=rclpy.create_node('serialize_revision')
    try:
        client=node.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map')
        if not client.wait_for_service(timeout_sec=4):raise RuntimeError('SLAM graph service unavailable')
        future=client.call_async(SerializePoseGraph.Request(filename=str(d/'map')))
        # The mission executor already spins in this process, so the one-shot call needs its own.
        executor=SingleThreadedExecutor();executor.add_node(node)
        executor.spin_until_future_complete(future,timeout_sec=15);executor.shutdown()
        if not future.done() or future.result().result!=0:raise RuntimeError('Pose graph failed')
    finally:node.destroy_node()
    info=validate(d)
    (d/'revision.json').write_text(json.dumps(dict(revision=name,created=time.time(),frame='map',anchor=[0,0,0],facility=surveyed(),**info),indent=2))
    d.rename(parent/name)
    return str(parent/name)

class Grid:
    def __init__(self,msg):
        self.origin=xy(msg.info.origin)
        self.r=msg.info.resolution
        self.a=np.asarray(msg.data,np.int8).reshape(msg.info.height,msg.info.width)
        free=(self.a==0).astype('uint8')
        self.clearance=cv2.distanceTransform(np.pad(free,1),cv2.DIST_L2,5)[1:-1,1:-1]*self.r
        self.near=None
    def distance(self):
        """Distance to the nearest mapped obstacle per cell, with a far border for points off the map."""
        if self.near is None:self.near=np.pad(cv2.distanceTransform((self.a<65).astype('uint8'),cv2.DIST_L2,5)*self.r,1,constant_values=9)
        return self.near
    def fit(self,points,p):
        """Share of LiDAR returns, in the base frame, that lie within 0.15 m of a mapped obstacle if the robot stands at p."""
        return float((self.reach(points,p[2],np.array([p[:2]]))<.15).mean())
    def reach(self,points,h,spots):
        """Distance from each return to the nearest mapped obstacle, for many positions at one heading."""
        a,b,t=inverse(self.origin);c,s=math.cos(t),math.sin(t);h+=t
        x=(a+c*spots[:,0]-s*spots[:,1])[:,None]+math.cos(h)*points[:,0]-math.sin(h)*points[:,1]
        y=(b+s*spots[:,0]+c*spots[:,1])[:,None]+math.sin(h)*points[:,0]+math.cos(h)*points[:,1]
        d=self.distance()
        return d[np.clip((y/self.r+1).astype(int),0,d.shape[0]-1),np.clip((x/self.r+1).astype(int),0,d.shape[1]-1)]
    def through(self,points,p):
        """Share of returns that could only be seen through a mapped obstacle. A new object in the room does not raise it."""
        d=points-(LIDAR,0);r=np.hypot(*d.T)
        # Samples every 5 cm from the sensor to 0.25 m before the return.
        k=np.arange(.1,3.6,.05)[:,None];ray=((LIDAR,0)+d[None]*(k/r)[...,None]).reshape(-1,2)
        solid=(self.reach(ray,p[2],np.array([p[:2]]))[0]<self.r*.7).reshape(len(k),-1)&(k<r-.25)
        return float((solid.any(0)&(self.reach(points,p[2],np.array([p[:2]]))[0]>.2)).mean())
    def search(self,points,p,span,turn,step,angle,count=1):
        """The best distinct poses in a box of span (x, y) around p, each with a mark from 0 to 1."""
        axes=[p[k]+np.arange(-round(span[k]/step),round(span[k]/step)+1)*step for k in (0,1)]
        spots=np.stack(np.meshgrid(*axes),-1).reshape(-1,2)
        cells=[self.cell(q) for q in spots]
        spots=spots[[0<=u<self.a.shape[1] and 0<=v<self.a.shape[0] and self.clearance[v,u]>=.15 for u,v in cells]]
        if not len(spots):return []
        turns=p[2]+np.arange(-round(turn/angle),round(turn/angle)+1)*angle
        # Full marks on an obstacle, none from 0.3 m. This prefers the exact position among similar ones.
        marks=np.stack([np.clip(1-self.reach(points,h,spots)/.3,0,1).mean(axis=1) for h in turns]);found=[]
        while len(found)<count and marks.max()>0:
            q,i=np.unravel_index(marks.argmax(),marks.shape)
            found.append(((float(spots[i][0]),float(spots[i][1]),wrap(float(turns[q]))),float(marks[q,i])))
            near=np.hypot(*(spots-spots[i]).T)<.4;marks[np.ix_(abs(np.angle(np.exp(1j*(turns-turns[q]))))<.5,near)]=0
        return found
    def locate(self,points,p):
        """Where the robot really is when its LiDAR does not match the map at p. None if p is right or nothing is clear.

        It looks up to 1.6 m around, which covers a push or a slip. It does not search the whole map, because the two halves of
        a warehouse look alike to a LiDAR. A place counts only if no other place nearby fits almost as well.
        """
        now=self.fit(points,p);wrong=self.through(points,p)>=.1;places=[]
        for q,_ in self.search(points[::max(1,len(points)//60)],p,(1.6,1.6),.5,.1,.1,8):
            q=self.search(points,q,(.15,.15),.15,.05,.05)[0][0]
            places+=self.search(points,q,(.04,.04),.04,.02,.02)
        if not places:return None
        places.sort(key=lambda x:-x[1]);best,mark=places[0]
        other=max((m for q,m in places if math.dist(q[:2],best[:2])>.3 or abs(wrap(q[2]-best[2]))>.3),default=0)
        fit=self.fit(points,best)
        return best if mark-other>=.08 and fit>=now+.2 and fit>=(.6 if wrong else .85) and self.through(points,best)<=.03 else None
    def cell(self,p):
        x,y,_=transform(inverse(self.origin),(*p[:2],0))
        return math.floor(x/self.r),math.floor(y/self.r)
    def point(self,x,y):
        return transform(self.origin,((x+.5)*self.r,(y+.5)*self.r,0))[:2]
    def valid(self,p,r=.31):
        if len(p)!=3 or not all(math.isfinite(x) for x in p) or not permitted(p,F,max(r,.36)):return False
        x,y=self.cell(p)
        return 0<=x<self.a.shape[1] and 0<=y<self.a.shape[0] and self.clearance[y,x]>=r
    def field(self):
        """Keepout costs for Nav2, 0 to 100, in map cells.

        Only the zone itself is solid. If its margin were solid too, paths would run along the edge of the margin
        and the controller, which checks the whole body, would refuse to move there.
        """
        y,x=np.indices(self.a.shape)
        a,b,h=self.origin
        u=a+self.r*((x+.5)*math.cos(h)-(y+.5)*math.sin(h))
        v=b+self.r*((x+.5)*math.sin(h)+(y+.5)*math.cos(h))
        near=np.full(self.a.shape,np.inf)
        for left,low,right,high in keepouts(F):
            near=np.minimum(near,np.hypot(np.maximum(0,np.maximum(left-u,u-right)),np.maximum(0,np.maximum(low-v,v-high))))
        return np.where(near<=.02,100,np.where(near<=.36,99,np.clip(90*(.75-near)/.39,0,90))).astype('int8')
    def mask(self):
        """Cells where the robot centre may not go."""
        return self.field()>=99
    def reachable(self,p,goals):
        """The goals, as name to pose, that are free on this map and joined to p by floor wide enough for the robot."""
        walk=((self.clearance>=.31)&~self.mask()).astype('uint8')
        x,y=self.cell(p);rows,cols=np.nonzero(walk)
        if not len(rows):return []
        # The robot can stand a little closer to something than it would plan to. Start from the nearest free cell then.
        near=np.hypot(cols-x,rows-y);i=near.argmin()
        if near[i]*self.r>.5:return []
        cv2.floodFill(walk,None,(int(cols[i]),int(rows[i])),2,flags=4)
        out=[]
        for name,g in goals.items():
            u,v=self.cell(g)
            if self.valid(g) and walk[v,u]==2:out.append(name)
        return out
    def frontier(self,p,blacklist):
        walk=((self.clearance>=.32)&~self.mask()).astype('uint8')
        x,y=self.cell(p)
        if not self.valid(p,.32) or not walk[y,x]:return None
        cv2.floodFill(walk,None,(x,y),2,flags=4)
        unknown=(self.a<0).astype('uint8')
        rim=cv2.dilate(unknown,np.ones((3,3),np.uint8))&(self.a==0)
        gain=cv2.boxFilter(rim.astype('float32'),-1,(23,23),normalize=False)
        candidates=np.argwhere((walk==2)&(gain>=6))
        best=None
        for row,col in candidates[::4]:
            u,v=self.point(col,row)
            dist=math.dist((u,v),p[:2])
            if dist<.55 or not permitted((u,v),F) or any(math.dist((u,v),q[:2])<.65 for q in blacklist):continue
            item=(dist-.035*min(gain[row,col],40),(u,v,math.atan2(v-p[1],u-p[0])))
            if best is None or item<best:best=item
        return best[1] if best else None
