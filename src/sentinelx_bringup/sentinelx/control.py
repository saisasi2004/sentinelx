# SPDX-License-Identifier: Apache-2.0
"""ROS-independent motion constraints, route search and control."""
import math, heapq
from collections import defaultdict
import numpy as np
def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def clip(x,limit):return max(-limit,min(x,limit))
def transform(t,p):
    x,y,h=t
    a,b,r=p
    return (x+a*math.cos(h)-b*math.sin(h),y+a*math.sin(h)+b*math.cos(h),wrap(h+r))
def inverse(t):
    x,y,h=t
    return transform((0,0,-h),(-x,-y,0))
def inside(p,rect,margin=0):
    a,b,c,d=rect
    return a-margin<=p[0]<=c+margin and b-margin<=p[1]<=d+margin

def keepouts(f):
    """The surveyed restricted zone plus any an operator drew on the loaded map."""
    return [f['zones']['Restricted'],*f.get('keepouts',{}).values()]
def intrusion(p,f,margin=.32):
    """Depth in metres past the boundary or into a keepout, 0 when permitted."""
    a,b,c,d=f['bounds']
    depth=max(a+margin-p[0],p[0]-c+margin,b+margin-p[1],p[1]-d+margin,0.)
    for a,b,c,d in keepouts(f):
        depth=max(depth,min(p[0]-a+margin,c+margin-p[0],p[1]-b+margin,d+margin-p[1]))
    return depth
def permitted(p,f,margin=.32):return intrusion(p,f,margin)<=0

def facing(f,rid):
    """Heading in which a rack shows its marker. A rack listed without one faces the line y = 0."""
    x,y,*h=f['racks'][rid]
    return wrap(math.radians(h[0])) if h else -math.copysign(math.pi/2,y)
def footprint(f,rid):
    """Floor rectangle of a rack. rack_size is its width along the marked side, then its depth."""
    x,y=f['racks'][rid][:2];u,v=f['rack_size']
    if abs(math.cos(facing(f,rid)))>.7:u,v=v,u
    return x-u/2,y-v/2,x+u/2,y+v/2
def solids(f):
    """Floor rectangles that are never free: racks and inner walls."""
    return [*(footprint(f,k) for k in f['racks']),*f.get('walls',{}).values()]

def sectors(scan):
    # Index 0 is forward, then every 45 degrees counterclockwise.
    r=np.array(scan.ranges,dtype=float)
    if len(r)<32 or not 0<scan.range_min<scan.range_max or not math.isfinite(scan.angle_min+scan.angle_increment) or abs(scan.angle_increment)*len(r)<6.1:return None
    i=np.floor((scan.angle_min+np.arange(len(r))*scan.angle_increment)*4/math.pi+.5).astype(int)%8
    valid=(r>=scan.range_min)&(r<=scan.range_max)
    if valid.sum()<6 or np.isneginf(r).any() or (np.isfinite(r)&(r<scan.range_min)).any():return None
    # Harmonic GPU lidar uses +Inf for unobstructed rays beyond its max range.
    ok=valid|np.isposinf(r)
    if np.min(np.bincount(i[ok],minlength=8))<len(r)*.075:return None
    out=np.full(8,scan.range_max,dtype=float)
    np.minimum.at(out,i[valid],r[valid])
    return out.tolist()

# Body outline around base_footprint and the LiDAR mount, from waffle.sdf.
BODY=(-.21,-.16,.09,.16)
LIDAR=-.064
def cloud(scan):
    """Scan returns in the base frame, shape (n, 2)."""
    r=np.array(scan.ranges,dtype=float)
    ok=np.isfinite(r)&(r>=scan.range_min)&(r<=scan.range_max)
    a=scan.angle_min+np.arange(len(r))*scan.angle_increment
    return np.column_stack((LIDAR+r*np.cos(a),r*np.sin(a)))[ok]
# Camera position on the base and the tangent of its half field of view.
CAMERA=.076
FOV=.603
def sighted_range(points,error,width):
    """LiDAR range from the camera to the centre of a box seen at this image position, or -1.

    error is the normalized horizontal offset of the box centre, width its share of the image.
    """
    if not len(points):return -1.
    bearing,half=-math.atan(FOV*error),math.atan(FOV*width)
    x,y=points[:,0]-CAMERA,points[:,1]
    near=np.abs(np.arctan2(y,x)-bearing)<max(.02,.7*half)
    if near.sum()<2:return -1.
    face=float(np.hypot(x,y)[near].min())
    # Props are about as deep as they are wide.
    return face*(1+math.tan(half))
def ahead(points,direction,half=.21):
    """LiDAR distance to the nearest return in the strip the body sweeps driving straight."""
    x=(points[:,0]-LIDAR)*direction
    hit=x[(x>0)&(np.abs(points[:,1])<half)]
    return float(hit.min()) if len(hit) else math.inf
def lean(points,near=.40,reach=.5,ahead=.75):
    """Heading offset in radians that steers the PID baseline to the middle of a narrow gap, positive to the left.

    Wheel odometry drifts, so a route through a gap between racks can end up beside its centre line.
    """
    if not len(points):return 0.
    x,y=points[:,0],points[:,1];window=(x>-.1)&(x<ahead)&(np.abs(y)<reach)
    left,right=y[window&(y>0)],-y[window&(y<0)]
    left=float(left.min()) if len(left) else reach
    right=float(right.min()) if len(right) else reach
    # Something straight ahead is the arbiter's business, not a gap.
    if min(left,right)>near or max(left,right)<.24:return 0.
    return clip(1.6*(left-right),.35)
def sweeps(points,v,w,pad=.04):
    """True when the padded body touches a return while following this command for 1.2 s."""
    a,b,c,d=BODY
    def within(t):
        x,y,h=arc(v,w,t)
        u,n=points[:,0]-x,points[:,1]-y
        u,n=u*math.cos(h)+n*math.sin(h),n*math.cos(h)-u*math.sin(h)
        return (u>a-pad)&(u<c+pad)&(n>b-pad)&(n<d+pad)
    now=within(0)
    # Returns already inside the padding may be driven away from, never toward.
    return any((within(t)&~now).any() for t in (.2,.4,.6,.9,1.2)) or bool((within(.9)&now).any())
def arc(v,w,t):
    if abs(w)<1e-6:return v*t,0.,0.
    return v/w*math.sin(w*t),v/w*(1-math.cos(w*t)),w*t

class Gate:
    def __init__(self,stop=.40):
        self.stop=max(.40,stop)
        self.release=.5
        self.speed=.20
        self.estop=False
        self.until=0
        self.blocked=False
    def filter(self,now,healthy,source,age,cmd,points,p,f,asked=None):
        def halt(reason,state='STOP'):return (0.,0.,state,reason)
        if self.estop:return halt('Emergency stop latched','E_STOP')
        if not healthy or points is None or p is None:return halt('Check scan, odometry, clock and localization','SENSOR_FAULT')
        if not source:return halt('No active controller','CLEAR')
        if age>.32 or age<0 or not all(map(math.isfinite,cmd)):return halt('Command expired')
        # One ratio for both axes keeps the commanded curvature.
        ratio=min(1.,self.speed/max(abs(cmd[0]),1e-6),1./max(abs(cmd[1]),1e-6))
        v,w=cmd[0]*ratio,cmd[1]*ratio
        here=intrusion(p,f,.34)
        # From inside a margin only turning in place or moving out is allowed.
        if any(intrusion(transform(p,(v*t,0,w*t)),f,.34)>max(0.,here-abs(v)*t*.2) for t in (.4,.9,1.4)):
            return halt('Keepout or boundary')
        def turn():
            # Stopping the turn as well would leave the robot facing a corner it only has to turn away from.
            # The turn that was asked for decides, because the ramp makes every first step small.
            want=clip(cmd[1] if asked is None else asked,1.)
            if w and abs(want)>=.08 and not sweeps(points,0.,want):return (0.,w,'CAUTION','Turning only')
        near=ahead(points,1 if v>=0 else -1)
        limit=self.stop+abs(v)*.16+v*v/1.6
        if abs(v)<.001:
            if w and sweeps(points,0.,w):return halt('Turn clearance')
            return (0.,w,'CLEAR','Rotation clear' if w else 'Stationary')
        if near<limit or (self.blocked and near<max(self.release,limit+.05)):
            self.blocked=True
            self.until=now+.35
            return turn() or halt('Obstacle')
        if sweeps(points,v,w):return turn() or halt('Turn clearance')
        if now<self.until:return turn() or halt('Clearance dwell')
        self.blocked=False
        scale=min(1.,max(.2,(near-limit)/.36))
        return v*scale,w*scale,'CAUTION' if scale<1 else 'CLEAR','Reduced speed' if scale<1 else 'Path clear'

class Ramp:
    """Limits how fast a commanded turn builds up and ends, for every motion source.

    Sudden changes make the robot slide while its wheels do something else, which wheel odometry cannot see.
    The gate's own stops (E-stop, obstacle, keepout, lost input) do not pass through here and stay immediate.
    """
    def __init__(self,up=1.2,down=1.5):self.up,self.down=up,down;self.w=0.
    def step(self,w,dt):
        if not math.isfinite(w):return w
        dt=max(0.,min(dt,.2))
        if w*self.w<0:w=0.  # come to rest before turning the other way
        if abs(w)>abs(self.w):return self.w+clip(w-self.w,self.up*dt)
        return self.w+clip(w-self.w,self.down*dt)

class PID:
    def __init__(self,kp,ki,kd,limit):
        self.kp,self.ki,self.kd,self.limit=kp,ki,kd,limit
        self.reset()
    def reset(self):self.integral=self.derivative=0.;self.last=None
    def step(self,e,dt):
        if not 0<dt<=.5 or not math.isfinite(e):self.reset();return 0.
        rate=0. if self.last is None else (e-self.last)/dt
        self.last=e
        self.derivative+=dt/(.09+dt)*(rate-self.derivative)
        u=self.kp*e+self.ki*self.integral+self.kd*self.derivative
        if abs(u)<self.limit or u*e<0:self.integral=clip(self.integral+dt*e,1.)
        return clip(u,self.limit)

class Pilot:
    def __init__(self,kp=1.8,linear=.8,position=.10,heading=.11,speed=.20):
        self.linear=PID(linear,.025,.05,speed)
        self.angular=PID(kp,.015,.07,.65)
        self.position,self.heading=position,heading
        self.reset()
    def reset(self):
        self.linear.reset();self.angular.reset()
        self.v=self.w=self.dwell=0.
    def step(self,p,g,dt,final=True,lean=0.):
        if not 0<dt<=.5:self.reset();return 0.,0.,False
        dx,dy=g[0]-p[0],g[1]-p[1]
        d=math.hypot(dx,dy)
        arrived=d<self.position
        e=wrap((g[2] if final else p[2])-p[2]) if arrived else wrap(math.atan2(dy,dx)-p[2]+lean)
        if arrived and abs(e)<self.heading:
            self.dwell+=dt
            self.v=self.w=0.
            return 0.,0.,self.dwell>=.35
        self.dwell=0.
        v=self.linear.step(d,dt)*max(0.,1-abs(e)/.55) if not arrived else 0.
        self.v+=clip(v-self.v,.45*dt)
        # Gentle enough that the arbiter's turn ramp never has to change it.
        self.w+=clip(self.angular.step(e,dt)-self.w,1.*dt)
        return self.v,self.w,False

class Graph:
    def __init__(self,f):
        self.f=f
        self.nodes={}
        self.adj=defaultdict(dict)
        self.solid=solids(f)
        if 'lanes' in f:
            # A surveyed layout of its own. Each lane links the places it lists, one after the other.
            for k,(x,y,*h) in {**f['nodes'],**f['checkpoints']}.items():self.nodes[k]=(x,y,wrap(math.radians(h[0])) if h else 0.)
            for lane in f['lanes']:
                for a,b in zip(lane,lane[1:]):self.edge(a,b)
            return
        for row,y in f['aisles'].items():
            for x in f['crossings']:self.nodes[row+str(x)]=(f["outer_x"][1] if x==8 else f["outer_x"][0] if x==0 and row!="C" else x,y,math.pi if row=='C' and not x else 0.)
        self.nodes['W']=(f['outer_x'][0],0.,-math.pi/2)
        self.edge('W','C0')
        for rid,(x,y) in f['racks'].items():self.nodes[rid]=(x,0,math.copysign(math.pi/2,y))
        for row,y in f['aisles'].items():
            keys=sorted([k for k in self.nodes if k.startswith(row) or (row=='C' and k in f['route'])],key=lambda k:self.nodes[k][0])
            for a,b in zip(keys,keys[1:]):self.edge(a,b)
        for x in f['crossings']:
            for r in 'NS':self.edge('W' if x==0 else 'C'+str(x),r+str(x))
    def edge(self,a,b):
        d=math.dist(self.nodes[a][:2],self.nodes[b][:2])
        self.adj[a][b]=self.adj[b][a]=d
    def clear(self,a,b):
        for t in np.linspace(0,1,1+max(2,int(math.dist(a[:2],b[:2])/.04))):
            p=[a[i]+t*(b[i]-a[i]) for i in range(2)]
            if not permitted(p,self.f) or any(inside(p,r,.32) for r in self.solid):return False
        return True
    def passes(self,a,b,obstacles,room=.42):
        """False when driving from a to b leads up to one of the obstacles. Moving away from one is allowed."""
        a,b=np.array(a[:2],float),np.array(b[:2],float)
        line=a+np.linspace(0,1,2+int(np.hypot(*(b-a))/.04))[:,None]*(b-a)
        for o in obstacles:
            d=np.hypot(*(line-np.array(o)).T)
            if d.min()<room and d.min()<d[0]-.03:return False
        return True
    def route(self,p,target,obstacles=()):
        starts=sorted((math.dist(p[:2],v[:2]),k) for k,v in self.nodes.items())
        first=next((k for d,k in starts if d<2 and self.clear(p,self.nodes[k]) and self.passes(p,self.nodes[k],obstacles)),None)
        if first is None:return []
        q=[(0,first,[])]
        seen=set()
        while q:
            cost,a,path=heapq.heappop(q)
            if a in seen:continue
            seen.add(a)
            if a==target:return path+[a]
            for b,d in self.adj[a].items():
                if self.clear(self.nodes[a],self.nodes[b]) and self.passes(self.nodes[a],self.nodes[b],obstacles):heapq.heappush(q,(cost+d,b,path+[a]))
        return []

def audit(f):
    """What is wrong with a warehouse file, as short texts. An empty list means that it can be loaded."""
    missing=[k for k in ('id','bounds','spawn','dock','zones','racks','rack_size','route','markers','manifest','scenarios') if k not in f]
    if missing:return ['missing '+', '.join(missing)]
    if 'Restricted' not in f['zones']:return ['zones needs Restricted']
    try:g=Graph(f)
    except KeyError as exc:return [f'unknown place or missing key {exc}']
    # Only these have a marker picture, and the camera code knows no other rack markers.
    bad=[f'rack {k} is not one of R01 to R08' for k in f['racks'] if k not in [f'R{i:02d}' for i in range(1,9)]]
    free=lambda p:g.clear(p,p)
    if list(f['spawn'])!=[0,0,0] or not free(f['spawn']):bad.append('spawn must be [0, 0, 0] with free floor around it')
    if 'C0' not in g.nodes:bad.append('the dock needs the place C0 in front of it')
    for k in f['route']:
        if k not in g.nodes:bad.append(f'{k} has no checkpoint')
        elif not free(g.nodes[k]):bad.append(f'checkpoint {k} is too close to something')
    bad+=[f'lane {a} to {b} is blocked' for a in list(g.adj) for b in g.adj[a] if a<b and not g.clear(g.nodes[a],g.nodes[b])]
    bad+=[f'scenario {k} is outside the free floor' for k,p in f['scenarios'].items() if not permitted(p,f)]
    return bad
