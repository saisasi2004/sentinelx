# SPDX-License-Identifier: Apache-2.0
"""Mission orchestration. Only safety.py can apply a velocity."""
from concurrent.futures import ThreadPoolExecutor
import json, uuid
from collections import OrderedDict
from rclpy.action import ActionServer,CancelResponse,GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage,BatteryState,LaserScan
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as Trail
from visualization_msgs.msg import Marker,MarkerArray
from sentinelx_interfaces.msg import (DetectionArray,MissionState,SafetyStatus,Incident,
    NavigationStatus,MissionMetrics,BenchmarkMetrics)
from sentinelx_interfaces.srv import Command
from sentinelx_interfaces.action import Patrol
from .common import *
import numpy as np
from .location import Location
from .control import CAMERA,FOV,Graph,Pilot,PID,wrap,transform,inside,clip,cloud,ahead,lean,LIDAR,sighted_range
from .navigation import Navigator,Pipeline,Watch
from .scenarios import Fixtures
from .records import Ledger
from .inspection import Inspection
from .maps import save,valid_id
from .session import survey
from .settings import Site,load,store,write
from std_msgs.msg import String

REST={'IDLE','PAUSED','FAULT','MISSION_COMPLETE','LOCALIZING','MAPPING'}
MOVING={'PATROLLING','RETURNING_TO_BASE','NAVIGATING','EXPLORING','SURVEY'}
def check(ok,message):
    if not ok:raise ValueError(message)
def point(a):
    p=a.get('pose')
    check(isinstance(p,list) and len(p)==3 and all(type(v) in (float,int) and math.isfinite(v) and abs(v)<100 for v in p),'Invalid pose')
    return tuple(map(float,p))

class Mission(Component):
    def __init__(self):
        super().__init__('mission')
        self.mode=os.environ.get('SX_MODE','mapping')
        self.spawn=json.loads(os.getenv('SX_SPAWN','[0,0,0]'))
        self.rev=os.getenv('SX_REV','') or ('live-' if self.mode=='mapping' else 'odom-')+uuid.uuid4().hex[:8]
        self.state='INITIALIZING';self.source=self.reason=''
        self.distance=self.last=self.elapsed=self.travel=self.started=self.entered=0.
        self.battery=1.;self.safe=SafetyStatus();self.last_safe=-100.
        self.graph=Graph(F);self.route=F['route'].copy();self.settings=load();self.idx=0;self.loop=False
        self.done=set();self.pilot=self.new_pilot();self.servo=PID(1.4,.01,.06,.58)
        self.trail=Trail();self.trail.header.frame_id='map'
        self.images=OrderedDict();self.hits=[];self.seen=[];self.queue=[];self.spot=None;self.reach=0.;self.aim=0.;self.vision_time=-100.
        self.blocked=[];self.swing=(0.,0.);self.swings=0;self.path=[];self.run_id='';self.pending=None
        self.metrics={};self.reported=False;self.lost=self.sighted=0.;self.test=False;self.resume=False;self.banned=[];self.retries=0
        self.db=Ledger();self.pool=ThreadPoolExecutor(2);self.job=None;self.switching=False
        self.pipeline=Pipeline();self.site=Site(self.rev);self.nav=Navigator(self);self.localizer=Watch(self,'localization');self.loc=Location(self)
        self.fixtures=Fixtures();self.seed=int(os.getenv('SX_SEED','7'))
        self.scenario=os.getenv('SX_SCENARIO','clear')
        self.fixture_ready=self.scenario=='clear'
        self.channels={k:self.pub(Twist,'/sentinel/cmd_vel/'+k,1) for k in ['patrol','manual','dock','tracking','recovery']}
        self.outputs={k:self.pub(t,'/sentinel/'+k) for k,t in dict(state=MissionState,navigation=NavigationStatus,incidents=Incident,battery=BatteryState,metrics=MissionMetrics,benchmark=BenchmarkMetrics,trajectory=Trail,markers=MarkerArray).items()}
        self.shared=self.pub(String,'/sentinel/settings',LATCH);self.share()
        self.sub(SafetyStatus,'/sentinel/safety',self.safety)
        self.sub(CompressedImage,'/sentinel/raw',self.image,2)
        self.sub(DetectionArray,'/sentinel/detections',self.detections)
        self.scan=None;self.sub(LaserScan,'/scan',lambda m:setattr(self,'scan',m),SENSOR)
        self.sub(PoseStamped,'/goal_pose',self.pointed,1)
        self.create_service(Command,'/sentinel/command',self.command)
        self.action=None
        self.server=ActionServer(self,Patrol,'/sentinel/patrol',execute_callback=self.execute,goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
        # Where the robot stands when AMCL starts, if that is certain. AMCL has no position, and Nav2 no map frame, until it is told.
        self.locating=os.getenv('SX_LOCATE','true')=='true';self.known=None;self.again=0.
        self.pipeline.start(self.mode,self.rev)
        self.inspection=Inspection(self)
        if os.getenv('SX_EXPLORE')=='true':
            try:self.inspection.begin()
            except ValueError as exc:self.inspection.note=str(exc)
        self.every(.07,self.tick);self.every(.45,self.publish)
        self.every(.25,self.markers)
    def new_pilot(self):
        c=self.settings
        return Pilot(c['angular_kp'],c['linear_kp'],c['position_tolerance'],c['heading_tolerance'],c['speed_limit'])
    def share(self):
        """Publish settings and the site drawn on the loaded map. Safety and vision validate them again."""
        F['keepouts']={k:list(map(float,v)) for k,v in self.site.data['keepouts'].items()}
        self.shared.publish(String(data=json.dumps(dict(settings=self.settings,revision=self.rev,**self.site.data))))
    def stops(self):
        """Checkpoints valid in this mode. Operator waypoints are not on the surveyed PID graph."""
        return F['route'] if self.mode=='pid_baseline' else [*F['route'],*self.site.data['waypoints']]
    def place(self,key):
        if not isinstance(key,str):return key
        return self.graph.nodes[key] if key in self.graph.nodes else tuple(self.site.data['waypoints'][key])
    def accept(self,goal):
        return GoalResponse.ACCEPT if self.stopped() and self.action is None and self.mode!='mapping' and all(k in self.stops() for k in goal.checkpoints) else GoalResponse.REJECT
    async def execute(self,h):
        self.action=h
        self.promise=Future()
        try:
            self.dispatch('start',{'route':list(h.request.checkpoints) or self.route,'loop':h.request.loop})
            ok=await self.promise
        except ValueError as e:self.reason=str(e);ok=False
        if h.is_cancel_requested:h.canceled()
        elif ok:h.succeed()
        else:h.abort()
        self.action=None
        return Patrol.Result(completed=ok,reason=self.reason)
    def safety(self,m):
        if m.state!=self.safe.state and self.run_id:
            if m.state=='STOP' and m.reason=='Obstacle':self.inc('stops')
            if m.state=='E_STOP':self.inc('estops')
        self.safe=m;self.last_safe=wall()
    def image(self,m):
        self.images[stamp(m.header.stamp)]=bytes(m.data)
        while len(self.images)>14:self.images.popitem(last=False)
    def detections(self,m):
        t=stamp(m.header.stamp)
        if abs(t-self.sim())>.45:return
        self.vision_time=wall()
        self.hits=[d for d in m.detections if d.confirmed]
        self.frame_time=t
    def inc(self,k):self.metrics[k]=self.metrics.get(k,0)+1
    def stopped(self):
        return self.state in REST and not self.nav.busy and not self.job and self.loc.speed<.025 and not self.source
    def ready(self):
        return self.loc.p is not None and self.safe.state in ('CLEAR','CAUTION') and wall()-self.last_safe<.45 and self.fixture_ready
    def transition(self,state,why=''):
        self.state=state;self.reason=why;self.entered=self.sim()
        self.source=''
        self.pilot.reset();self.servo.reset()
        self.path=[];self.started=0.;self.obstacle=None
        self.get_logger().info(state+' '+why)
    def halt(self,state,why):
        self.nav.cancel()
        self.pending=None
        self.transition(state,why)
    def handoff(self,next_state,reason):
        self.nav.cancel()
        self.pending=next_state
        self.transition('RESUMING',reason)
    def command(self,req,res):
        try:
            a=json.loads(req.arguments or '{}')
            check(isinstance(a,dict) and len(req.arguments)<4096,'Invalid arguments')
            self.dispatch(req.command,a)
            self.inspection.takeover(req.command)
            res.accepted=True;res.detail=self.reason or self.state
        except (ValueError,TypeError,KeyError,OSError,OverflowError) as exc:res.detail=str(exc)
        return res
    def pointed(self,m):
        """A goal set in RViz. It passes the same checks as one from the Command Center."""
        try:
            check(m.header.frame_id=='map','Set the RViz fixed frame to map')
            self.dispatch('goal',dict(pose=list(xy(m.pose))));self.inspection.takeover('goal')
        except (ValueError,TypeError) as exc:
            self.get_logger().warning(f'RViz goal declined: {exc}')
            if self.state in REST:self.reason=f'RViz goal declined: {exc}'
    def dispatch(self,c,a):
        if c in ['pause','cancel']:
            self.halt('PAUSED','Stopped by operator')
            if c=='cancel':self.finish_run('canceled')
            return
        if c=='drive':
            check(self.state=='MANUAL' and self.safe.state not in ('SENSOR_FAULT','E_STOP'),'Manual mode unavailable')
            v,w=a.get('v'),a.get('w')
            check(type(v) in (int,float) and type(w) in (int,float) and abs(v)<=.16 and abs(w)<=.75,'Invalid speed')
            self.channels['manual'].publish(twist(v,w));return
        if c=='home' and self.state=='PATROLLING':
            self.resume=False;self.handoff('RETURNING_TO_BASE','Operator recall');return
        check(self.stopped(),'Pause, wait for cancellation and stop first')
        if c=='environment':
            survey(a.get('name'))  # refuses an unknown name or a faulty file while this stack still runs
            path=os.getenv('SX_SWITCH','')
            check(path,'Start SentinelX with sentinelx.launch.py to change the environment')
            self.finish_run('canceled')
            write(Path(path),dict(environment=a['name']))
            self.reason='Loading '+a['name']+', Gazebo starts again';return
        if c=='inspect':self.inspection.begin();self.transition('MAPPING','Exploring first, then checking');return
        if c=='initial':
            self.loc.set_initial(point(a));self.known=None;self.transition('LOCALIZING','Awaiting AMCL');return
        if c=='mode':
            mode=a.get('mode');rev=a.get('revision','')
            check(mode in ('mapping','nav2','pid_baseline'),'Unknown mode')
            if mode=='nav2':valid_id(rev)
            if mode in ['pid_baseline','mapping']:
                check(self.loc.base and math.hypot(*self.loc.base[:2])<.13 and abs(self.loc.base[2])<.12 and self.spawn==[0,0,0],'Restart at survey origin for this mode')
                rev=('odom-' if mode=='pid_baseline' else 'live-')+uuid.uuid4().hex[:8]
            self.finish_run('canceled')
            # It stands still during the change, and all maps of a warehouse share one frame.
            self.known=self.loc.p if self.locating and mode=='nav2' else None
            self.switching=True;self.newmode=(mode,rev)
            self.task('pipeline',self.pipeline.start,mode,rev);return
        if c=='save':
            check(self.mode=='mapping' and self.loc.grid is not None,'Live SLAM map required')
            rev=valid_id(a.get('revision'))
            check(not any((d/'maps'/rev).exists() for d in (DATA,SHARE/'resources')),'Choose a new revision name, this one exists')
            self.task('save',save,rev);return
        if c=='scenario':
            kind=a.get('kind');seed=a.get('seed',self.seed)
            check(type(seed)==int and 0<=seed<=2147483647 and kind in ['clear',*F['scenarios']],'Invalid scenario or seed')
            self.seed=seed;self.task('scenario',self.fixtures.set,kind,seed);return
        if c=='configure':
            self.settings=store(a);self.pilot=self.new_pilot();self.share()
            self.reason='Settings applied';return
        if c=='site':
            check(self.mode=='nav2' and self.loc.grid is not None and not self.run_id,'Load a saved map and finish the patrol first')
            self.site.commit(a,self.loc.grid,self.loc.p);self.share();self.loc.publish_mask()
            self.route=self.site.data['route'] or F['route'].copy()
            self.reason='Site saved for '+self.rev;return
        if c=='label':
            rev=valid_id(a.get('revision'));text=a.get('label')
            check(isinstance(text,str) and len(text)<=40 and text.isprintable(),'Label must be up to 40 printable characters')
            check(any((d/'maps'/rev).is_dir() for d in (DATA,SHARE/'resources')),'Unknown revision')
            file=DATA/'labels.json';labels=json.loads(file.read_text()) if file.exists() else {}
            write(file,{**labels,rev:text});self.reason='Label saved';return
        if c=='low_battery':self.battery=self.settings['battery_low']-.01;self.reason=f'Battery test set to {self.battery:.0%}';return
        check(self.ready(),'Check safety, localization, simulation and scenario')
        self.escapes=0
        if c=='manual':self.transition('MANUAL');self.source='manual';return
        if self.mode!='pid_baseline' and c!='survey':check(self.nav.ready,'Nav2 is still activating')
        if c=='explore':
            check(os.getenv('SX_FRONTIER','true')=='true','Frontier disabled at launch')
            check(self.mode=='mapping','SLAM only')
            self.banned=[];self.deadline=self.sim()+360;self.transition('EXPLORING');return
        if c=='survey':
            check(self.mode=='mapping' and math.hypot(*self.loc.p[:2])<.2,'Start survey at SLAM origin')
            self.guided=[*F.get('survey',['R01','C8','N8','N0','W','S0','S8'])]
            self.transition('SURVEY');return
        if c=='goal':
            if self.mode=='pid_baseline':
                self.single=a.get('waypoint')
                check(self.single in self.graph.nodes,'Choose a surveyed checkpoint')
            else:
                self.single=point(a)
                check(self.loc.grid.valid(self.single),'Unknown, occupied, restricted or insufficient clearance')
            self.transition('NAVIGATING');return
        check(self.mode!='mapping','Save and load a survey or use the PID baseline')
        if c=='home':self.resume=False;self.transition('RETURNING_TO_BASE');return
        if c=='start':
            route=a.get('route',self.route)
            check(isinstance(route,list) and 0<len(route)<=32 and all(k in self.stops() for k in route),'Invalid route')
            check(wall()-self.vision_time<1,'Camera not ready')
            self.finish_run('canceled')
            self.route=route;self.idx=0;self.done.clear();self.loop=a.get('loop') is True
            self.test=a.get('test') is True
            self.run_id=uuid.uuid4().hex
            self.elapsed=self.distance=0.;self.seen=[];self.queue=[];self.blocked=[]
            self.metrics=dict(run=self.run_id,mode=self.mode,revision=self.rev,environment=F['id'],scenario=self.scenario,seed=self.seed,route=route,spawn=self.spawn,test=self.test,result='running',errors=[],blocked=0,stops=0,recoveries=0,rounds=0,start=time.time(),speed_limit=self.settings['speed_limit'],localization={'nav2':'AMCL','pid_baseline':'Odometry'}[self.mode])
        elif c=='resume':check(self.run_id and self.idx<len(self.route),'No interrupted patrol')
        else:raise ValueError('Unknown command')
        self.retries=0;self.reported=False
        self.transition('PATROLLING')
    def task(self,kind,fn,*args):
        self.kind=kind;self.job=self.pool.submit(fn,*args)
        self.reason=kind+' pending'
    def poll(self):
        if not self.job or not self.job.done():return
        job=self.job;self.job=None
        try:
            result=job.result()
            if self.kind=='pipeline':
                self.mode,self.rev=self.newmode
                self.loc.reset();self.trail.poses.clear();self.switching=False
                self.site=Site(self.rev);self.share()
                self.route=(self.site.data['route'] if self.mode=='nav2' else []) or F['route'].copy()
                self.transition('INITIALIZING','Waiting for new pipeline')
            elif self.kind=='save':self.reason='Saved '+result
            elif self.kind=='scenario':
                self.scenario=result;self.fixture_ready=True;self.seen.clear()
                self.reason='Scenario '+result
            elif self.kind=='Nav2 restart':self.reason='Nav2 restarted'
            elif self.kind=='Localization restart':self.loc.reset();self.reason='Localization restarted, confirm the pose'
            elif self.kind=='record':
                if result['count']==1:self.outputs['incidents'].publish(Incident(id=result['id'],kind=result['kind'],severity=result['severity'],status=result['status'],revision=self.rev,record_json=json.dumps(result)))
                if self.state=='REPORTING':
                    self.queue=[q for q in self.queue if not self.recent(q[0],q[1][0])]
                    if self.after_report=='PATROLLING' and self.queue:self.investigate(*self.queue.pop(0))
                    else:self.handoff(self.after_report,'Evidence persisted')
        except Exception as exc:
            self.switching=False
            self.halt('FAULT',self.kind+': '+str(exc))
    def current(self):
        if self.state=='RETURNING_TO_BASE':return 'C0'
        if self.state=='SURVEY':return self.guided[0]
        if self.state=='NAVIGATING':return self.single
        if self.state=='EXPLORING':return self.front
        return self.route[min(self.idx,len(self.route)-1)]
    def send(self,key,v,w):
        self.source=key
        self.channels[key].publish(twist(v,w))
    def fault(self,reason):
        self.halt('FAULT',reason)
        self.finish_run('failure')
    def finish_run(self,result):
        if not self.run_id:return
        self.metrics.update(result=result,elapsed=self.elapsed,distance=self.distance,coverage=len(self.done)/len(set(self.route)))
        self.pool.submit(self.db.run,self.metrics.copy())
        self.run_id=''
    def arrived(self,g):
        state=self.state
        self.retries=0;self.reported=False;self.escapes=0
        if state=='RETURNING_TO_BASE':
            self.inc('dock_attempts');self.handoff('DOCKING','Staged at dock')
        elif state=='PATROLLING':
            self.done.add(self.route[self.idx]);self.idx+=1
            self.metrics['errors'].append(math.dist(self.loc.p[:2],g[:2]))
            self.metrics['error']=sum(self.metrics['errors'])/len(self.metrics['errors'])
            if self.idx==len(self.route):
                self.inc('rounds')
                if self.loop:self.idx=0
                else:
                    self.transition('MISSION_COMPLETE','Patrol complete')
                    self.finish_run('success');return
            self.handoff('PATROLLING','Checkpoint reached')
        elif state=='SURVEY':
            self.guided.pop(0);self.handoff('SURVEY' if self.guided else 'MAPPING','Survey checkpoint reached')
        elif state=='EXPLORING':self.banned.append(g);self.handoff('EXPLORING','Frontier reached')
        else:self.transition('MISSION_COMPLETE','Goal reached')
    def travel_tick(self,dt):
        p=self.loc.p;now=self.sim()
        if self.state=='EXPLORING':
            if now>self.deadline:self.halt('MAPPING','Exploration deadline');return
            if not self.started:
                self.front=self.loc.grid.frontier(p,self.banned)
                if not self.front:
                    # SLAM adds a scan only after about 0.16 m of travel, so a map from one scan can be too small.
                    # Creep towards open space before giving up. The arbiter still guards every move.
                    idle=now-self.entered
                    if idle>(8 if self.banned else 20):self.transition('MAPPING','No reachable confident frontier')
                    elif idle>2 and not self.banned:
                        s=self.safe.sectors;free=len(s)==8 and min(s[0],s[1],s[7])>.8
                        self.send('recovery',.1 if free else 0.,0. if free else .4)
                    else:self.source=''
                    return
                self.source=''
        dest=self.current()
        g=self.place(dest)
        baseline=self.mode=='pid_baseline' or self.state=='SURVEY'
        if not self.started:
            self.started=now;self.obstacle=None;self.swing=(0.,0.);self.swings=0
            self.last_progress=now;self.best=1e6
            if baseline:
                self.blocked=[x for x in self.blocked if x[1]>now]
                self.path=self.graph.route(p,dest,[x[0] for x in self.blocked])
                if not self.path:self.fault('No clear corridor route');return
                self.previous=self.path[0]
            else:
                if not self.loc.grid.valid(g) or not self.nav.start(g):
                    self.fault('Goal not clear or Nav2 unavailable');return
        bias=lean(cloud(self.scan)) if self.mode=='pid_baseline' and self.scan else 0.
        held=self.safe.reason=='Obstacle' or self.safe.reason=='Clearance dwell' and self.obstacle is not None
        if held and bias and now>self.swing[0] and self.swings<6:
            # Stopped beside a corner: turn towards the free side on the spot, then try again.
            self.swings+=1;self.swing=(now+.9,math.copysign(.45,bias));self.pilot.reset()
        if now<self.swing[0]:self.obstacle=None;self.send('patrol',0,self.swing[1]);return
        if held or self.safe.reason in ['Turn clearance','Keepout or boundary']:
            if self.obstacle is None:self.obstacle=now
            if now-self.obstacle>(1.2 if baseline else .5):
                if not baseline and self.escape():return
                self.retries+=1
                if self.retries>2:
                    if self.state=='EXPLORING':
                        self.banned.append(g);self.retries=0;self.handoff('EXPLORING','Frontier blocked');return
                    if not baseline and not self.reported:self.reported=True;self.retries=0;self.interrupted=self.state;self.block_report(None);return
                    self.fault('Persistent blockage');return
                self.inc('recoveries')
                if baseline and self.path:
                    edge=frozenset((self.previous,self.path[0]))
                    # Remember where the obstacle is, not only the edge: the robot may already be past the last node.
                    gap=ahead(cloud(self.scan),1) if self.scan else math.inf
                    gap=gap+LIDAR if gap<1 else .44
                    self.blocked.append(((p[0]+gap*math.cos(p[2]),p[1]+gap*math.sin(p[2])),now+60))
                    self.interrupted=self.state
                    self.block_report(edge)
                else:self.handoff(self.state,'Safety stop, replan')
                return
        elif self.safe.reason!='Turning only':self.obstacle=None
        if baseline:
            a=self.graph.nodes[self.path[0]]
            d=math.dist(a[:2],p[:2])
            if d<self.best-.04:self.best=d;self.last_progress=now
            if now-self.started>160 or now-self.last_progress>14:self.fault('PID progress timeout');return
            v,w,done=self.pilot.step(p,a,dt,len(self.path)==1,bias)
            self.send('patrol',v,w)
            if done:
                self.previous=self.path.pop(0);self.pilot.reset();self.best=1e6;self.swings=0
                if not self.path:self.arrived(g)
        else:
            if self.nav.status=='active':self.source='nav2'
            elif not self.nav.busy:
                # Nav2 can report arrival while still turning. Keep its final zero command until the robot rests.
                if self.nav.status=='succeeded' and self.loc.speed>=.03 and now-self.started<155:return
                self.source=''
                if self.nav.status=='succeeded' and math.dist(p[:2],g[:2])<.21 and abs(wrap(p[2]-g[2]))<.24:
                    if self.loc.speed<.03:
                        if not getattr(self,'settled',0):self.settled=now
                        if now-self.settled>.4:self.settled=0.;self.inc('nav_success');self.arrived(g)
                    elif now-self.started>155:self.fault('Failed to settle')
                elif self.escape():return
                elif self.state=='EXPLORING':
                    self.banned.append(g);self.handoff('EXPLORING','Frontier unreachable')
                elif self.retries<2 and (self.nav.status=='succeeded' or self.nav.status=='failed' and math.dist(p[:2],g[:2])<.5):
                    # AMCL can correct the pose while Nav2 finishes. Ask for the same goal again, at most twice.
                    self.retries+=1;self.settled=0.;self.inc('recoveries');self.handoff(self.state,'Pose corrected at the goal, approaching again')
                elif self.nav.status=='succeeded':self.fault('Pose stays outside the goal tolerance')
                else:self.fault(self.nav.reason or 'Nav2 '+self.nav.status)
    def observe(self,d):
        t=self.frame_time
        if t not in self.images:return None
        p=self.loc.lookup(Time(nanoseconds=int(t*1e9)))[0] if self.mode!='pid_baseline' else self.loc.p
        if p is None:return None
        bearing=-math.atan(FOV*d.error)
        dist=d.range_m;ranged='marker size'
        if dist<=0 and self.scan and abs(stamp(self.scan.header.stamp)-t)<.25:
            # Color gives no range, so take it from the LiDAR returns behind the same pixels.
            dist=sighted_range(cloud(self.scan),d.error,d.box[2]/640);ranged='LiDAR'
        target=transform(p,(CAMERA+dist*math.cos(bearing),dist*math.sin(bearing),bearing))[:2] if dist>0 else None
        zone=next((k for k,r in F['zones'].items() if inside(target or p,r)),'Aisles')
        kind='misplaced' if d.kind=='tagged' and target and F['manifest'].get(d.marker)!=zone else d.kind
        return dict(kind=kind,marker=d.marker,pose=p,target=target,bearing=bearing,quality=d.quality,sim=t,zone=zone,frame='map' if self.mode!='pid_baseline' else 'facility-odom',revision=self.rev,source=self.mode,run=self.run_id,range_m=dist if dist>0 else None,range_source=ranged if dist>0 else None,severity='High' if d.kind=='hazard' else 'Medium'),self.images[t]
    def check_target(self):
        if wall()-self.vision_time>.55:return False
        found=[]
        for d in sorted(self.hits,key=lambda h:h.kind!='hazard'):
            if d.kind=='rack':
                self.metrics['rack_tags']=sorted(set(self.metrics.get('rack_tags',[]))|{d.marker});continue
            if d.kind not in ['hazard','package','tagged']:continue
            key=(d.kind,d.marker);evidence=self.observe(d)
            if evidence and not self.recent(key,evidence[0]):found.append((key,evidence,d.error))
        if not found:return False
        # Hazards first. Other props in view are remembered by position and visited next.
        self.queue=[f for f in found[1:] if f[1][0]['target']]
        self.investigate(*found[0]);return True
    def investigate(self,key,evidence,error):
        self.target,self.evidence,self.aim=key,evidence,error
        self.spot=evidence[0]['target'];self.detected=self.sim()
        self.reach=max(0.,(evidence[0]['range_m'] or 2.)-self.settings['standoff'])
        self.handoff('INVESTIGATING','Confirmed '+key[0])
    def recent(self,key,obs):
        """True while this same object was reported moments ago. A second prop of that color is another object."""
        for k,t,g in self.seen:
            age=self.sim()-t
            if k!=key or age>45:continue
            if not g:same=age<18
            elif obs['target']:same=math.dist(obs['target'],g)<.7
            else:
                # Too far for LiDAR range: compare the direction instead.
                x,y,h=obs['pose'];same=abs(wrap(math.atan2(g[1]-y,g[0]-x)-h-obs['bearing']))<.2
            if same:return True
        return False
    def report(self,note):
        obs,img=self.evidence
        obs['note']=note
        self.metrics['response']=self.sim()-self.detected
        self.seen.append((self.target,self.sim(),obs['target']))
        self.after_report='PATROLLING'
        self.transition('REPORTING',note)
        self.task('record',self.db.record,obs,img)
    way=0;out=0.;escapes=0
    def room(self):
        """Distance from the turning centre to the nearest return. A full turn on the spot needs 0.3 m."""
        pts=cloud(self.scan) if self.scan else ()
        return float(np.hypot(*pts.T).min()) if len(pts) else math.inf
    def escape(self):
        """Wedged between racks, for example after a push, the robot cannot turn. It drives straight out first, at most twice per trip."""
        if self.escapes>=2 or self.room()>=.3:return False
        pts=cloud(self.scan);self.escapes+=1;self.out=0.;self.way=1 if ahead(pts,1)>ahead(pts,-1) else -1
        self.inc('recoveries');self.interrupted=self.state
        self.handoff('RECOVERY','No room to turn, driving straight out');return True
    def block_report(self,edge):
        # Nav2 has no graph edge to name, so its blockages are matched by position.
        self.inc('blocked')
        obs=dict(kind='blockage',marker='-'.join(sorted(edge)) if edge else '',pose=list(self.loc.p),target=None,bearing=0,quality=None,sim=self.sim(),zone='Aisles',frame='facility-odom' if self.mode=='pid_baseline' else 'map',revision=self.rev,source=self.mode,run=self.run_id,severity='Medium',note='LiDAR blockage. Cause not identified visually')
        self.after_report='RECOVERY'
        self.transition('REPORTING','Blocked corridor')
        self.task('record',self.db.record,obs)
    def precision(self,dt):
        dock=self.state=='DOCKING'
        key=('dock','49') if dock else self.target
        # With several props of one kind in view, stay with the one being approached.
        d=min((d for d in self.hits if (d.kind,d.marker)==key),key=lambda d:abs(d.error-self.aim),default=None) if wall()-self.vision_time<.45 else None
        now=self.sim();age=now-self.entered
        if d:self.sighted=now;self.aim=d.error
        elif not dock and self.spot and age<9:
            # Face the remembered position before deciding that the target is gone.
            turn=wrap(math.atan2(self.spot[1]-self.loc.p[1],self.spot[0]-self.loc.p[0])-self.loc.p[2])
            if abs(turn)>.3 and self.safe.reason!='Turn clearance':self.sighted=now;self.send('tracking',0,math.copysign(.55,turn));return
        unseen=now-max(self.sighted,self.entered)
        limit=15 if dock else self.settings['investigation_timeout']+self.reach/.12
        why='time limit' if age>limit else self.safe.reason.lower() if self.safe.reason in ['Obstacle','Keepout or boundary','Turn clearance'] else 'target lost' if unseen>3.5 else ''
        if why:
            if dock:self.fault('Dock alignment failed, '+why)
            else:self.report('Limited observation, '+why)
            return
        source='dock' if dock else 'tracking'
        if not d:
            # A dropped frame is not a lost target: hold briefly, then look where it was last seen, then the other way.
            side=-math.copysign(.22,self.aim)
            self.send(source,0,0. if unseen<.5 else side if unseen<1.8 else -side);return
        if not dock:self.evidence=self.observe(d) or self.evidence
        w=self.servo.step(-d.error,dt)
        # Docking lines up before it moves. An approach may drive while turning, slower the further off it points.
        steer=float(abs(d.error)<=.07) if dock else max(0.,min(1.,1-(abs(d.error)-.07)/.25))
        if not steer:self.send(source,0,w);return
        distance=min(self.safe.sectors[0]-.14,d.range_m if d.range_m>0 else 99.)
        stand=.78 if dock else self.settings['standoff']
        if distance>stand:
            self.send(source,steer*clip(.5*(distance-stand)+.03,.09 if dock else .15),w)
        elif dock:
            if .62<d.range_m<.94 and math.dist(self.loc.p[:2],F['dock'][:2])<1.15 and abs(wrap(self.loc.p[2]-math.pi))<.3:
                self.inc('docked');self.transition('CHARGING','Optical dock lock')
            else:self.fault('Not lined up with the dock. Check the robot position in Mapping')
        elif steer<1:self.send(source,0,w)
        else:self.report('Centered at safe standoff')
    def tick(self):
        now=self.sim();dt=now-self.last;self.last=now
        self.poll();self.loc.tick();self.fixtures.tick(now)
        if self.action and not self.promise.done():
            self.action.publish_feedback(Patrol.Feedback(state=self.state,index=self.idx))
            if self.action.is_cancel_requested:self.halt('PAUSED','Action canceled');self.finish_run('canceled')
            if not self.run_id and not self.nav.busy:self.promise.set_result(self.state=='MISSION_COMPLETE')
        if self.state=='INITIALIZING' and not self.job:
            if not self.fixture_ready and self.loc.base:self.task('scenario',self.fixtures.set,self.scenario,self.seed)
            elif self.fixture_ready and self.loc.base:
                self.transition('LOCALIZING' if self.mode=='nav2' else 'MAPPING' if self.mode=='mapping' else 'IDLE')
                if self.mode=='nav2' and self.locating and not self.known:self.known=self.at_start()
        if self.state=='LOCALIZING':
            if self.loc.p:self.known=None;self.transition('IDLE','AMCL localized')
            elif self.known and self.loc.grid is not None and self.loc.initial.get_subscription_count() and wall()>=self.again:
                # Repeated, because AMCL drops a position that arrives while it is still starting.
                self.again=wall()+2.5;self.loc.seed(self.known);self.reason='Position given to AMCL'
        self.relocate()
        self.supervise()
        if self.nav.overdue() and self.state!='FAULT':self.fault('Nav2 timeout or unconfirmed cancellation')
        if self.safe.state=='E_STOP' and self.state!='PAUSED':self.halt('PAUSED','Emergency stop latched')
        if self.state not in REST|{'INITIALIZING','REPORTING'}:
            lost=('simulation clock' if dt<0 or dt>2 else self.loc.missing() if not self.loc.p else
                'safety status' if wall()-self.last_safe>.5 else 'LiDAR or arbiter inputs' if self.safe.state=='SENSOR_FAULT' else
                'camera' if self.run_id and wall()-self.vision_time>1.2 else '')
            # The robot holds still at once. The mission gives up its activity only when the loss persists.
            self.lost=(self.lost or wall()) if lost else 0.
            if lost=='simulation clock' or (lost and wall()-self.lost>1.5):
                self.lost=0.;self.halt('PAUSED','Lost '+lost)
        dt=dt if 0<dt<2 else 0.
        if self.run_id:self.elapsed+=dt
        if self.state=='CHARGING':
            self.battery=min(1.,self.battery+.045*dt)
            if self.battery>=self.settings['battery_resume']:self.handoff('PATROLLING' if self.resume and self.run_id else 'IDLE','Recharged')
        else:self.battery=max(0.,self.battery-dt*(.00009+.00065*self.loc.speed))
        if self.state in MOVING|{'INVESTIGATING','DOCKING','RECOVERY'} and self.battery<.06:self.fault('Critical battery')
        elif self.state in {'PATROLLING','INVESTIGATING'} and self.battery<=self.settings['battery_low']:
            self.resume=True;self.handoff('RETURNING_TO_BASE','Low battery')
        elif self.state=='RESUMING':
            if not self.nav.busy and self.loc.speed<.025 and now-self.entered>.45 and not self.safe.source:self.transition(self.pending)
        elif self.lost:self.source=''
        elif self.state=='MANUAL':self.source='manual'  # again after a short input loss, the dead-man still applies
        elif self.state in MOVING:
            if self.state!='PATROLLING' or not self.check_target():self.travel_tick(dt)
        elif self.state in ('INVESTIGATING','DOCKING'):self.precision(dt)
        elif self.state=='RECOVERY':
            s=self.safe.sectors
            if self.way:
                # Straight out until there is room to turn, and a little further.
                if self.room()>.3 and not self.out:self.out=now
                if self.out and now-self.out>1.5 or now-self.entered>7:self.way=0;self.handoff(self.interrupted,'Out of the narrow place' if self.out else 'Still no room to turn')
                else:self.send('recovery',.08*self.way,0)
            elif now-self.entered>.85:self.handoff(self.interrupted,'Replan around blocked edge')
            elif len(s)==8:self.send('recovery',0,.55 if min(s[1:3])>min(s[6:]) else -.55)
        self.inspection.tick()
        self.outputs['state'].publish(MissionState(state=self.state,controller=self.source,mode=self.mode,reason=self.reason,run_id=self.run_id,index=self.idx,checkpoint=self.route[self.idx] if self.idx<len(self.route) else ''))
    def at_start(self):
        """The pose the robot was launched at, as long as its wheels have hardly turned since. Otherwise None."""
        b=self.loc.base
        return tuple(map(float,self.spawn)) if b and math.hypot(*b[:2])<.05 and abs(b[2])<.05 else None
    def relocate(self):
        """Correct a position that the LiDAR disproves, for example after something pushed the robot."""
        if self.state in {'INITIALIZING','LOCALIZING','RESUMING','REPORTING'}:return
        p=self.loc.verify(self.scan)
        if not p:return
        old=self.loc.p or p
        self.loc.seed(p);self.inc('corrections')
        why=f'Position corrected by {math.dist(old[:2],p[:2]):.1f} m'
        self.get_logger().warning(f'{why} to {p[0]:.2f}, {p[1]:.2f}')
        # Paths and the dock approach were planned from the wrong place, so they start again.
        if self.state=='DOCKING':self.handoff('RETURNING_TO_BASE',why)
        elif self.state in MOVING:self.handoff(self.state,why)
        elif self.state in REST-{'FAULT'}:self.reason=why
    def supervise(self):
        """Restart a Nav2 process group that hangs or dies, at most three times in a row.

        FastDDS can drop a lifecycle response during startup, which blocks that lifecycle manager forever.
        """
        nav=self.nav.watch
        if self.nav.busy and not nav.active and nav.silence()>4:
            self.nav.status='failed';self.nav.reason='Nav2 stopped responding';self.nav.handle=None
            if self.state!='FAULT':self.halt('PAUSED','Nav2 stopped responding')
        # Nav2 servers need the map transform to activate, so their clock starts once localized.
        if not self.loc.p:nav.alive=max(nav.alive,wall()-4)
        groups=[] if self.mode=='pid_baseline' else [('navigation',nav)]+([('map',self.localizer)] if self.mode=='nav2' else [])
        for part,watch in groups:
            if self.job or self.switching:watch.alive=max(watch.alive,wall()-4);continue
            if watch.active or watch.silence()<14 or self.state not in REST:continue
            name={'map':'Localization','navigation':'Nav2'}[part]
            if watch.restarts>=3:
                if self.state!='FAULT':self.fault(name+' did not become active after 3 restarts')
                continue
            watch.restarts+=1;watch.alive=wall()
            self.get_logger().warning(f'{name} is not active, restart {watch.restarts} of 3')
            self.task(name+' restart',self.pipeline.restart,part,self.mode,self.rev)
            return
    def publish(self):
        self.outputs['battery'].publish(BatteryState(percentage=float(self.battery),present=True,power_supply_status=1 if self.state=='CHARGING' else 2))
        self.outputs['navigation'].publish(NavigationStatus(mode=self.mode,goal=json.dumps(self.nav.goal if self.mode!='pid_baseline' else self.path),status=self.nav.status,remaining=float(self.nav.remaining),recoveries=self.nav.recoveries,reason=self.nav.reason))
        metrics=json.dumps(self.metrics)
        now=json.dumps(dict(self.metrics,loaded=self.scenario,loaded_seed=self.seed,placing=self.known is not None,inspection=self.inspection.status()))
        self.outputs['metrics'].publish(MissionMetrics(coverage=float(len(self.done)/len(set(self.route))),distance_m=float(self.distance),elapsed_s=float(self.elapsed),stops=self.metrics.get('stops',0),recoveries=self.metrics.get('recoveries',0),metrics_json=now))
        if self.test:self.outputs['benchmark'].publish(BenchmarkMetrics(run_id=self.metrics['run'],scenario=self.scenario,seed=self.seed,metrics_json=metrics))
    def markers(self):
        if self.loc.p is None:return
        self.trail.header.stamp=self.get_clock().now().to_msg()
        pt=PoseStamped(header=self.trail.header,pose=pose(*self.loc.p))
        if not self.trail.poses or math.dist(xy(self.trail.poses[-1].pose)[:2],self.loc.p[:2])>.04:
            self.trail.poses=(self.trail.poses+[pt])[-1200:]
        self.outputs['trajectory'].publish(self.trail)
        marks=MarkerArray()
        for i,k in enumerate(self.route):
            m=Marker(header=pt.header,ns='rack',id=i,type=Marker.TEXT_VIEW_FACING,text=k,pose=pose(*self.place(k)))
            h=self.place(k)[2];m.pose.position.x+=.45*math.cos(h);m.pose.position.y+=.45*math.sin(h)  # two racks can share one stop
            m.pose.position.z=.35;m.scale.z=.18;m.color.g=m.color.b=m.color.a=1.
            marks.markers.append(m)
        self.outputs['markers'].publish(marks)
    def close(self):
        self.pipeline.stop()
        self.pool.shutdown(wait=False,cancel_futures=True)
