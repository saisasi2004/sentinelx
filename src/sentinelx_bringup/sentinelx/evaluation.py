# SPDX-License-Identifier: Apache-2.0
"""Measure the robot against simulator truth. Nothing published here is read by the mission."""
import math,statistics
from collections import deque
from .common import *
from gz.transport13 import Node as Transport,SubscribeOptions
from gz.msgs10.pose_v_pb2 import Pose_V
from nav_msgs.msg import Odometry
from gz.msgs10.contacts_pb2 import Contacts
from sentinelx_interfaces.msg import EvaluationStatus,LocalizationStatus,MissionState
from .control import transform,wrap
from .records import Ledger
import json

ROBOT='turtlebot3_waffle_pi'
CONTACT=['/world/sentinel/model/'+ROBOT+'/link/'+k+'/contact' for k in ('base_link/sensor/bumper','wheel_left_link/sensor/bumper_left','wheel_right_link/sensor/bumper_right')]

def spread(values):
    """RMSE, median and maximum of a list of errors, or None without samples."""
    if not values:return None
    return dict(n=len(values),rmse=math.sqrt(sum(v*v for v in values)/len(values)),median=statistics.median(values),max=max(values))

class Drift:
    """Position and heading error of one odometry source against the truth."""
    def __init__(self):self.position=[];self.heading=[]
    def add(self,pose,truth):
        self.position.append(math.dist(pose[:2],truth[:2]));self.heading.append(abs(wrap(pose[2]-truth[2])))
    def now(self):return (self.position[-1],self.heading[-1]) if self.position else (-1.,-1.)

class Episodes:
    """Count separate touches. Continuous contact with one body is one episode."""
    def __init__(self,gap=.5):
        self.gap=gap;self.last={};self.count=0
    def add(self,body,now):
        new=now-self.last.get(body,-1e9)>self.gap
        self.count+=new;self.last[body]=now
        return new

def other(pair):
    """The body touching the robot, ignoring wheels on the floor."""
    bodies=[n.split('::')[0]+('::floor' if n.endswith('::floor') else '') for n in pair]
    hit=[b for b in bodies if b!=ROBOT and b!='facility::floor']
    return hit[0] if hit else None

class Evaluation(Component):
    def __init__(self):
        super().__init__('evaluation')
        self.spawn=json.loads(os.getenv('SX_SPAWN','[0,0,0]'))
        self.truth=None;self.run='';self.db=Ledger()
        self.clock=None;self.factor=-1.;self.trace=deque();self.cmd=(0.,0.)
        self.sub(Twist,'/cmd_vel',lambda m:setattr(self,'cmd',(round(m.linear.x,3),round(m.angular.z,3))))
        self.clear()
        self.out=self.pub(EvaluationStatus,'/sentinel/evaluation')
        self.sub(MissionState,'/sentinel/state',self.state)
        self.sub(LocalizationStatus,'/sentinel/localization',self.location)
        self.sub(Odometry,'/odom',lambda m:self.odometry(self.drift,m),SENSOR)
        self.sub(Odometry,'/wheel_odom',lambda m:self.odometry(self.wheels,m),SENSOR)
        self.transport=Transport()
        options=SubscribeOptions();options.msgs_per_sec=30
        self.transport.subscribe(Pose_V,'/world/sentinel/dynamic_pose/info',self.poses,options)
        # A tire reports the floor every step. 50 Hz keeps any touch longer than 20 ms.
        options=SubscribeOptions();options.msgs_per_sec=50
        for topic in CONTACT:self.transport.subscribe(Contacts,topic,self.touch,options)
        self.instrumented=False
        self.every(1.,self.tick)
    def clear(self):
        self.errors=[];self.drift=Drift();self.wheels=Drift();self.contacts=Episodes();self.touches=[];self.factors=[]
    def poses(self,m):
        for p in m.pose:
            if p.name!=ROBOT:continue
            now,q=wall(),(p.position.x,p.position.y,yaw(p.orientation))
            # Speed over the last quarter second, so a push by another body does not count as driving.
            self.trace.append((now,q))
            while len(self.trace)>2 and now-self.trace[0][0]>.4:self.trace.popleft()
            self.truth=q
    def speed(self):
        """Robot speed in the moments before now, in m/s."""
        past=[x for x in self.trace if wall()-x[0]>.08]
        return math.dist(past[0][1][:2],past[-1][1][:2])/(past[-1][0]-past[0][0]) if len(past)>1 and past[-1][0]>past[0][0] else 0.
    def location(self,m):
        if m.healthy and self.truth:self.errors.append(math.dist(m.pose[:2],self.truth[:2]))
    def odometry(self,drift,m):
        if self.truth:drift.add(transform(self.spawn,xy(m.pose.pose)),self.truth)
    def touch(self,m):
        for c in m.contact:
            body=other((c.collision1.name,c.collision2.name))
            if body:
                if self.contacts.add(body,self.sim()):self.touches.append(dict(body=body,sim=round(self.sim(),1),robot_speed=round(self.speed(),3),command=list(self.cmd)))
    def state(self,m):
        if m.run_id==self.run:return
        if self.run:self.db.evaluate(self.run,self.report())
        self.run=m.run_id
        if self.run:self.clear()
    def report(self):
        # Zero is only reported while Gazebo is really advertising the bumper.
        return dict(localization=spread(self.errors),odometry=spread(self.drift.position),odometry_heading=spread(self.drift.heading),wheels=spread(self.wheels.position),wheels_heading=spread(self.wheels.heading),
            contacts=self.contacts.count if self.instrumented else None,
            touched=sorted({t['body'] for t in self.touches}),touches=self.touches,realtime_factor=statistics.mean(self.factors) if self.factors else None)
    def tick(self):
        now=(wall(),self.sim())
        if self.clock and now[0]>self.clock[0] and now[1]>=self.clock[1]:
            self.factor=(now[1]-self.clock[1])/(now[0]-self.clock[0]);self.factors.append(self.factor)
        self.clock=now
        self.instrumented=set(CONTACT)<=set(self.transport.topic_list())
        loc,odo,wheels=spread(self.errors[-3000:]),spread(self.drift.position[-9000:]),spread(self.wheels.position[-9000:])
        odometry,turned=self.drift.now();alone,twisted=self.wheels.now()
        self.out.publish(EvaluationStatus(run_id=self.run,samples=len(self.errors),localization_rmse=loc['rmse'] if loc else -1.,localization_max=loc['max'] if loc else -1.,
            odometry_rmse=odo['rmse'] if odo else -1.,odometry_final=odometry,odometry_heading=turned,
            wheels_rmse=wheels['rmse'] if wheels else -1.,wheels_final=alone,wheels_heading=twisted,contacts=self.contacts.count if self.instrumented else -1,realtime_factor=self.factor,touches_json=json.dumps(self.touches)))
    def close(self):
        if self.run:self.db.evaluate(self.run,self.report())
