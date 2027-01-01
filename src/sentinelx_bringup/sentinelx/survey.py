# SPDX-License-Identifier: Apache-2.0
"""Guided, bounded survey along surveyed corridors for a fresh SLAM session."""
from .common import *
from .control import Pilot, Graph
from sentinelx_interfaces.msg import MissionState,LocalizationStatus,SafetyStatus
from tf2_ros import Buffer,TransformListener,TransformException
from rclpy.time import Time

class Survey(Component):
    def __init__(self):
        super().__init__('guided_survey')
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.state=self.pub(MissionState,'/sentinel/state')
        self.loc=self.pub(LocalizationStatus,'/sentinel/localization')
        self.move=self.pub(Twist,'/sentinel/cmd_vel/patrol')
        self.sub(SafetyStatus,'/sentinel/safety',self.safety)
        self.path=['C8','N8','N0','W','S0','S8']
        self.graph=Graph(F)
        self.pid=Pilot()
        self.last=self.started=self.sim()
        self.since=wall()
        self.every(.065,self.tick)
    def safety(self,m):
        if m.state=='E_STOP':self.path.clear()
    def tick(self):
        now=self.sim()
        dt=now-self.last
        self.last=now
        if wall()-self.since>110:self.path.clear()
        if not self.path:
            self.move.publish(twist())
            self.state.publish(MissionState(state='IDLE',mode='mapping'))
            return
        try:t=self.tf.lookup_transform('map','base_footprint',Time())
        except TransformException:return
        if abs(stamp(t.header.stamp)-now)>.45:return
        p=(t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation))
        self.loc.publish(LocalizationStatus(source='slam',healthy=True,pose=p))
        self.state.publish(MissionState(state='MAPPING',mode='mapping',controller='patrol',checkpoint=self.path[0]))
        v,w,done=self.pid.step(p,self.graph.nodes[self.path[0]],dt,True)
        if int(now*10)%20==0:print(round(now,2),self.path[0],p,v,w,flush=True)
        if done:
            print('Reached',self.path.pop(0),p,flush=True)
            self.pid.reset()
            self.since=wall()
        self.move.publish(twist(v,w))
if __name__=='__main__':run(Survey)
