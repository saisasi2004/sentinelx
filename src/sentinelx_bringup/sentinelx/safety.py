# SPDX-License-Identifier: Apache-2.0
from .common import *
from .control import Gate,Ramp,cloud,sectors
from sentinelx_interfaces.msg import MissionState,SafetyStatus,LocalizationStatus
from sentinelx_interfaces.srv import Command
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from .settings import bounded
import json

class Safety(Component):
    def __init__(self):
        super().__init__('safety')
        self.gate=Gate(float(os.getenv('SX_STOP','.40')))
        self.ramp=Ramp()
        self.out=self.pub(Twist,'/cmd_vel',1)
        self.status=self.pub(SafetyStatus,'/sentinel/safety')
        self.source=''
        self.cmd=(0.,0.)
        self.sectors=self.points=self.loc=None
        self.last=self.scan_time=self.odom=self.owner=self.received=self.changed=self.localized=-100.
        self.sub(MissionState,'/sentinel/state',self.select,1)
        self.sub(LocalizationStatus,'/sentinel/localization',self.location,1)
        self.sub(LaserScan,'/scan',self.scan,SENSOR)
        self.sub(Odometry,'/odom',self.odometry,SENSOR)
        self.sub(String,'/sentinel/settings',self.configure,LATCH)
        for key in ['nav2','patrol','manual','tracking','dock','recovery']:
            self.sub(Twist,'/sentinel/cmd_vel/'+key,lambda m,k=key:self.candidate(k,m),1)
        self.create_service(Command,'/sentinel/emergency',self.emergency)
        self.every(.04,self.tick)
    def scan(self,m):
        self.sectors=sectors(m) if -.12<self.sim()-stamp(m.header.stamp)<.45 else None
        self.points=cloud(m) if self.sectors is not None else None
        self.scan_time=wall()
    def odometry(self,m):
        if abs(self.sim()-stamp(m.header.stamp))<.3:self.odom=wall()
    def location(self,m):
        self.loc=m.pose if m.healthy else None
        self.localized=wall()
    def select(self,m):
        if m.controller!=self.source:
            self.source=m.controller
            self.changed=wall()
            self.received=-100.
            self.out.publish(twist())
        self.owner=wall()
    def candidate(self,k,m):
        if k==self.source and wall()-self.changed>.13:
            self.cmd=(m.linear.x,m.angular.z)
            self.received=wall()
    def configure(self,m):
        try:
            data=json.loads(m.data);v=bounded(data['settings'])
            F['keepouts']={k:[float(x) for x in r] for k,r in data['keepouts'].items()}
        except (ValueError,KeyError,TypeError) as exc:self.get_logger().error('Settings ignored: '+str(exc));return
        self.gate.stop=max(float(os.getenv('SX_STOP','.40')),v['stop_clearance'])
        self.gate.release=v['release_clearance'];self.gate.speed=v['speed_limit']
    def healthy(self):
        return self.sectors is not None and self.loc is not None and wall()-min(self.scan_time,self.odom,self.owner,self.localized,self.clock_tick)<.55
    def emergency(self,req,res):
        if req.command=='estop':
            self.gate.estop=True
            self.out.publish(twist())
        elif req.command=='reset' and self.healthy() and not self.source:
            self.gate.estop=False
            self.received=-100.
        else:
            res.detail='Pause first and restore sensors'
            return res
        res.accepted=True
        res.detail='Latched' if self.gate.estop else 'Reset, stopped'
        return res
    clock_tick=-100.
    def tick(self):
        sim=self.sim();dt=sim-self.last
        if sim!=self.last:
            if sim<self.last or sim-self.last>1:self.received=-100.
            self.clock_tick=wall()
            self.last=sim
        v,w,state,why=self.gate.filter(wall(),self.healthy(),self.source,wall()-self.received,(self.cmd[0],self.ramp.step(self.cmd[1],dt)),self.points,self.loc,F,self.cmd[1])
        self.ramp.w=w
        self.out.publish(twist(v,w))
        self.status.publish(SafetyStatus(state=state,reason=why,source=self.source,sectors=self.sectors or [],linear=float(v),angular=float(w)))
    def close(self):
        if rclpy.ok():self.out.publish(twist())
