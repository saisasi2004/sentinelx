# SPDX-License-Identifier: Apache-2.0
from .common import *
from .control import cloud,inverse,transform,wrap
from .maps import Grid
from tf2_ros import TransformListener,Buffer,TransformException
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid,Odometry
from nav2_msgs.msg import CostmapFilterInfo
from geometry_msgs.msg import PoseWithCovarianceStamped
from sentinelx_interfaces.msg import LocalizationStatus,MappingStatus,OdometryStatus
import numpy as np
import json

TWIST=.12  # rad that AMCL may turn the robot without the gyro having seen it

class Location:
    def __init__(self,node):
        self.n=node
        self.tf=Buffer()
        self.tf_static_ready=False
        self.listener=TransformListener(self.tf,node)
        self.mask=node.pub(OccupancyGrid,'/sentinel/mask',LATCH)
        self.info=node.pub(CostmapFilterInfo,'/sentinel/filter_info',LATCH)
        self.out=node.pub(LocalizationStatus,'/sentinel/localization')
        self.mapping=node.pub(MappingStatus,'/sentinel/mapping')
        self.initial=node.pub(PoseWithCovarianceStamped,'/initialpose')
        self.base=None
        self.odom_seen=-100.
        self.gyro=False;self.disagreements=None
        self.reset()
        node.sub(OccupancyGrid,'/map',self.map,LATCH)
        node.sub(Odometry,'/odom',self.odom,SENSOR)
        node.sub(OdometryStatus,'/sentinel/odometry',self.agreement)
        node.sub(PoseWithCovarianceStamped,'/amcl_pose',self.amcl,LATCH)
    def reset(self):
        self.grid=self.p=self.masked=None
        self.cov=-1.
        self.area=0.
        self.amcl_seen=self.map_seen=-100.
        self.lost=False;self.doubts=0;self.check_at=0.;self.finding=None;self.agreed=None
    def map(self,m):
        if self.n.mode=='pid_baseline' or self.n.switching or not m.data:return
        self.grid=Grid(m)
        self.map_seen=wall()
        self.area=float(np.count_nonzero(self.grid.a>=0)*self.grid.r**2)
        self.source=m;self.publish_mask()
    def publish_mask(self):
        m=self.source
        key=(m.info.width,m.info.height,m.info.resolution,self.grid.origin,json.dumps(F.get('keepouts',{}),sort_keys=True))
        if key==self.masked:return
        self.masked=key
        mask=OccupancyGrid(header=m.header,info=m.info)
        mask.data=self.grid.field().ravel().tolist()
        self.mask.publish(mask)
        self.info.publish(CostmapFilterInfo(header=m.header,type=0,filter_mask_topic='/sentinel/mask',multiplier=1.))
    def amcl(self,m):
        self.cov=float(max(m.pose.covariance[i] for i in [0,7,35]))
        self.amcl_seen=wall()
    def set_initial(self,p):
        if self.n.mode!='nav2' or self.grid is None or not self.grid.valid(p) or not self.initial.get_subscription_count():raise ValueError('Wait for map server and AMCL, choose a free pose')
        self.seed(p)
    def seed(self,p):
        m=PoseWithCovarianceStamped()
        m.header.frame_id='map';m.header.stamp=self.n.get_clock().now().to_msg()
        m.pose.pose=pose(*p)
        for i in [0,7,35]:m.pose.covariance[i]=.0225
        self.cov=-1.;self.lost=False;self.doubts=0;self.check_at=wall()+2;self.agreed=None
        self.initial.publish(m)
    def odom(self,m):
        p=xy(m.pose.pose)
        if self.base is not None:
            d=math.dist(self.base[:2],p[:2])
            if .00005<d<.08:self.n.distance+=d
        self.base=p
        self.odom_seen=wall()
        self.spin=abs(m.twist.twist.angular.z)
        speed=abs(m.twist.twist.linear.x)+abs(m.twist.twist.angular.z)
        if speed>.025>=self.speed:self.moved=wall()
        self.speed=speed
    def agreement(self,m):
        """Wheels and gyro disagreed: a wheel slipped, or something turned the robot."""
        self.gyro=m.gyro
        if self.disagreements is not None and m.disagreements>self.disagreements:self.n.inc('slips');self.suspect()
        self.disagreements=m.disagreements
    def suspect(self):
        """Count one poor LiDAR match in advance. This alone never changes the position: the LiDAR still decides."""
        self.doubts=max(self.doubts,1)
    def compare(self,p):
        """AMCL may shift the robot a little at any time, but it cannot turn it further than the gyro has seen."""
        if not self.gyro or not self.base:self.agreed=None;return
        turn=wrap(p[2]-self.base[2])  # constant while AMCL and the gyro are both right
        if self.agreed is None:self.agreed=turn
        elif abs(wrap(turn-self.agreed))>TWIST:self.agreed=turn;self.suspect()
    def verify(self,scan):
        """Compare the LiDAR with the map twice a second. AMCL cannot notice that something pushed the robot.

        After three poor matches in a row a search runs in the background, after two when wheels, gyro and AMCL disagree. Its
        result is a correction in the map frame, so it still holds if the robot moved meanwhile. Returns the corrected pose once,
        otherwise None.
        """
        if self.finding and self.finding.done():
            job,at=self.finding,self.asked;self.finding=None;found,through=job.result()
            self.check_at=wall()+(2 if found else 5)
            p,_=self.lookup()
            if found and p and self.grid:return transform(found,transform(inverse(at),p))
            # The LiDAR looks through mapped walls and no place nearby explains it: better no position than a wrong one.
            self.lost=through>=.2
        if self.n.mode!='nav2' or self.n.switching or self.finding or not self.grid or not scan or self.cov<0 or wall()<self.check_at:return None
        self.check_at=wall()+.5
        points=cloud(scan);p,_=self.lookup(Time.from_msg(scan.header.stamp))
        # A turning robot smears the scan, and a few returns prove nothing.
        if not p or len(points)<60 or self.spin>.15 or abs(self.n.sim()-stamp(scan.header.stamp))>.5:return None
        if self.grid.fit(points,p)>=.8:self.lost=False;self.doubts=0;self.agreed=None;return None
        self.doubts+=1
        if self.doubts>=3:self.doubts=0;self.asked=p;self.finding=self.n.pool.submit(lambda g:(g.locate(points,p),g.through(points,p)),self.grid)
        return None
    spin=0.
    speed=0.
    moved=-100.
    def silent(self):
        """AMCL reports only while the robot moves, so its silence counts from the start of the movement."""
        return self.speed>.025 and wall()-max(self.amcl_seen,self.moved)>5
    def lookup(self,t=Time()):
        try:
            tf=self.tf.lookup_transform('map','base_footprint',t)
            v=tf.transform
            return (v.translation.x,v.translation.y,yaw(v.rotation)),abs(self.n.sim()-stamp(tf.header.stamp))
        except TransformException:return None,999.
    def missing(self):
        """Name the stale input behind an unhealthy pose."""
        if wall()-self.odom_seen>=.55:return 'odometry'
        if self.n.mode!='pid_baseline' and not self.grid:return 'map'
        if self.lost:return 'position, LiDAR does not match the map'
        if self.n.mode=='nav2' and not 0<=self.cov<.16:return 'AMCL convergence'
        return 'map transform'
    def tick(self):
        mode=self.n.mode
        if mode=='pid_baseline':
            p=transform(self.n.spawn,self.base) if self.base else None
            age=wall()-self.odom_seen
        else:
            p,age=self.lookup()
            if p and mode=='nav2' and self.cov>=0:self.compare(p)
            if not self.grid or (mode=='nav2' and (not 0<=self.cov<.16 or self.silent() or self.lost)):p=None
        self.p=p if age<.65 and wall()-self.odom_seen<.55 and not self.n.switching else None
        source={'mapping':'SLAM','nav2':'AMCL','pid_baseline':'Odometry'}[mode]
        self.out.publish(LocalizationStatus(source=source,revision=self.n.rev,healthy=self.p is not None,pose=p or [0.,0.,0.],covariance=self.cov,age=float(age)))
        self.mapping.publish(MappingStatus(source=source,revision=self.n.rev,state='Ready' if self.p else 'Waiting',known_area=self.area))
