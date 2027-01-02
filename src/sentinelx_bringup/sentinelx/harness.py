# SPDX-License-Identifier: Apache-2.0
"""Start one isolated stack, drive it through its public interfaces and measure it.

Each harness process owns a ROS domain and a Gazebo partition, so several can run side by side.
Gazebo truth is read here for evaluation only and is never published to ROS.
"""
import json,math,os,signal,subprocess,threading,time
from pathlib import Path

def isolate(domain):
    """Call before rclpy or gz.transport is imported."""
    os.environ.update(ROS_DOMAIN_ID=str(domain),GZ_PARTITION=f'sx_harness_{domain}')

class Stack:
    def __init__(self,data,log,**args):
        from .common import rclpy,Node
        if self.owned():raise RuntimeError(f"Domain {os.environ['ROS_DOMAIN_ID']} is in use by another test stack")
        self.log=open(log,'w')
        args=dict(dict(gazebo='false',rviz='false',locate='false'),**args)  # no windows, and each test sets the position itself
        # A harness killed from outside must not leave a simulator behind.
        self.process=subprocess.Popen(['ros2','launch','sentinelx_bringup','sentinelx.launch.py',f'data_dir:={data}',*[f'{k}:={v}' for k,v in args.items()]],stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
        rclpy.init()
        self.node=Node('harness')
        self.last={};self.seen={};self.history=[];self.truth=None;self.truth_time=0.
        self.gaps={}  # longest wall-clock silence per sensor once the robot is localized
        self.errors=[];self.odom_errors=[];self.samples=[]
        self.subscribe()
        self.thread=threading.Thread(target=self.spin,daemon=True);self.thread.start()
    def spin(self):
        from rclpy.executors import ExternalShutdownException
        from .common import spin
        try:spin(self.node)
        except (ExternalShutdownException,KeyboardInterrupt):pass
    def subscribe(self):
        from .common import SENSOR,LATCH,Twist
        from sensor_msgs.msg import LaserScan,CameraInfo
        from nav_msgs.msg import Odometry,OccupancyGrid,Path as Plan
        from sentinelx_interfaces.msg import (MissionState,SafetyStatus,LocalizationStatus,NavigationStatus,
            MissionMetrics,DetectionArray,Incident,MappingStatus,EvaluationStatus,OdometryStatus)
        from sentinelx_interfaces.srv import Command
        from gz.transport13 import Node as Transport,SubscribeOptions
        from gz.msgs10.pose_v_pb2 import Pose_V
        for key,typ,topic,qos in [('state',MissionState,'/sentinel/state',5),('safety',SafetyStatus,'/sentinel/safety',5),
                ('localization',LocalizationStatus,'/sentinel/localization',5),('navigation',NavigationStatus,'/sentinel/navigation',5),
                ('metrics',MissionMetrics,'/sentinel/metrics',5),('detections',DetectionArray,'/sentinel/detections',5),
                ('mapping',MappingStatus,'/sentinel/mapping',5),('incident',Incident,'/sentinel/incidents',5),
                ('scan',LaserScan,'/scan',SENSOR),('camera',CameraInfo,'/camera/camera_info',SENSOR),
                ('odom',Odometry,'/odom',SENSOR),('map',OccupancyGrid,'/map',LATCH),('plan',Plan,'/plan',5),('cmd',Twist,'/cmd_vel',5),
                ('evaluation',EvaluationStatus,'/sentinel/evaluation',5),('odometry',OdometryStatus,'/sentinel/odometry',5)]:
            self.node.create_subscription(typ,topic,lambda m,k=key:self.receive(k,m),qos)
        self.Command=Command
        self.services={k:self.node.create_client(Command,'/sentinel/'+k) for k in ('command','emergency')}
        self.transport=Transport()
        options=SubscribeOptions();options.msgs_per_sec=20
        self.transport.subscribe(Pose_V,'/world/sentinel/dynamic_pose/info',self.pose,options)
    def pose(self,m):
        from .common import yaw
        for p in m.pose:
            if p.name=='turtlebot3_waffle_pi':
                # The model origin is the footprint: base_footprint has no offset in this SDF.
                self.truth=(p.position.x,p.position.y,yaw(p.orientation));self.truth_time=time.monotonic()
    def receive(self,key,m):
        now=time.monotonic()
        self.last[key]=m
        if key in ('scan','camera','odom') and self.seen.get(key) and self.state not in ('','INITIALIZING','LOCALIZING'):
            self.gaps[key]=max(self.gaps.get(key,0.),now-self.seen[key][-1])
        self.seen.setdefault(key,[]).append(now);del self.seen[key][:-60]
        if key=='state':
            item=(m.state,m.reason)
            if not self.history or self.history[-1][1:]!=item:self.history.append((now,*item))
        if key=='localization' and m.healthy and self.truth:
            self.errors.append(math.dist(m.pose[:2],self.truth[:2]))
        if key=='odom' and self.truth:
            p=m.pose.pose.position;self.odom_errors.append(math.dist((p.x,p.y),self.truth[:2]))
    @property
    def state(self):return self.last['state'].state if 'state' in self.last else ''
    @property
    def contacts(self):
        """Touches counted from Gazebo contact sensors, or None while they are not available."""
        n=self.last['evaluation'].contacts if 'evaluation' in self.last else -1
        return n if n>=0 else None
    def rate(self,key):
        t=self.seen.get(key,[])
        return (len(t)-1)/(t[-1]-t[0]) if len(t)>2 and time.monotonic()-t[-1]<3 else 0.
    def wait(self,what,test,timeout,poll=.05):
        start=time.monotonic()
        while time.monotonic()-start<timeout:
            if test():return time.monotonic()-start
            if self.process.poll() is not None:raise RuntimeError('Stack exited while waiting for '+what)
            time.sleep(poll)
        raise TimeoutError(f'{what} not reached in {timeout:.0f} s; state {self.state}: {self.history[-1][2] if self.history else "none"}')
    def reach(self,*states,timeout=60):
        return self.wait('/'.join(states),lambda:self.state in states,timeout)
    def command(self,name,expect=True,**args):
        client=self.services['emergency' if name in ('estop','reset') else 'command']
        if not client.wait_for_service(timeout_sec=10):raise RuntimeError('Service unavailable')
        future=client.call_async(self.Command.Request(command=name,arguments=json.dumps(args)))
        end=time.monotonic()+8
        while not future.done():
            if time.monotonic()>end:raise TimeoutError(name)
            time.sleep(.01)
        r=future.result()
        if expect is not None and r.accepted!=expect:raise AssertionError(f'{name} {args}: accepted={r.accepted} {r.detail}')
        return r
    def retry(self,name,timeout=45,**args):
        """Repeat a request that is refused only because the pipeline is still starting."""
        end=time.monotonic()+timeout
        while True:
            r=self.command(name,None,**args)
            if r.accepted:return r
            if time.monotonic()>end:raise AssertionError(f'{name}: {r.detail}')
            time.sleep(.4)
    def sensing(self):
        """False when Gazebo runs but its sensors never start, a rare hang of its renderer."""
        try:self.wait('first scan',lambda:'scan' in self.last,40);return True
        except TimeoutError:return False
    def localize(self,pose=(0.,0.,0.)):
        self.reach('LOCALIZING','IDLE',timeout=60)
        end=time.monotonic()+60
        while self.state!='IDLE':
            self.command('initial',None,pose=list(pose))
            try:self.reach('IDLE',timeout=5)
            except TimeoutError:
                if time.monotonic()>end:raise
    def close(self):
        import rclpy
        for sig,limit in [(signal.SIGINT,15),(signal.SIGTERM,5),(signal.SIGKILL,5)]:
            owned=self.owned()
            if not owned:break
            for pid in owned:
                try:os.kill(pid,sig)
                except ProcessLookupError:pass
            end=time.monotonic()+limit
            while self.owned() and time.monotonic()<end:time.sleep(.2)
        self.process.poll();rclpy.try_shutdown();self.log.close()
    def owned(self):
        """Processes carrying this harness partition, never another simulation."""
        key=('GZ_PARTITION='+os.environ['GZ_PARTITION']).encode()
        found=[]
        for d in Path('/proc').iterdir():
            if not d.name.isdigit() or int(d.name)==os.getpid():continue
            try:
                if key in (d/'environ').read_bytes().split(b'\0') and (d/'cmdline').read_bytes() and b'ros2-daemon' not in (d/'cmdline').read_bytes():found.append(int(d.name))
            except OSError:continue
        return found
    def __enter__(self):return self
    def __exit__(self,*_):self.close()

def leave(code=0):
    """Exit without running destructors: gz.transport has threads Python cannot join."""
    import sys
    sys.stdout.flush();sys.stderr.flush();os._exit(code)
