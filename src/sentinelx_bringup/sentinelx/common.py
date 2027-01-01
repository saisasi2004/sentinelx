# SPDX-License-Identifier: Apache-2.0
from pathlib import Path
import math, os, yaml, time
from ament_index_python.packages import get_package_share_directory
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist, Pose, Quaternion
from rclpy.node import Node
from rclpy.experimental import EventsExecutor
import rclpy

SHARE=Path(get_package_share_directory('sentinelx_bringup'))
DATA=Path(os.getenv('SX_DATA',Path.home()/'.local/share/sentinelx'))
F=yaml.safe_load(Path(os.getenv('SX_CONFIG',SHARE/'config/facility.yaml')).read_text())
GEOMETRY=('id','bounds','dock','zones','racks','rack_size','aisles','crossings','outer_x','markers','walls','sign')
def surveyed(f=None):
    """What a saved map depends on. Routes, test scenarios and operator keepouts may change freely."""
    f=F if f is None else f
    return {k:f.get(k) for k in GEOMETRY}
LATCH=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
SENSOR=qos_profile_sensor_data
wall=time.monotonic
def stamp(t):return t.sec+t.nanosec*1e-9
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def xy(p):
    return (p.position.x,p.position.y,yaw(p.orientation))
def pose(x,y,h):
    p=Pose()
    p.position.x,p.position.y=float(x),float(y)
    p.orientation=Quaternion(z=math.sin(h/2),w=math.cos(h/2))
    return p
def twist(v=0,w=0):
    t=Twist()
    t.linear.x,t.angular.z=float(v),float(w)
    return t
class Component(Node):
    def __init__(self,name):
        super().__init__(name)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
    def every(self,interval,fn):
        return self.create_timer(interval,fn,clock=self.steady)
    def sim(self):return self.get_clock().now().nanoseconds/1e9
    def sub(self,typ,topic,callback,qos=5):
        return self.create_subscription(typ,topic,callback,qos)
    def pub(self,typ,topic,qos=5):return self.create_publisher(typ,topic,qos)
    def close(self):pass
def spin(node):
    """The events executor wakes only for ready callbacks, a large saving at sensor rates."""
    executor=EventsExecutor()
    executor.add_node(node)
    try:executor.spin()
    finally:executor.shutdown()
def run(cls):
    rclpy.init()
    n=cls()
    try:spin(n)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        n.close()
        n.destroy_node()
        rclpy.try_shutdown()
