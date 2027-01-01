# SPDX-License-Identifier: Apache-2.0
"""One asynchronous Nav2 action at a time, even during cancellation."""
import os,signal,subprocess
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from .common import wall,pose,SHARE
from .maps import revision

class Watch:
    """Ask one Nav2 lifecycle manager whether all of its servers are active."""
    def __init__(self,node,group):
        self.client=node.create_client(Trigger,f'/manage_{group}/is_active')
        self.active=False;self.asked=None;self.alive=wall();self.restarts=0
        node.every(.7,self.poll)
    def poll(self):
        if not self.client.service_is_ready():self.active=False;self.asked=None;return
        if self.asked and not self.asked.done():
            if wall()-self.asked_at>3:self.active=False;self.asked=None
            return
        if self.asked:self.active=self.asked.exception() is None and self.asked.result().success
        self.asked=self.client.call_async(Trigger.Request());self.asked_at=wall()
        if self.active:self.alive=wall();self.restarts=0
    def silence(self):
        """Seconds since the last confirmation."""
        return wall()-self.alive

class Navigator:
    def __init__(self,node):
        self.node=node
        self.client=ActionClient(node,NavigateToPose,'navigate_to_pose')
        self.status='idle'
        self.goal=None
        self.reason=''
        self.remaining=-1.
        self.recoveries=0
        self.handle=None
        self.cancelled=False
        # An action server answers discovery before its lifecycle node is active.
        self.watch=Watch(node,'navigation')
    @property
    def ready(self):return self.watch.active and self.client.server_is_ready()
    @property
    def busy(self):return self.status in ['requesting','active','canceling','unconfirmed']
    def start(self,target):
        if self.busy or not self.ready:return False
        msg=NavigateToPose.Goal()
        msg.pose.header.frame_id='map'
        msg.pose.header.stamp=self.node.get_clock().now().to_msg()
        msg.pose.pose=pose(*target)
        self.status='requesting'
        self.cancelled=False
        self.goal=target
        self.reason=''
        self.recoveries=0
        self.remaining=-1.
        self.sent=wall()
        self.client.send_goal_async(msg,feedback_callback=self.feedback).add_done_callback(self.accept)
        return True
    def feedback(self,m):
        self.remaining=m.feedback.distance_remaining
        self.recoveries=m.feedback.number_of_recoveries
    def accept(self,f):
        try:
            h=f.result()
            if not h.accepted:
                self.status='rejected'
                self.reason='Nav2 rejected goal'
                return
            self.handle=h
            h.get_result_async().add_done_callback(self.finish)
            if self.cancelled:h.cancel_goal_async()
            else:self.status='active'
        except Exception as exc:self.status='unconfirmed';self.reason=str(exc)
    def finish(self,f):
        try:
            r=f.result()
            self.status={GoalStatus.STATUS_SUCCEEDED:'succeeded',GoalStatus.STATUS_CANCELED:'canceled'}.get(r.status,'failed')
            self.reason=r.result.error_msg
            self.handle=None
        except Exception as exc:self.status='unconfirmed';self.reason=str(exc)
    def cancel(self):
        if not self.busy or self.cancelled:return
        self.status='canceling'
        self.cancelled=True
        self.sent=wall()
        if self.handle:self.handle.cancel_goal_async()
    def overdue(self):
        return self.busy and (self.status=='unconfirmed' or wall()-self.sent>(8 if self.status!='active' else 150))

class Pipeline:
    """Map source and Nav2 servers as two process groups, so Nav2 can restart without losing localization."""
    def __init__(self):self.groups={}
    def stop(self,*parts):
        running=[g for g in (self.groups.pop(k,None) for k in parts or list(self.groups)) if g and g.poll() is None]
        # ros2 launch escalates to SIGTERM and SIGKILL by itself.
        for g in running:os.killpg(g.pid,signal.SIGINT)
        for g in running:
            try:g.wait(timeout=18)
            except subprocess.TimeoutExpired:os.killpg(g.pid,signal.SIGKILL);g.wait(timeout=5)
    def run(self,part,mode,rev):
        self.groups[part]=subprocess.Popen(['ros2','launch',str(SHARE/'launch/pipeline.launch.py'),'mode:='+mode,'revision:='+(rev or 'live'),'part:='+part],start_new_session=True)
    def start(self,mode,rev):
        if mode=='nav2':revision(rev)
        self.stop()
        if mode!='pid_baseline':
            self.run('map',mode,rev);self.run('navigation',mode,rev)
    def restart(self,part,mode,rev):
        self.stop(part);self.run(part,mode,rev)
