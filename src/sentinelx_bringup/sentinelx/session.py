# SPDX-License-Identifier: Apache-2.0
"""Keep one SentinelX stack running, and start it again with another warehouse when the mission asks for that.

Every process reads its warehouse once, and wheel odometry cannot be set back to zero. So a new environment gets new
processes: Gazebo with the new world, and the robot back at its start, where mapping has to begin.
"""
import functools,json,os,shutil,signal,subprocess,sys,tempfile,time
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from .control import audit
SHARE=Path(get_package_share_directory('sentinelx_bringup'))
MODES=['nav2','mapping','pid_baseline']

def catalogue():
    """The warehouses that can be loaded, by name. A browser can only send one of these names, never a path."""
    return {'west':SHARE/'config/facility.yaml',**{p.stem:p for p in sorted((SHARE/'config/environments').glob('*.yaml'))}}
def survey(name):
    """One warehouse by its name, checked. Raises ValueError with the reason when it cannot be loaded."""
    path=catalogue().get(name) if isinstance(name,str) else None
    if path is None:raise ValueError('Unknown environment')
    try:f=yaml.safe_load(path.read_text());bad=audit(f)
    except (OSError,yaml.YAMLError,TypeError,ValueError,AttributeError) as exc:raise ValueError(f'{path.name} cannot be read: {exc}') from exc
    if bad:raise ValueError(f'{path.name}: '+', '.join(bad[:3]))
    return f
@functools.lru_cache(maxsize=1)
def describe():
    """Name and description of every warehouse, for the Command Center."""
    out=[]
    for key in catalogue():
        try:f=survey(key);out.append(dict(id=key,name=f.get('name',key),about=f.get('about',''),checkpoints=len(f['route']),ready=True))
        except ValueError as exc:out.append(dict(id=key,name=key,about=str(exc)[:200],checkpoints=0,ready=False))
    return out

def arguments():
    """Launch arguments with their defaults, shared by sentinelx.launch.py and stack.launch.py."""
    rev='west' if (SHARE/'resources/maps/west/revision.json').exists() else ''
    data=os.getenv('SX_DATA',str(Path.home()/'.local/share/sentinelx'))
    return dict(environment='west',explore='false',locate='true',gyro='true',world='west',gazebo='true',rviz='true',web='true',scenario='clear',seed='7',x='0.0',y='0.0',yaw='0.0',data_dir=data,config=str(SHARE/'config/facility.yaml'),navigation_mode='nav2',map='',revision=rev,frontier='true',port='8080')
def declare():
    from launch.actions import DeclareLaunchArgument
    def choices(k,v):return list(catalogue()) if k=='environment' else MODES if k=='navigation_mode' else ['true','false'] if v in ('true','false') else None
    return [DeclareLaunchArgument(k,default_value=v,choices=choices(k,v)) for k,v in arguments().items()]

def owned(marker):
    """Processes that carry this marker in their environment, so never those of another simulation."""
    found=[]
    for d in Path('/proc').iterdir():
        if not d.name.isdigit() or int(d.name)==os.getpid():continue
        try:
            line=(d/'cmdline').read_bytes()
            if line and b'ros2-daemon' not in line and marker.encode() in (d/'environ').read_bytes().split(b'\0'):found.append(int(d.name))
        except OSError:continue
    return found

class Session:
    def __init__(self,args):
        self.args=args
        self.folder=Path(tempfile.mkdtemp(prefix='sentinelx-'))
        # The mission writes the wanted environment here. The path also marks the processes that belong to this session.
        self.request=self.folder/'environment.json'
        self.child=None;self.ending=False
    def finish(self,*_):self.ending=True
    def command(self):
        # Only a non-interactive launch passes a stop signal on to its programs. Otherwise it expects a terminal to do that.
        # It refuses an argument without a value. An empty one equals its default there.
        return ['ros2','launch','--noninteractive',str(SHARE/'launch/stack.launch.py'),*[f'{k}:={v}' for k,v in self.args.items() if v!='']]
    def start(self):
        self.child=subprocess.Popen(self.command(),env={**os.environ,'SX_SWITCH':str(self.request)},start_new_session=True)
    def stop(self):
        """End every process of this stack. Its launch goes first and ends the others in order, the rest is for stragglers."""
        if not self.child:return
        marker='SX_SWITCH='+str(self.request)
        for sig,limit,ordered in [(signal.SIGINT,20,True),(signal.SIGINT,6,False),(signal.SIGTERM,4,False),(signal.SIGKILL,3,False)]:
            left=owned(marker)
            if not left:break
            if ordered:left=[self.child.pid] if self.child.poll() is None else []
            for pid in left:
                try:os.kill(pid,sig)
                except ProcessLookupError:pass
            end=time.monotonic()+limit
            while (left or not ordered) and owned(marker) and time.monotonic()<end:
                self.child.poll();time.sleep(.2)
        self.child.poll();self.child=None
    def requested(self):
        """The environment the mission asked for, once. Anything that is not in the catalogue is dropped."""
        try:text=self.request.read_text()
        except FileNotFoundError:return None
        self.request.unlink()
        try:name=json.loads(text)['environment']
        except (ValueError,KeyError,TypeError):return None
        return name if isinstance(name,str) and name in catalogue() else None
    def switch(self,name):
        print(f'Changing the environment to {name}. Gazebo and the robot software start again.',flush=True)
        self.stop()
        # A fresh start in mapping mode at the origin. Windows, seed, port and data folder stay as they were launched.
        fresh={k:v for k,v in arguments().items() if k in ('world','scenario','x','y','yaw','config','map')}
        self.args.update(fresh,environment=name,explore='true',navigation_mode='mapping',revision='')
        if not self.ending:self.start()
    def run(self):
        """Returns when the stack ends by itself or after a stop signal."""
        try:
            self.start()
            while not self.ending:
                code=self.child.poll()
                if code is not None:
                    print(f'The stack ended by itself, code {code}.',flush=True);return code
                name=self.requested()
                if name:self.switch(name)
                time.sleep(.25)
            return 0
        finally:
            self.stop();shutil.rmtree(self.folder,ignore_errors=True)

def main():
    session=Session(json.loads(sys.argv[1]))
    # Ctrl+C reaches this process more than once. It only sets a flag, so the orderly stop is never interrupted.
    for s in (signal.SIGINT,signal.SIGTERM):signal.signal(s,session.finish)
    sys.exit(session.run())
if __name__=='__main__':main()
