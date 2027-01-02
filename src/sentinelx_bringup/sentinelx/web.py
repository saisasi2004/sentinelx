# SPDX-License-Identifier: Apache-2.0
"""Local-only UI. Network/SQLite work never runs on the safety executor."""
import asyncio,json,threading,base64,io,csv,re
from collections import deque
from fastapi import FastAPI,WebSocket,HTTPException,Request
from fastapi.responses import FileResponse,Response
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware
import uvicorn
from rosidl_runtime_py.convert import message_to_ordereddict
from tf2_ros import Buffer,TransformListener,TransformException
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid,Path as RosPath,Odometry
from sensor_msgs.msg import CompressedImage,LaserScan,BatteryState
from sentinelx_interfaces.msg import (DetectionArray,MissionState,SafetyStatus,MissionMetrics,MappingStatus,LocalizationStatus,NavigationStatus,Incident,EvaluationStatus,OdometryStatus)
from std_msgs.msg import String
from sentinelx_interfaces.srv import Command
from .common import *
from .control import Graph,transform
from .records import Ledger,summary
from .maps import revision
from .session import describe
from .settings import SPEC

class Link(Component):
    def __init__(self):
        super().__init__('command_center')
        self.lock=threading.Lock();self.events=deque(maxlen=60)
        self.data={};self.seen={};self.frames={};self.grids={};self.rates={}
        self.services_={k:self.create_client(Command,'/sentinel/'+k) for k in ['emergency','command']}
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.mode='';self.key='';self.revision=''
        for key,typ in dict(state=MissionState,safety=SafetyStatus,metrics=MissionMetrics,mapping=MappingStatus,localization=LocalizationStatus,navigation=NavigationStatus,detections=DetectionArray,incidents=Incident,evaluation=EvaluationStatus,odometry=OdometryStatus,battery=BatteryState).items():
            self.sub(typ,'/sentinel/'+key,lambda m,k=key:self.message(k,m),2)
        for k in ['raw','annotated']:self.sub(CompressedImage,'/sentinel/'+k,lambda m,k=k:self.frame(k,m),1)
        for k,t in [('map','/map'),('global','/global_costmap/costmap'),('local','/local_costmap/costmap')]:
            self.sub(OccupancyGrid,t,lambda m,k=k:self.grid(k,m),LATCH)
        for k in ['plan','local_plan','trajectory']:
            self.sub(RosPath,('/sentinel/' if k=='trajectory' else '/')+k,lambda m,k=k:self.path(k,m),2)
        self.sub(String,'/sentinel/settings',lambda m:self.put('settings',json.loads(m.data)),LATCH)
        self.sub(LaserScan,'/scan',self.scan,SENSOR)
        self.sub(Odometry,'/odom',lambda m:self.put('odom',xy(m.pose.pose)),SENSOR)
        self.every(2,self.diagnostics)
    def diagnostics(self):
        self.put('health',dict(publishers=[n.node_name for n in self.get_publishers_info_by_topic('/cmd_vel')],nodes=sorted(self.get_node_names()),sim=self.sim(),load=os.getloadavg()[0]))
    def put(self,k,v):
        with self.lock:
            now=wall();prev=self.seen.get(k)
            if prev and now>prev:self.rates[k]=round(.85*self.rates.get(k,0)+.15/min(100,max(.01,now-prev)),1)
            self.data[k]=v;self.seen[k]=now
    def frame(self,k,m):
        self.frames[k]=bytes(m.data)
        if k=='raw':self.put('camera',stamp(m.header.stamp))
    def message(self,k,m):
        d=message_to_ordereddict(m)
        if k=='battery':d={'percentage':m.percentage,'charging':m.power_supply_status==1}
        if k=='state':
            self.mode=m.mode
            key=(m.state,m.reason,m.checkpoint)
            if self.key!=key:
                self.events.appendleft([time.time(),m.state,m.reason or m.checkpoint]);self.key=key
        if k=='localization' and self.revision!=m.revision:
            if self.revision:
                with self.lock:
                    for x in ['map','local','global','plan','local_plan','trajectory']:self.data.pop(x,None)
                    self.grids.clear()
            self.revision=m.revision
        if k=='incidents':self.events.appendleft([time.time(),'Incident',m.kind])
        self.put(k,d)
    def frame_pose(self,header):
        if header.frame_id=='map':return (0.,0.,0.)
        try:
            frame='odom' if self.mode=='pid_baseline' else 'map'
            t=self.tf.lookup_transform(frame,header.frame_id,Time.from_msg(header.stamp)).transform
            v=(t.translation.x,t.translation.y,yaw(t.rotation))
            return transform(json.loads(os.getenv('SX_SPAWN','[0,0,0]')),v) if frame=='odom' else v
        except TransformException:return None
    def path(self,k,m):
        t=self.frame_pose(m.header)
        if t is not None:self.put(k,[transform(t,xy(p.pose))[:2] for p in m.poses[:1200]])
    def scan(self,m):
        t=self.frame_pose(m.header)
        if t is None:return
        self.put('scan',[transform(t,(d*math.cos(m.angle_min+i*m.angle_increment),d*math.sin(m.angle_min+i*m.angle_increment),0))[:2] for i,d in enumerate(m.ranges) if m.range_min<=d<=m.range_max])
    def grid(self,k,m):
        t=self.frame_pose(m.header)
        if t is None:return
        grid=dict(origin=transform(t,xy(m.info.origin)),resolution=m.info.resolution,w=m.info.width,h=m.info.height,cells=base64.b64encode(m.data.tobytes()).decode(),serial=wall())
        self.grids[k]=grid;self.put(k,grid['serial'])
    def snapshot(self):
        with self.lock:
            return dict(**self.data,age={k:round(wall()-v,2) for k,v in self.seen.items()},events=list(self.events),rates=self.rates.copy())
    async def command(self,c,args):
        client=self.services_['emergency' if c in ('estop','reset') else 'command']
        if not client.service_is_ready():raise ValueError('ROS service unavailable')
        future=client.call_async(Command.Request(command=c,arguments=json.dumps(args,allow_nan=False)))
        for _ in range(200):
            if future.done():
                r=future.result()
                if not r.accepted:raise ValueError(r.detail)
                return r.detail
            await asyncio.sleep(.018)
        raise ValueError('Acknowledgment timed out, verify robot state')

def create_app(link,db,port):
    app=FastAPI(docs_url=None,redoc_url=None,openapi_url=None)
    app.add_middleware(TrustedHostMiddleware,allowed_hosts=['127.0.0.1','localhost'])
    origins={f'http://{h}:{port}' for h in ['127.0.0.1','localhost']}
    owner=None;started=time.time()
    @app.middleware('http')
    async def guard(req:Request,call_next):
        if req.method!='GET' and (req.headers.get('origin') not in origins or req.headers.get('x-sentinel')!='local'):return Response(status_code=403)
        if int(req.headers.get('content-length','0'))>8192:return Response(status_code=413)
        res=await call_next(req)
        # Without this a browser may keep showing an older page for hours. It still caches, but asks first.
        res.headers.setdefault('Cache-Control','no-cache')
        return res
    @app.get('/api/config')
    def config():
        graph=Graph(F)
        maps=[]
        labels=json.loads((DATA/'labels.json').read_text()) if (DATA/'labels.json').exists() else {}
        for root in [DATA/'maps',SHARE/'resources/maps']:
            for m in root.glob('*/revision.json'):
                try:
                    revision(m.parent.name);meta=json.loads(m.read_text())
                    maps.append(dict(id=m.parent.name,label=labels.get(m.parent.name,''),created=meta['created'],resolution=meta['resolution'],origin=meta['origin'],packaged=root!=DATA/'maps'))
                except (ValueError,KeyError,OSError):continue
        return dict(facility={k:v for k,v in F.items() if k!='keepouts'},nodes=graph.nodes,edges=[[a,b] for a in graph.adj for b in graph.adj[a] if a<b],maps=sorted(maps,key=lambda m:-m['created']),parameters=SPEC,environments=describe(),environment=os.getenv('SX_ENVIRONMENT','west'),started=started,frontier=os.getenv('SX_FRONTIER','true')=='true')
    @app.get('/api/grid/{key}')
    def grid(key:str):
        if key not in link.grids:raise HTTPException(404)
        return link.grids[key]
    @app.get('/api/camera/{key}')
    def frame(key:str):
        if key not in link.frames:raise HTTPException(404)
        return Response(link.frames[key],media_type='image/jpeg',headers={'Cache-Control':'no-store'})
    @app.get('/api/image/{name}')
    def evidence(name:str):
        if not re.fullmatch(r'[a-f0-9]{32}\.jpg',name) or not (DATA/'evidence'/name).is_file():raise HTTPException(404)
        return FileResponse(DATA/'evidence'/name)
    @app.get('/api/history/{key}')
    def history(key:str):return db.history(key)
    @app.post('/api/incidents/{key}/{status}')
    def update(key:str,status:str):
        try:return db.update(key,status)
        except ValueError as exc:raise HTTPException(409,str(exc))
    @app.get('/api/records/{table}')
    def records(table:str,format:str='json',q:str='',status:str='',revision:str='',kind:str='',zone:str='',severity:str='',run:str='',date:str=''):
        if table not in ['incidents','runs']:raise HTTPException(404)
        fields=dict(status=status,revision=revision,kind=kind,zone=zone,severity=severity,run=run)
        rows=[r for r in db.rows(table) if all(not v or r.get(k)==v for k,v in fields.items()) and q.lower() in json.dumps(r).lower() and (not date or time.strftime('%Y-%m-%d',time.localtime(r.get('last',r.get('start'))))==date)]
        if format=='csv':
            buf=io.StringIO()
            out=csv.DictWriter(buf,fieldnames=sorted({k for row in rows for k in row}))
            out.writeheader();out.writerows(rows)
            return Response(buf.getvalue(),media_type='text/csv')
        return rows
    @app.get('/api/summary')
    def compare(scenario:str=''):return summary([r for r in db.rows('runs') if not scenario or r.get('scenario')==scenario])
    @app.websocket('/ws')
    async def ws(sock:WebSocket):
        nonlocal owner
        if sock.headers.get('origin') not in origins:await sock.close(code=1008);return
        await sock.accept()
        async def feed():
            while True:
                await sock.send_json(link.snapshot());await asyncio.sleep(.23)
        task=asyncio.create_task(feed())
        try:
            while True:
                raw=await sock.receive_text()
                if len(raw)>4096:break
                ident=None
                try:
                    req=json.loads(raw)
                    if not isinstance(req,dict):raise ValueError('Invalid command')
                    ident=req['id'];c=req['command'];args=req.get('args',{})
                    if not isinstance(c,str) or not isinstance(args,dict) or not isinstance(ident,int):raise ValueError('Invalid command')
                    if c=='manual':
                        if owner and owner is not sock:raise ValueError('Another operator has control')
                        owner=sock
                    if c=='drive' and owner is not sock:raise ValueError('Request manual ownership')
                    detail=await link.command(c,args)
                    if c in ['pause','cancel','estop']:owner=None
                    await sock.send_json(dict(id=ident,ok=True,detail=detail))
                except (KeyError,ValueError,TypeError) as e:
                    if owner is sock and isinstance(req,dict) and req.get('command')=='manual':owner=None
                    await sock.send_json(dict(id=ident,ok=False,detail=str(e)))
        except Exception as exc:link.get_logger().debug(str(exc))
        finally:
            task.cancel()
            if owner is sock:
                owner=None
                try:await link.command('pause',{})
                except ValueError:pass
    # colcon --symlink-install leaves links to the source tree here.
    app.mount('/',StaticFiles(directory=SHARE/'web',html=True,follow_symlink=True),name='ui')
    return app

def main():
    rclpy.init()
    link=Link();port=int(os.getenv('SX_PORT',8080))
    threading.Thread(target=spin,args=(link,),daemon=True).start()
    try:uvicorn.run(create_app(link,Ledger(),port),host='127.0.0.1',port=port,access_log=False,ws_max_size=8192)
    finally:rclpy.try_shutdown()
