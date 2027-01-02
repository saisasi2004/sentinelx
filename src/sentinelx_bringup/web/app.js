// SPDX-License-Identifier: Apache-2.0
import {mount,dispose,draw,resetGoal} from './map.js?v=2'
import {bars,clearance,dots,plan} from './charts.js?v=2'
const $=s=>document.querySelector(s),$$=s=>[...document.querySelectorAll(s)]
const esc=x=>String(x??'—').replace(/[&<>"']/g,k=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[k]))
const fmt=(n,u='',d=2)=>Number.isFinite(n)?n.toFixed(d).replace(/^-(0\.?0*)$/,'$1')+u:'—'
const time=x=>new Date(x*1000).toLocaleTimeString()
const icon=name=>'<i aria-hidden="true" style="--svg:url(icons/'+name+'.svg)"></i>'
const btn=(id,title,img='',cls='')=>'<button id="'+id+'" class="'+cls+'" title="'+title+'" aria-label="'+title+'">'+(img?icon(img):'')+(cls==='icon'?'':title)+'</button>'
const row=(k,v)=>'<div class="row"><span>'+esc(k)+'</span><strong>'+esc(v)+'</strong></div>'
const card=(s,b,extra='')=>'<section class="card"><div class="heading"><h2>'+s+'</h2>'+extra+'</div><div class="body">'+b+'</div></section>'
const set=(k,v)=>{const el=$('#'+k);if(el&&el.textContent!==String(v))el.textContent=v}
const click=(id,fn)=>{let el=$('#'+id);if(el)el.onclick=fn}
const get=async path=>{let r=await fetch('/api/'+path);if(!r.ok)throw Error('Could not load '+path);return r.json()}
const pages={overview:['Mission Control','panels-top-left'],mapping:['Mapping','map'],navigation:['Navigation','navigation'],perception:['Perception','camera'],incidents:['Incidents','siren'],analytics:['Benchmark Lab','chart-no-axes-combined'],manual:['Manual drive','gamepad-2'],settings:['Diagnostics','sliders-horizontal']}
let t={age:{}},cfg,records=[],runs=[],ws,request=0,retry=500,route='',freeze=false,raw=false,driving,point,notice,manual=false,granted=0,lastFrame,lastEvent,lastPacket=0,online=false,filter='',sort=['last',-1],page=0,site,corner,scenario='',moving
const pending=new Map()
function say(s){clearTimeout(notice);$('#notice').hidden=false;set('notice',s);notice=setTimeout(()=>$('#notice').hidden=true,4200)}
function send(command,args={}){
 if(!online||ws.readyState!==1){say('Command Center disconnected');return}
 const id=++request
 if(command!=='drive')say('Requesting '+command+'…')
 const timer=setTimeout(()=>{pending.delete(id);say('No confirmation. Check robot state.')},6500)
 pending.set(id,{command,args,timer});ws.send(JSON.stringify({command,args,id}))
}
function connect(){
 ws=new WebSocket('ws://'+location.host+'/ws')
 ws.onopen=()=>{if(lastPacket)refresh()}  // after a break the server may have another warehouse
 ws.onmessage=e=>{
  let m=JSON.parse(e.data)
  if('id'in m){
   let req=pending.get(m.id);if(!req)return
   pending.delete(m.id);clearTimeout(req.timer)
   if(m.ok&&req.command==='manual'){manual=true;granted=Date.now()}
   if(m.ok&&req.command==='environment')moving={name:environments().find(e=>e.id===req.args.name)?.name,at:Date.now()}
   if(m.ok&&['label','site'].includes(req.command))refresh()
   if(req.command!=='drive'||!m.ok)say((m.ok?'Accepted · ':'Declined · ')+m.detail)
   return
  }
  const before=JSON.stringify(t.settings)
  lastPacket=Date.now();online=true;retry=500;t=m
  if(JSON.stringify(t.settings)!==before){site=null;drafted();if(t.settings&&$('#parameters'))for(const [k,v] of Object.entries(t.settings.settings))$('#parameters').elements[k].value=v}
  // A status sent just before the switch can arrive after its confirmation.
  if(t.state?.state!=='MANUAL'&&Date.now()-granted>1500)manual=false
  if(t.events[0]?.[0]!==lastEvent){lastEvent=t.events[0]?.[0];refresh()}
  update()
 }
 ws.onclose=()=>{online=false;manual=false;release();update();setTimeout(connect,retry);retry=Math.min(moving?1500:9000,retry*1.7)}
}
const loaded=()=>JSON.parse(t.metrics?.metrics_json||'{}')
const environments=()=>cfg?.environments||[]
const environmentOptions=()=>environments().map(e=>'<option value="'+esc(e.id)+'"'+(e.id===cfg.environment?' selected':'')+(e.ready?'':' disabled')+'>'+esc(e.name)+(e.id===cfg.environment?' · loaded now':'')+'</option>').join('')||'<option value="">Restart SentinelX to see the list</option>'
const steps={explore:'Explore the warehouse',save:'Save the map',load:'Load the map',locate:'Find the robot on it',patrol:'Check the checkpoints'}
function about(){const e=environments().find(e=>e.id===$('#environment')?.value);html('about',e?esc(e.about)+(e.ready?'. '+e.checkpoints+' checkpoints.':''):'')}
function progress(q){
 const keys=Object.keys(steps),at=q.step==='done'?keys.length:keys.indexOf(q.step)
 return (at<0?'':keys.map((k,i)=>row((i+1)+'. '+steps[k],i<at?'Done':i===at?'Running':'Waiting')).join(''))
  +(q.map?row('Map',q.map):'')+(q.skipped?.length?row('Not reachable, skipped',q.skipped.join(', ')):'')+(q.note?'<p>'+esc(q.note)+'</p>':'')
}
const fresh=(name,limit=1.2)=>online&&t.age[name]<limit&&Date.now()-lastPacket<1500
function theme(v){document.documentElement.classList.toggle('light',v==='light');$('#theme').innerHTML=icon(v==='light'?'moon':'sun');localStorage.theme=v;draw()}
theme(localStorage.theme||'dark')
$('#menu').innerHTML=icon('panel-left')
$('#stop').innerHTML=icon('octagon-alert')+'E-stop'
click('menu',()=>document.body.classList.toggle('collapsed'));click('theme',()=>theme(localStorage.theme==='light'?'dark':'light'))
click('stop',()=>{release();send('estop')})
$('nav').innerHTML=Object.entries(pages).map(([id,[s,i]])=>'<a href="#'+id+'" title="'+s+'" aria-label="'+s+'">'+icon(i)+'<span>'+s+'</span></a>').join('')
$('nav').onclick=()=>{if(innerWidth<761)document.body.classList.remove('collapsed')}
function renderMap(){return '<section class="card map"><div class="heading"><h2>Facility map</h2><small id="maptype"></small></div><div class="plot"><canvas aria-label="Facility plan in metres, north up"></canvas><div class="tools">'+[['layers','Layers','layers'],['plus','Zoom in','plus'],['minus','Zoom out','minus'],['fit','Fit map','maximize'],['follow','Follow robot','crosshair']].map(x=>btn(...x,'icon')).join('')+'</div><div class="layers" hidden></div></div><div class="legend"><span><b></b>Checkpoint</span><span style="color:var(--good)">● LiDAR</span><span style="color:var(--warn)">● Observation</span><span>▧ Reference plan</span></div></section>'}
const camera=()=>'<section class="card"><div class="heading"><h2>Robot camera</h2><a class="text" href="#perception" aria-label="Open perception">'+icon('arrow-up-right')+'</a></div><div class="cam">Waiting for video<img alt="Robot RGB camera" hidden><small id="video">Waiting</small></div></section>'
const robot=()=>card('Robot status','<div id="robot"></div>')
const stat=(k,s,i)=>'<div class="metric"><label>'+icon(i)+s+'</label><div class="value" id="'+k+'">—</div><div class="sub" id="'+k+'Hint"></div></div>'
const poseTool=()=>'<p>Tap the map to select a position. Heading is counterclockwise from east.</p><div class="hstack"><strong id="coords">No point selected</strong><label>Heading ° <input id="angle" type="number" min="-180" max="180" value="0" style="width:90px"></label></div>'
const options=list=>list.map(v=>'<option>'+esc(v)+'</option>').join('')
const mapOptions=()=>cfg.maps.map(m=>'<option value="'+esc(m.id)+'">'+esc(m.id+(m.label?' · '+m.label:''))+'</option>').join('')||'<option value="">No saved maps</option>'
function render(){
 release();dispose();freeze=false;point=null;corner=null;page=0;lastFrame=null;filter=''
 route=location.hash.slice(1);if(!Object.hasOwn(pages,route))route='overview'
 for(let a of $$('nav a'))a.classList.toggle('active',a.hash==='#'+route)
 $('h1').textContent=pages[route][0]
 $('#controls').innerHTML=btn('start','Start patrol','play','primary')+btn('pause','Pause','circle-pause')+btn('home','Return','house')+btn('end','End mission','x')
 const actions={start:()=>send('start'),pause:()=>send('pause'),home:()=>send('home'),end:()=>send('cancel')}
 let body=''
 if(route==='overview'){
  body='<div class="stats">'+stat('battery','Battery','battery-full')+stat('coverage','Coverage','route')+stat('incident','Open incidents','triangle-alert')+stat('safety','Safety','shield-check')+'</div><div class="workspace">'+renderMap()+'<div class="stack">'+camera()+robot()+'</div></div><div class="pair">'+card('Mission timeline','<div id="timeline"></div>')+card('Recent incidents','<div id="recent"></div>','<a href="#incidents" class="text">View all</a>')+'</div>'
 }
 if(['navigation','mapping'].includes(route)){
  let tools=route==='mapping'?card('Environment','<p>Choose a warehouse. Gazebo opens again with it. The robot then explores it, saves the map and drives to every checkpoint by itself.</p><div class="hstack"><select aria-label="Environment" id="environment">'+environmentOptions()+'</select>'+btn('switch','Load environment','','primary')+'</div><p id="about"></p><div id="progress"></div><div class="actions">'+btn('inspect','Explore and check')+'</div><p>Use the second button to go on after a pause, or after <b>Start SLAM</b>.</p>')+card('Map library','<div class="hstack"><select aria-label="Saved revision" id="rev">'+mapOptions()+'</select>'+btn('load','Load map')+'</div><p>Switch pipelines only when stationary. Start live mapping at the survey origin.</p><div class="hstack">'+btn('mapping','Start SLAM')+btn('survey','Guided survey')+btn('explore','Explore')+'</div><p>Pause to end exploration and save a new revision.</p><div class="hstack"><input id="name" aria-label="New map name" placeholder="Revision name" maxlength="48">'+btn('save','Save map')+'</div><div id="library"></div><div class="hstack"><input id="label" aria-label="Label for the selected map" placeholder="Label for selected map" maxlength="40">'+btn('relabel','Set label')+'</div>')+card('Initial pose',poseTool()+'<div class="actions">'+btn('origin','Use origin')+btn('initial','Set pose','','primary')+'</div><div id="metadata"></div>')+card('Site editor','<p>Select a map point, then stage an item. Nothing reaches the robot until you save.</p><div class="hstack"><input id="item" placeholder="Name, e.g. BayA" maxlength="24" aria-label="Item name">'+btn('addPoint','Add waypoint')+'</div><div class="hstack">'+btn('setCorner','Set first corner')+btn('addZone','Add keepout')+'</div><div class="hstack"><select id="stop-key" aria-label="Checkpoint to append"></select>'+btn('addStop','Append to route')+'</div><div id="draft"></div><div class="actions">'+btn('commit','Validate and save','','primary')+btn('discard','Discard')+'</div>'):
  card('Destination',poseTool()+'<div class="actions">'+btn('goal','Send goal','navigation','primary')+btn('cancel','Cancel')+'</div><p>Or go to a checkpoint. The PID baseline accepts checkpoints only.</p><div class="hstack"><select aria-label="Named destination" id="waypoint"></select>'+btn('waypointGo','Go')+'</div><div id="feedback"></div>')+card('Navigation mode','<div class="hstack"><select aria-label="Navigation revision" id="rev">'+mapOptions()+'</select>'+btn('load','Nav2')+btn('pid','PID baseline')+'</div><p>Changing mode ends the current run. Return to the origin before enabling odometry.</p>')
  body='<div class="workspace wide">'+renderMap()+'<div class="stack">'+tools+robot()+'</div></div>'
  Object.assign(actions,{switch:()=>{const k=$('#environment').value,e=environments().find(e=>e.id===k);if(e&&confirm('Load '+e.name+'? This simulation ends and Gazebo opens again with the new warehouse. A live map that is not saved is lost.'))send('environment',{name:k})},inspect:()=>send('inspect'),relabel:()=>send('label',{revision:$('#rev').value,label:$('#label').value.trim()}),
   addPoint:()=>stage('waypoints',()=>[...point,(+$('#angle').value||0)*Math.PI/180]),
   setCorner:()=>{if(!point)return say('Select a point on the map');corner=point;say('First corner set. Select the opposite corner.')},
   addZone:()=>{if(!corner)return say('Set the first corner');stage('keepouts',()=>[0,1].map(i=>Math.min(corner[i],point[i])).concat([0,1].map(i=>Math.max(corner[i],point[i]))));corner=null},
   addStop:()=>{draft().route.push($('#stop-key').value);drafted()},
   discard:()=>{site=null;corner=null;drafted()},
   commit:()=>{if(confirm('Check this site against the map and save it for '+t.localization.revision+'?'))send('site',draft())},
   origin:()=>{point=[0,0];set('coords','0.00, 0.00 m');$('#angle').value=0},load:()=>change('nav2'),mapping:()=>change('mapping'),pid:()=>change('pid_baseline'),save:()=>send('save',{revision:$('#name').value}),survey:()=>send('survey'),explore:()=>send('explore'),cancel:()=>send('cancel'),goal:()=>aim('goal'),initial:()=>aim('initial'),waypointGo:()=>{const k=$('#waypoint').value;send('goal',t.state.mode==='pid_baseline'?{waypoint:k}:{pose:places()[k]})}})
 }
 if(route==='perception'){
  body='<div class="workspace">'+camera()+'<div class="stack">'+card('Vision pipeline','<div class="actions">'+btn('feed',raw?'Show annotations':'Show raw')+btn('freeze','Freeze')+'</div><div id="detections"></div><p>Scores measure visual quality. Range is available for calibrated tags.</p>')+card('Recent evidence','<div id="recent"></div>')+'</div></div>'
  actions.feed=()=>{raw=!raw;lastFrame=null;set('feed',raw?'Show annotations':'Show raw')}
  actions.freeze=()=>{freeze=!freeze;set('freeze',freeze?'Go live':'Freeze')}
 }
 if(route==='incidents'){
  body=card('Evidence register','<form class="hstack" id="filters"><input name="q" placeholder="Search or run ID" aria-label="Search">'+['status','kind','severity','zone','revision'].map(k=>'<select name="'+k+'" aria-label="'+k+'"><option value="">All '+({status:'statuses',severity:'severities'}[k]||k+'s')+'</option>'+options([...new Set(records.map(r=>r[k]))])+'</select>').join('')+'<input type="date" aria-label="Date" name="date"><button>Apply</button></form><div id="list"></div>','<div class="actions"><a id="csv" download="incidents.csv">CSV</a><a id="json" download="incidents.json">JSON</a></div>')
 }
 if(route==='analytics'){
  const tried=[...new Set(runs.filter(r=>r.test).map(r=>r.scenario))]
  body=card('Nav2 and PID baseline','<div class="hstack"><label for="cases">Scenario</label><select id="cases"><option value="">All scenarios</option>'+tried.map(v=>'<option'+(v===scenario?' selected':'')+'>'+esc(v)+'</option>').join('')+'</select></div><div class="pair top"><div id="compare"></div><div id="spread"></div></div><p>Benchmark runs only, each dot is one run. Nav2 uses AMCL and the PID baseline uses wheel odometry, so this compares whole stacks, not controllers alone. Travel and time come from the robot. Error against truth and contacts come from Gazebo. A dash means not measured.</p>','<a class="accent" download="runs.json" href="/api/records/runs">Export runs</a>')+'<div class="workspace">'+renderMap()+card('Incident distribution','<div id="distribution"></div>')+'</div>'+card('Run history','<div id="runs"></div>')
 }
 if(route==='manual'){
  body='<div class="pair">'+camera()+'<div class="stack">'+card('Hold to drive','<p>Use arrow keys or hold a direction. Maximum speed 0.14 m/s. Release to stop.</p><div class="actions">'+btn('manual','Take control','gamepad-2','primary')+btn('exit','Exit manual')+'</div><div class="drive">'+['Up','Left','Down','Right'].map(d=>btn(d,d,'arrow-'+d.toLowerCase(),'icon')).join('')+'</div><div class="radar" id="radar"></div><div id="clearance"></div>')+robot()+'</div></div>'
  actions.manual=()=>send('manual');actions.exit=()=>{release();send('pause')}
 }
 if(route==='settings'){
  body='<div class="pair"><div class="stack">'+card('Scenario lab','<p>Simulation only. Pause before changing collision props.</p><div class="hstack"><select id="scenario" aria-label="Scenario">'+options(['clear',...Object.keys(cfg.facility.scenarios)])+'</select><label>Seed <input type="number" id="seed" value="7" min="0" style="width:90px"></label>'+btn('spawn','Apply')+'</div><p id="loaded" style="margin-top:12px"></p><div class="actions" style="margin-top:12px">'+btn('low','Low battery test')+btn('reset','Reset E-stop')+'</div>')+card('ROS graph','<div id="health"></div>')+card('Wheels and gyro','<div id="fusion"></div><p>The wheels measure the distance, the gyro measures the turning. When they disagree, a wheel slipped or something pushed the robot. The LiDAR then checks the position sooner.</p>')+robot()+card('Topic health','<div id="rates"></div><p>Rates are measured at the web subscriber, in wall time.</p>')+'</div>'+card('Parameters','<form id="parameters">'+parameters()+'<div class="actions">'+btn('apply','Apply settings','','primary')+btn('defaults','Fill defaults')+'</div></form><p>Applied only while stopped. The safety arbiter checks every value again.</p>')+'</div>'
  actions.defaults=()=>{for(const [k,v] of Object.entries(cfg.parameters))$('#parameters').elements[k].value=v.default}
  actions.spawn=()=>send('scenario',{kind:$('#scenario').value,seed:Number($('#seed').value)})
  actions.low=()=>send('low_battery');actions.reset=()=>confirm('Reset the latch and remain stopped?')&&send('reset')
 }
 $('#view').innerHTML='<p id="why" role="status" hidden></p>'+body
 for(let [id,fn] of Object.entries(actions))click(id,fn)
 if($('#parameters')){
  $('#defaults').type='button'
  const q=loaded();if(q.loaded){$('#scenario').value=q.loaded;$('#seed').value=q.loaded_seed}
  $('#parameters').onsubmit=e=>{e.preventDefault();send('configure',Object.fromEntries([...new FormData(e.target)].map(([k,v])=>[k,+v])))}
  $('#apply').onclick=null
 }
 if($('#cases'))$('#cases').onchange=e=>{scenario=e.target.value;populate()}
 if($('#rev'))$('#rev').onchange=library
 if($('#environment'))$('#environment').onchange=about
 if($('#filters'))$('#filters').onsubmit=e=>{e.preventDefault();page=0;filter=String(new URLSearchParams(new FormData(e.target)));list()}
 for(let b of $$('.drive button')){
  b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);hold(b.id)}
  b.onpointerup=b.onpointercancel=b.onlostpointercapture=release
 }
 mount(()=>[t,cfg,records,route==='mapping'?draft():t.settings,route==='mapping'?corner:null],p=>{
  if(['navigation','mapping'].includes(route)){point=p;set('coords',p.map(n=>fmt(n)).join(', ')+' m');return p}
  let r=records.find(r=>r.revision===t.localization?.revision&&Math.hypot(...(r.target||r.pose).slice(0,2).map((v,i)=>v-p[i]))<.3)
  if(r)detail(r)
  else for(const [key,[x,y]] of Object.entries(cfg.nodes))if(Math.hypot(p[0]-x,p[1]-y)<.26)say(key+' · '+x+', '+y+' m')
 },{Heatmap:route==='analytics',LiDAR:route!=='analytics',Trajectory:route!=='analytics'})
 populate();library();about();drafted();update();window.scrollTo(0,0)
}
function parameters(){
 const groups={}
 for(const [k,v] of Object.entries(cfg.parameters))(groups[v.group]??=[]).push([k,v])
 return Object.entries(groups).map(([g,list])=>'<fieldset><legend>'+esc(g)+'</legend>'+list.map(([k,v])=>'<div class="field"><label for="p-'+k+'">'+esc(k.replaceAll('_',' '))+'<small>'+esc(v.help)+'. '+v.min+' to '+v.max+', default '+v.default+'.</small></label><span><input id="p-'+k+'" name="'+k+'" type="number" required min="'+v.min+'" max="'+v.max+'" step="'+v.step+'" value="'+(t.settings?.settings[k]??v.default)+'"> '+esc(v.unit)+'</span></div>').join('')+'</fieldset>').join('')
}
// The editor works on a copy of the site the robot is using until the operator saves or discards it.
// The baseline drives on its route graph. Nav2 offers the racks and the operator's own waypoints.
const places=()=>t.state?.mode==='pid_baseline'?cfg.nodes:{...Object.fromEntries(cfg.facility.route.map(k=>[k,cfg.nodes[k]])),...t.settings?.waypoints}
const stored=()=>({waypoints:{...t.settings?.waypoints},keepouts:{...t.settings?.keepouts},route:[...(t.settings?.route||[])]})
function draft(){return site??=stored()}
function stage(kind,make){
 const name=$('#item').value.trim()
 if(!point)return say('Select a point on the map')
 if(!/^[A-Za-z][A-Za-z0-9_-]{0,23}$/.test(name))return say('Use a name of letters, digits, _ or -')
 draft()[kind][name]=make();$('#item').value='';drafted()
}
function drafted(){
 if(!$('#draft'))return
 const d=draft(),item=(kind,k,v)=>'<div class="row"><span>'+esc(v)+'</span><strong>'+esc(k)+'</strong><button class="icon" data-drop="'+kind+'|'+esc(k)+'" title="Remove '+esc(k)+'" aria-label="Remove '+esc(k)+'">'+icon('x')+'</button></div>'
 const key=$('#stop-key'),was=key.value
 key.innerHTML=options([...cfg.facility.route,...Object.keys(d.waypoints)]);if(was)key.value=was
 html('draft',Object.keys(d.waypoints).map(k=>item('waypoints',k,'Waypoint')).join('')+Object.keys(d.keepouts).map(k=>item('keepouts',k,'Keepout')).join('')+'<div class="row"><span>Route</span><strong>'+(d.route.length?d.route.map((k,i)=>'<button class="chip" data-drop="route|'+i+'" aria-label="Remove stop '+(i+1)+', '+esc(k)+'">'+esc(k)+' ×</button>').join(' '):'All racks in order')+'</strong></div>')
 draw()
}
document.addEventListener('click',e=>{
 const el=e.target.closest('[data-drop]');if(!el)return
 const [kind,k]=el.dataset.drop.split('|'),d=draft()
 if(kind==='route')d.route.splice(+k,1);else{delete d[kind][k];d.route=d.route.filter(v=>v!==k)}
 drafted()
})
function library(){
 const m=cfg?.maps.find(m=>m.id===$('#rev')?.value)
 html('library',m?row('Saved',new Date(m.created*1000).toLocaleString()+(m.packaged?' · Packaged':''))+row('Resolution',fmt(m.resolution,' m/cell'))+row('Origin · m / rad',m.origin.map(v=>fmt(v)).join(', ')):'')
}
function change(mode){if(confirm('Stop the current pipeline and select '+mode+'?'))send('mode',{mode,revision:$('#rev')?.value})}
function aim(c){
 if(!point)return say('Select a point on the map')
 const a=$('#angle');if(!a.reportValidity())return
 if(confirm('Confirm '+c+' at '+point.map(v=>fmt(v)).join(', ')+' m?')){send(c,{pose:[...point,+a.value*Math.PI/180]});resetGoal()}
}
function hold(dir){
 if(!manual||driving||!fresh('state')||t.state.state!=='MANUAL')return
 const [v,w]={Up:[.14,0],Down:[-.12,0],Left:[0,.65],Right:[0,-.65]}[dir]
 const pulse=()=>send('drive',{v,w});pulse();driving=setInterval(pulse,110);$('#'+dir).classList.add('held')
}
function release(){if(driving){clearInterval(driving);driving=null;$$('.held').forEach(e=>e.classList.remove('held'));if(online)send('drive',{v:0,w:0})}}
window.addEventListener('blur',release);document.addEventListener('visibilitychange',release)
window.onkeydown=e=>{if(route==='manual'&&e.key.startsWith('Arrow')&&!e.repeat){e.preventDefault();hold(e.key.slice(5))}}
window.onkeyup=e=>{if(e.key.startsWith('Arrow'))release()}
function html(id,s){const el=$('#'+id);if(el&&el.innerHTML!==s)el.innerHTML=s}
function objective(s,n){
 if(['PATROLLING','RESUMING'].includes(s.state)&&s.run_id)return 'Checkpoint '+s.checkpoint+(n.remaining>0&&s.mode==='nav2'?' · '+fmt(n.remaining,' m',1)+' left':'')
 return {INVESTIGATING:'Approaching target',REPORTING:'Saving evidence',RETURNING_TO_BASE:'Dock staging point',DOCKING:'Aligning to dock marker',CHARGING:'Charging',SURVEY:'Guided survey',EXPLORING:'Nearest frontier',NAVIGATING:'Operator goal',MANUAL:'Operator control'}[s.state]||'None'
}
function update(){
 const live=fresh('state')&&fresh('safety'),s=t.state||{},l=t.localization||{},m=t.metrics||{},a=t.safety||{},n=t.navigation||{}
 const good=live&&l.healthy&&fresh('localization')&&['CLEAR','CAUTION'].includes(a.state)
 const rest=['IDLE','PAUSED','FAULT','MISSION_COMPLETE','MAPPING','LOCALIZING'].includes(s.state)
 const title=x=>x?x.toLowerCase().replaceAll('_',' ').replace(/^\w/,v=>v.toUpperCase()):'—'
 set('status',live?(a.state==='E_STOP'?'E-stop':title(s.state)):online?'Waiting':'Offline')
 $('#status').className=!live?'warn':!good||s.state==='FAULT'?'bad':s.state==='PAUSED'?'warn':'good'
 const told=loaded(),auto=told.inspection||{}
 if(moving&&Date.now()-moving.at>90000)moving=null
 const young=Date.now()/1000-cfg?.started<60  // the server runs, the rest may still be starting
 set('facility',(cfg?.facility.name||'SentinelX')+'   /   '+(l.revision||'No map'))
 set('mode','Simulation   /   '+({mapping:'SLAM mapping',nav2:'Nav2 patrol',pid_baseline:'PID baseline'}[s.mode]||'Waiting for ROS'))
 let warning=moving?'Loading '+moving.name+'. Gazebo closes and opens again, then the robot starts exploring.':!live?online&&young?'SentinelX is starting. This can take a minute.':'Telemetry unavailable. Check the ROS launch and bridge.':a.state==='E_STOP'?'Emergency stop latched. Reset in Diagnostics.':s.state==='FAULT'?s.reason:!l.healthy?steps[auto.step]?steps[auto.step]+'. The robot does this by itself.':told.placing||s.state==='INITIALIZING'?'Getting ready. The robot finds its start position by itself.':'Localization pending. Open Mapping to set the initial pose.':a.state==='SENSOR_FAULT'||a.state==='STOP'?a.reason:''
 $('#alert').hidden=!warning;set('alert',warning)
 const resume=s.state==='PAUSED'&&s.run_id
 const start=$('#start')
 if(start){
  const command=resume?'resume':'start'
  if(start.dataset.cmd!==command){start.dataset.cmd=command;const name=resume?'Resume':'Start patrol';start.innerHTML=icon('play')+name;start.setAttribute('aria-label',name);start.onclick=()=>send(command)}
  start.disabled=!rest||!good||s.mode==='mapping'
  start.title=start.disabled?'Requires a stopped, localized Nav2 or PID robot':'Begin inspection route'
  $('#pause').disabled=!live||rest
  $('#end').hidden=!live||!resume;$('#pause').hidden=!$('#end').hidden
  $('#home').disabled=!good||s.mode==='mapping'||(!rest&&s.state!=='PATROLLING')
 }
 for(let id of ['switch','inspect','load','mapping','save','pid','initial','manual','spawn','low','waypointGo','goal','survey','explore','commit','apply','relabel']){
  const el=$('#'+id);if(!el)continue
  el.disabled=!live||!rest||(['survey','explore','save','inspect'].includes(id)&&s.mode!=='mapping')||(id==='inspect'&&!!steps[auto.step])||(id==='switch'&&!!moving)||(['initial','commit'].includes(id)&&s.mode!=='nav2')||(id==='commit'&&!!s.run_id)||(id==='explore'&&!cfg.frontier)||(id==='waypointGo'&&s.mode==='mapping')||(id==='goal'&&s.mode==='pid_baseline')
 }
 const named=$('#waypoint'),keys=Object.keys(places())
 if(named&&named.dataset.keys!==keys.join()){const was=named.value;named.dataset.keys=keys.join();named.innerHTML=options(keys);if(keys.includes(was))named.value=was}
 for(let b of $$('.drive button'))b.disabled=!manual||!live
 const why=!live||!['mapping','navigation','settings','manual'].includes(route)?'':!rest?'Pause the robot to use the controls that are off.':resume&&route==='mapping'?'End the paused mission to edit the site.':''
 if($('#why')){$('#why').hidden=!why;set('why',why)}
 html('progress',live?progress(auto):'')
 set('battery',fresh('battery',2)?fmt(t.battery.percentage*100,'%',0):'—')
 set('batteryHint',t.battery?.charging?'Charging':'Simulated charge')
 if($('#loaded')){const q=loaded();set('loaded',fresh('metrics',2)&&q.loaded?'Loaded now: '+q.loaded+', seed '+q.loaded_seed:'Loaded scenario unknown')}
 set('coverage',fresh('metrics',2)?fmt(100*m.coverage,'%',0):'—')
 set('coverageHint',live?'Checkpoint '+(s.checkpoint||'route complete'):'Awaiting patrol')
 set('incident',records.filter(r=>r.status!=='RESOLVED').length)
 set('incidentHint',records.filter(r=>r.status==='NEW').length+' awaiting review')
 set('safety',live?title(a.state):'—');set('safetyHint',live?a.reason:'No signal')
 if($('#safety'))$('#safety').className='value '+(good?'good':'warn')
 set('maptype',t.map&&s.mode!=='pid_baseline'?l.revision+' · Occupancy':'Reference only')
 html('robot',row('Objective',live?objective(s,n):'—')+row('Controller',live?title(s.controller||'Stopped'):'—')+row('Localization',live?l.source+(l.healthy?' · Ready':' · Waiting'):'—')+row('Pose · m / rad',live&&l.healthy?l.pose.map(x=>fmt(x)).join('   '):'—')+row('Distance / time',live?fmt(m.distance_m,' m')+' · '+fmt(m.elapsed_s,' s',0):'—'))
 html('metadata',row('Known area',fmt(t.mapping?.known_area,' m²',1))+row('Max covariance',l.covariance>=0?fmt(l.covariance,'',4):'—')+row('Transform age',fmt(l.age,' s'))+(t.evaluation?.samples&&fresh('evaluation',3)?row('Error against truth · RMSE',fmt(t.evaluation.localization_rmse,' m',3))+row('Odometry drift now',fmt(t.evaluation.odometry_final,' m',3))+row('Wheels alone',fmt(t.evaluation.wheels_final,' m',3)):''))
 html('feedback',row('Action',n.status)+row('Distance left',n.remaining>=0?fmt(n.remaining,' m'):'—')+row('Recoveries',n.recoveries)+row('Result',n.reason||s.reason||'—'))
 html('health',row('Velocity publishers',t.health?.publishers.join(', ')||'—')+row('ROS nodes',t.health?.nodes.length)+row('Host load · 1 min',t.health?.load?.toFixed(2))+row('Real-time factor',fresh('evaluation',3)?fmt(t.evaluation.realtime_factor):'—')+row('Contacts · simulator',fresh('evaluation',3)&&t.evaluation.contacts>=0?t.evaluation.contacts:'—')+row('Last message',s.reason||a.reason))
 html('clearance',row('Owner',s.controller||'Stopped')+row('Front / rear',fmt(a.sectors?.[0],' m')+' / '+fmt(a.sectors?.[4],' m')))
 html('radar',live&&a.sectors?.length===8?clearance(a.sectors):'')
 const o=t.odometry||{},e=t.evaluation||{},measured=fresh('evaluation',3)&&e.odometry_heading>=0,rad=v=>fmt(v*180/Math.PI,'°',1)
 html('fusion',fresh('odometry',2)?row('Turning measured by',o.gyro?'Gyro':'Wheels, the gyro is silent or off')+row('Difference now',rad(o.difference))+row('Disagreements since the start',o.disagreements)+row('Gyro offset',fmt(o.bias,' rad/s',4))+(measured?row('Error against truth · with gyro',fmt(e.odometry_final,' m',3)+' · '+rad(e.odometry_heading))+row('Error against truth · wheels alone',fmt(e.wheels_final,' m',3)+' · '+rad(e.wheels_heading)):''):row('State','Waiting'))
 html('rates',Object.entries(t.age).map(([k,v])=>row(k,fmt(t.rates?.[k],' Hz',1)+' · '+fmt(v,' s ago',1))).join(''))
 html('timeline',(t.events||[]).slice(0,5).map(([x,k,v])=>'<div class="row"><time>'+time(x)+'</time><b>'+esc(title(k))+'</b><span class="sub">'+esc(v)+'</span></div>').join('')||'<p>Waiting for state changes</p>')
 const img=$('.cam img')
 if(img){
  let ok=fresh('camera')
  set('video',freeze?'Frozen':!ok?'Feed stale':(raw?'Raw':'Annotated')+' · simulation time '+fmt(t.camera,' s',1))
  if(!freeze&&ok&&t.camera!==lastFrame){lastFrame=t.camera;img.src='/api/camera/'+(raw?'raw':'annotated')+'?v='+lastFrame;img.hidden=false}
 }
 html('detections',fresh('detections')?t.detections.detections.map(d=>row(d.kind+' '+d.marker,(d.confirmed?'Confirmed':'Candidate')+' · '+fmt(d.quality)+' · Δ '+fmt(d.error)+(d.range_m>0?' · '+fmt(d.range_m,' m'):''))).join('')||'<div class="empty">No visible targets</div>':'<p>Waiting for observations</p>')
 draw()
}
async function detail(r){
 const hist=await get('history/'+r.id)
 $('#detail').innerHTML='<h2>'+esc(r.kind)+' · '+esc(r.zone)+'</h2>'+(r.image?'<a href="/api/image/'+r.image+'" target="_blank"><img src="/api/image/'+r.image+'" alt="Original observation"></a>':'')+row('Status',r.status)+row('Observed',new Date(r.last*1000).toLocaleString())+row('Pose · m / rad',r.pose.map(v=>fmt(v)).join(', '))+row('Target estimate',r.target?.map(v=>fmt(v,' m')).join(', ')||'Unavailable')+row('Revision',r.revision)+row('Quality',fmt(r.quality))+row('Sightings',r.count)+row('Note',r.note)+'<h3>Location</h3>'+plan(cfg.facility,r)+'<h3>History</h3>'+hist.map(h=>row(time(h.changed||h.last),h.status)).join('')+'<div class="actions">'+(r.status==='NEW'?btn('ack','Acknowledge'):'')+(r.status!=='RESOLVED'?btn('resolve','Resolve'):'')+'</div>'
 $('dialog').showModal()
 for(let [k,v] of [['ack','ACKNOWLEDGED'],['resolve','RESOLVED']])click(k,async()=>{
  if(!confirm('Change record status to '+v+'?'))return
  let res=await fetch('/api/incidents/'+r.id+'/'+v,{method:'POST',headers:{'X-Sentinel':'local'}})
  if(res.ok){$('dialog').close();refresh()}else say('Status change failed')
 })
}
click('close',()=>$('dialog').close())
function table(cols,rows){return '<div class="scroll"><table><thead><tr>'+cols.map(k=>'<th>'+k+'</th>').join('')+'</tr></thead><tbody>'+rows.map(r=>'<tr>'+r.map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>'}
const columns={kind:'Type',zone:'Zone',severity:'Severity',status:'Status',revision:'Map',count:'Sightings',last:'Last seen'}
async function list(){
 const url='records/incidents?'+filter,size=20
 let rows
 try{rows=await get(url)}catch(e){html('list','<div class="empty">'+esc(e.message)+'</div>');return}
 if(!$('#list'))return
 for(let type of ['csv','json'])$('#'+type).href='/api/'+url+'&format='+type
 const [by,way]=sort
 rows.sort((a,b)=>way*(typeof a[by]==='number'?a[by]-b[by]:String(a[by]).localeCompare(b[by])))
 const pagesize=Math.max(1,Math.ceil(rows.length/size));page=Math.min(page,pagesize-1)
 html('list',rows.length?table(Object.entries(columns).map(([k,v])=>'<button data-sort="'+k+'" aria-label="Sort by '+v+'">'+v+(k===by?way<0?' ↓':' ↑':'')+'</button>'),rows.slice(page*size,page*size+size).map(r=>['<button class="text" data-open="'+r.id+'">'+esc(r.kind)+'</button>',esc(r.zone),esc(r.severity),esc(r.status),esc(r.revision),r.count,esc(new Date(r.last*1000).toLocaleString())]))+(pagesize>1?'<div class="actions pager">'+btn('prev','Previous')+'<span>'+(page+1)+' of '+pagesize+'</span>'+btn('next','Next')+'</div>':''):'<div class="empty">'+(records.length?'No incidents match these filters':'No incidents recorded yet. Patrols add them here with a photo.')+'</div>')
 for(const el of $$('[data-sort]'))el.onclick=()=>{const k=el.dataset.sort;sort=[k,k===by?-way:-1];list()}
 click('prev',()=>{page=Math.max(0,page-1);list()});click('next',()=>{page++;list()})
}
document.addEventListener('click',e=>{const el=e.target.closest('[data-open]');if(el){let r=records.find(r=>r.id===el.dataset.open);if(r)detail(r)}})
function populate(){
 html('recent',records.slice(0,4).map(r=>'<div class="row">'+(r.image?'<img alt="" src="/api/image/'+r.image+'">':'')+'<button class="text" data-open="'+r.id+'">'+esc(r.kind)+'</button><span class="sub">'+esc(r.zone)+'</span><time>'+time(r.last)+'</time></div>').join('')||'<div class="empty">No incidents recorded</div>')
 if($('#list'))list()
 if(route==='analytics'){
  html('runs',runs.length?table(['Stack','Scenario','Seed','Type','Result','Time','Travel','Checkpoint error','Truth RMSE','Stops','Contacts','Response'],runs.map(r=>[r.mode==='nav2'?'Nav2':'PID',r.scenario,r.seed,r.test?'Benchmark':'Mission',r.result,fmt(r.elapsed,' s',0),fmt(r.distance,' m',1),fmt(r.error,' m'),fmt(r.localization_rmse,' m',3),r.stops,r.contacts??'—',fmt(r.response,' s',1)].map(esc))):'<div class="empty">No completed runs. Start a patrol or run scripts/benchmark.</div>')
  html('distribution',records.length?['kind','zone','status'].map(k=>bars(records.map(r=>r[k]))).join(''):'<div class="empty">No incidents recorded yet</div>')
  const wanted=runs.filter(r=>r.test&&['success','failure'].includes(r.result)&&(!scenario||r.scenario===scenario))
  html('spread',wanted.length?dots('Mission time · s',wanted,'elapsed')+dots('Travel · m',wanted,'distance')+dots('Pose error against truth, RMSE · m',wanted,'localization_rmse'):'<div class="empty">No benchmark runs for this selection</div>')
  get('summary?scenario='+encodeURIComponent(scenario)).then(s=>html('compare',table(['Mean ± SD','Nav2','PID'],[['Runs',s.nav2.n,s.pid_baseline.n],['Success',...Object.values(s).map(a=>a.n?fmt(a.success*100,'%',0):'—')],...Object.entries({elapsed:'Time · s',distance:'Travel · m',error:'Checkpoint error · m',localization_rmse:'Truth RMSE · m',response:'Incident response · s',recoveries:'Recoveries',contacts:'Contacts'}).map(([k,v])=>[v,...Object.values(s).map(a=>fmt(a[k].mean,'',k==='localization_rmse'?3:k==='elapsed'?1:2)+(a[k].sd!=null?' ± '+fmt(a[k].sd,'',k==='localization_rmse'?3:k==='elapsed'?1:2):''))])]))).catch(()=>say('Benchmark summary unavailable'))
 }
}
async function refresh(){
 const before=cfg?.started
 try{[records,runs,cfg]=await Promise.all([get('records/incidents'),get('records/runs'),get('config')])
  // The server was started again, perhaps with another warehouse or a newer page.
  if(before&&cfg.started!==before){location.reload();return}
  populate()
  if($('#rev')){const was=$('#rev').value;html('rev',mapOptions());if(was)$('#rev').value=was;library()}
 }catch{say('Local records unavailable')}
}
window.addEventListener('hashchange',render)
setInterval(()=>{if(Date.now()-lastPacket>1500)update()},1000)
await refresh();if(cfg){render();connect()}else $('#view').textContent='Configuration unavailable. Reload after the server starts.'
