// SPDX-License-Identifier: Apache-2.0
import {turned} from './charts.js?v=2'
const $=s=>document.querySelector(s)
const grids={},layers={Reference:true,Occupancy:true,Checkpoints:true,Graph:false,Trajectory:true,Plan:true,LiDAR:true,Global:false,Local:false,Keepouts:true,Incidents:true,Heatmap:false}
let zoom=1,pan=[0,0],follow=false,drag,alpha=.5,observer,frame,paint,canvas,read,select,goal,project
export function dispose(){observer?.disconnect();cancelAnimationFrame(frame);canvas=null;goal=null;drag=null}
export function mount(get,onselect,show={}){
 Object.assign(layers,show);read=get;select=onselect;canvas=$('canvas');if(!canvas)return
 zoom=1;pan=[0,0];follow=false
 const box=$('.layers')
 box.innerHTML=Object.keys(layers).map(k=>'<label><input type="checkbox" '+(layers[k]?'checked':'')+'>'+k+'</label>').join('')+'<label>Costs <input aria-label="Cost opacity" type="range" min="0" max="100" value="50" style="width:85px"></label>'
 box.oninput=e=>{if(e.target.type==='range')alpha=e.target.value/100;else layers[e.target.parentElement.textContent]=e.target.checked;draw()}
 $('#layers').onclick=()=>box.hidden=!box.hidden
 $('#plus').onclick=()=>scale(1.25);$('#minus').onclick=()=>scale(.8)
 $('#fit').onclick=()=>{pan=[0,0];zoom=1;follow=false;draw()}
 $('#follow').onclick=()=>{follow=!follow;draw()}
 canvas.onwheel=e=>{if(e.ctrlKey||e.shiftKey){e.preventDefault();scale(e.deltaY<0?1.12:.89)}}
 canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY,...pan];canvas.setPointerCapture(e.pointerId)}
 canvas.onpointermove=e=>{if(!drag)return;follow=false;pan=[drag[2]+e.clientX-drag[0],drag[3]+e.clientY-drag[1]];draw()}
 canvas.onpointerup=e=>{
  if(drag&&Math.hypot(e.clientX-drag[0],e.clientY-drag[1])<5&&project){
   const b=canvas.getBoundingClientRect(),p=project(e.clientX-b.left,e.clientY-b.top)
   goal=select(p);draw()
  }drag=null
 }
 canvas.onpointercancel=()=>drag=null
 observer=new ResizeObserver(draw);observer.observe(canvas)
 paint=()=>render(...get());draw()
}
function scale(s){zoom=Math.min(6,Math.max(.55,zoom*s));draw()}
export function draw(){if(canvas){cancelAnimationFrame(frame);frame=requestAnimationFrame(paint)}}
export function resetGoal(){goal=null;draw()}
function grid(key,id){
 if(!id||!layers[key==='map'?'Occupancy':key==='global'?'Global':'Local'])return null
 const current=grids[key]
 if(current?.id!==id&&!current?.loading){
  grids[key]={...current,loading:true}
  fetch('/api/grid/'+key).then(r=>r.json()).then(m=>{
   let image=document.createElement('canvas');image.width=m.w;image.height=m.h
   let ctx=image.getContext('2d'),buf=ctx.createImageData(m.w,m.h),raw=atob(m.cells)
   for(let i=0;i<raw.length;i++){
    const v=raw.charCodeAt(i),color=key==='map'?(v===255?[96,112,134,60]:v>60?[139,162,185,235]:[96,144,183,30]):v===255||v===0?[0,0,0,0]:[255,Math.round(215-1.6*v),68,215]
    buf.data.set(color,4*i)
   }ctx.putImageData(buf,0,0);grids[key]={id:m.serial,m,image};draw()
  }).catch(()=>{delete grids[key]})
 }return current
}
function render(t,cfg,records,site,corner){
 if(!canvas||!cfg)return
 const f=cfg.facility,n=cfg.nodes,p=t.localization?.healthy&&t.age?.localization<1?t.localization.pose:null
 let w=canvas.clientWidth,h=canvas.clientHeight,d=devicePixelRatio||1
 if(!w||!h)return
 canvas.width=w*d;canvas.height=h*d
 const g=canvas.getContext('2d');g.scale(d,d)
 const style=getComputedStyle(document.documentElement),color=k=>style.getPropertyValue('--'+k).trim()
 // The toolbar covers the right edge, so the fitted plan stays clear of it.
 const [a,b,c,e]=f.bounds,k=Math.min((w-104)/(c-a),(h-76)/(e-b))*zoom
 const center=follow&&p?p:[(a+c)/2,(b+e)/2]
 const ox=(w-62)/2-center[0]*k+(follow?0:pan[0]),oy=h/2+center[1]*k+(follow?0:pan[1])
 const X=x=>ox+k*x,Y=y=>oy-k*y
 project=(x,y)=>[(x-ox)/k,(oy-y)/k]
 function rect(x,y,u,v,fill,stroke,r=3){
  g.beginPath();g.roundRect(X(x),Y(v),k*(u-x),k*(v-y),r);g.fillStyle=fill;g.fill()
  if(stroke){g.strokeStyle=stroke;g.lineWidth=1;g.stroke()}
 }
 function line(points,col,width=1,dash=[]){
  g.beginPath();g.setLineDash(dash);points.forEach(([x,y],i)=>g[i?'lineTo':'moveTo'](X(x),Y(y)))
  g.strokeStyle=col;g.lineWidth=width;g.stroke();g.setLineDash([])
 }
 function circle(x,y,r,col){g.beginPath();g.arc(X(x),Y(y),r,0,Math.PI*2);g.fillStyle=col;g.fill()}
 function label(s,x,y,col=color('text'),size=11){g.font='550 '+size+'px system-ui';g.fillStyle=col;g.textAlign='center';g.fillText(s,X(x),Y(y)+4)}
 if(layers.Reference)rect(a,b,c,e,color('floor'),color('dot'),5)
 for(let x=a;x<c;x+=.5)for(let y=b;y<e;y+=.5)circle(x,y,.8,color('dot'))
 for(const key of ['map','global','local']){
  if(key!=='map'&&t.age[key]>4)continue
  const item=grid(key,t[key]);if(!item?.m)continue
  const {origin:[x,y,r],resolution,w:cols,h:rows}=item.m
  g.save();g.translate(X(x),Y(y));g.rotate(-r);g.scale(1,-1);g.globalAlpha=key==='map'?1:alpha;g.imageSmoothingEnabled=false
  g.drawImage(item.image,0,0,cols*resolution*k,rows*resolution*k);g.restore()
 }
 if(layers.Reference){
  for(const [name,[x,y,u,v]] of Object.entries(f.zones)){
   const col=color(name==='Restricted'?'bad':'accent')
   rect(x,y,u,v,col+'18',col+'66')
   if(k>24)label(name,(x+u)/2,(y+v)/2,col,k<34?9:11)
  }
  for(const [x,y,u,v] of Object.values(f.walls||{}))rect(x,y,u,v,color('muted')+'66',color('muted'),1)
  for(const [name,[x,y,h]] of Object.entries(f.racks)){
   const side=turned(h),[rw,rh]=side?[...f.rack_size].reverse():f.rack_size
   rect(x-rw/2,y-rh/2,x+rw/2,y+rh/2,color('rack'),color('dot'),4)
   for(let v of [-.39,.39])line(side?[[x+v,y-rh*.41],[x+v,y+rh*.41]]:[[x-rw*.41,y+v],[x+rw*.41,y+v]],color('dot'),2)
   if(k>19)label(name,x,y,color('text'),k<32?10:12)
  }
 }
 if(layers.Graph)for(let [i,j] of cfg.edges)line([n[i],n[j]],color('accent'),1,[4,5])
 if(layers.Checkpoints)for(let id of f.route){
  const [x,y]=n[id];circle(x,y,5,color('plot'));circle(x,y,3.5,color('accent'))
 }
 if(layers.Keepouts&&site){
  for(const [name,[x,y,u,v]] of Object.entries(site.keepouts||{})){rect(x,y,u,v,color('bad')+'22',color('bad'),2);label(name,(x+u)/2,(y+v)/2,color('bad'))}
  for(const [name,[x,y]] of Object.entries(site.waypoints||{})){circle(x,y,6,color('plot'));circle(x,y,4,color('warn'));label(name,x,y+.28)}
  if(corner){circle(...corner,5,color('bad'))}
 }
 if(layers.Heatmap){
  g.save();g.globalCompositeOperation=document.documentElement.classList.contains('light')?'multiply':'lighter'
  for(const r of records)if(r.revision===t.localization?.revision){
   const [x,y]=r.target||r.pose,size=k*.95,glow=g.createRadialGradient(X(x),Y(y),0,X(x),Y(y),size)
   glow.addColorStop(0,color('warn')+(r.count>4?'cc':r.count>1?'99':'66'));glow.addColorStop(1,color('warn')+'00')
   g.fillStyle=glow;g.beginPath();g.arc(X(x),Y(y),size,0,Math.PI*2);g.fill()
  }g.restore()
 }
 if(layers.Trajectory)line(t.trajectory||[],color('good'),2)
 if(layers.Plan){if(t.age.plan<8)line(t.plan||[],color('accent'),3);if(t.age.local_plan<3)line(t.local_plan||[],color('warn'),2)}
 if(layers.LiDAR&&t.age.scan<1)for(const [x,y] of t.scan||[])circle(x,y,1.45,color('good'))
 if(layers.Incidents)for(const r of records)if(r.revision===t.localization?.revision){let [x,y]=r.target||r.pose;circle(x,y,6,color('warn'));label('!',x,y,'#20252b')}
 if(p){
  let [x,y,r]=p
  circle(x,y,19,color('accent')+'33');circle(x,y,11,color('accent'));g.save();g.translate(X(x),Y(y));g.rotate(-r)
  g.beginPath();g.moveTo(8,0);g.lineTo(-5,-6);g.lineTo(-2,0);g.lineTo(-5,6);g.closePath();g.fillStyle=document.documentElement.classList.contains('light')?'white':'#10223e';g.fill();g.restore()
 }
 if(goal){circle(...goal,8,color('warn'));circle(...goal,4,color('panel'))}
 g.strokeStyle=color('muted');g.beginPath();g.moveTo(16,h-18);g.lineTo(16+k,h-18);g.stroke();g.fillStyle=color('muted');g.font='11px system-ui';g.textAlign='left';g.fillText('1 m',18,h-24)
}
