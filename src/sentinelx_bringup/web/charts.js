// SPDX-License-Identifier: Apache-2.0
// Small SVG charts. Colors come from the CSS tokens, text stays selectable and readable by a screen reader.
const esc=x=>String(x??'—').replace(/[&<>"']/g,k=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[k]))
const round=v=>+v.toPrecision(3)

/** Count each distinct value and draw proportional bars. */
export function bars(values){
 const counts=Object.entries(values.reduce((n,v)=>(n[v]=(n[v]||0)+1,n),{})).sort((a,b)=>b[1]-a[1])
 return counts.map(([k,n])=>'<div class="row"><span>'+esc(k)+'</span><strong>'+n+'</strong></div><div class="bar"><b style="width:'+n*100/values.length+'%"></b></div>').join('')
}

/** One dot per run for each stack on a shared axis from zero, with a tick at the mean. */
export function dots(title,runs,key){
 const rows=[['Nav2','nav2','accent'],['PID','pid_baseline','warn']],all=runs.map(r=>r[key]).filter(Number.isFinite)
 if(!all.length)return '<figure class="dots"><figcaption>'+title+'</figcaption><p>Not measured</p></figure>'
 const max=Math.max(...all)*1.12||1,X=v=>54+v/max*330
 return '<figure class="dots"><figcaption>'+title+'</figcaption><svg viewBox="0 0 400 78" role="img" aria-label="'+title+'. '+rows.map(([n,m])=>n+': '+(runs.filter(r=>r.mode===m).map(r=>Number.isFinite(r[key])?round(r[key]):'not measured').join(', ')||'no runs')).join('. ')+'">'
  +rows.map(([name,mode,tone],i)=>{
   const v=runs.filter(r=>r.mode===mode).map(r=>r[key]).filter(Number.isFinite),y=16+i*24,mean=v.reduce((a,b)=>a+b,0)/v.length
   return '<text x="0" y="'+(y+4)+'">'+name+'</text><line x1="54" x2="384" y1="'+y+'" y2="'+y+'" class="axis"/>'+v.map(x=>'<circle cx="'+X(x)+'" cy="'+y+'" r="5" style="fill:var(--'+tone+')"><title>'+round(x)+'</title></circle>').join('')+(v.length?'<line class="mean" x1="'+X(mean)+'" x2="'+X(mean)+'" y1="'+(y-10)+'" y2="'+(y+10)+'"/>':'')
  }).join('')+'<text x="54" y="74">0</text><text x="384" y="74" text-anchor="end">'+round(max)+'</text></svg></figure>'
}

/** Nearest return in eight 45 degree sectors around the robot, forward up. */
export function clearance(sectors){
 const point=(a,r)=>(70+Math.sin(-a)*r).toFixed(1)+' '+(70-Math.cos(a)*r).toFixed(1),step=Math.PI/4
 return '<svg viewBox="0 0 140 140" role="img" aria-label="LiDAR clearance, forward up. Front '+round(sectors[0])+' metres, rear '+round(sectors[4])+' metres">'
  +sectors.map((d,i)=>{
   const r=14+Math.min(d,2)/2*52,a=i*step-step/2+.03,b=i*step+step/2-.03,tone=d<.4?'bad':d<.8?'warn':'good'
   return '<path d="M'+point(a,14)+'L'+point(a,r)+'A'+r+' '+r+' 0 0 0 '+point(b,r)+'L'+point(b,14)+'Z" style="fill:var(--'+tone+')"/>'
  }).join('')+'<circle cx="70" cy="70" r="66" class="axis"/><path d="M70 62l6 14-6-3-6 3z" style="fill:var(--text)"/></svg>'
}

/** True for a rack that faces east or west, so its width runs north to south. The heading is in degrees. */
export const turned=h=>h!=null&&Math.abs(Math.cos(h*Math.PI/180))>.7
/** Facility thumbnail with the observation pose and, when known, the estimated target. */
export function plan(f,r){
 const [a,b,c,d]=f.bounds,[w,h]=f.rack_size,Y=y=>d-y,[x,y]=r.pose,t=r.target
 return '<svg class="plan" viewBox="'+[a,0,c-a,d-b].join(' ')+'" role="img" aria-label="Observed from '+round(x)+', '+round(y)+' metres'+(t?', target estimated at '+t.map(round).join(', '):', target position unavailable')+'">'
  +Object.values(f.walls||{}).map(([u,v,p,q])=>'<rect x="'+u+'" y="'+Y(q)+'" width="'+(p-u)+'" height="'+(q-v)+'"/>').join('')
  +Object.values(f.racks).map(([u,v,face])=>{const [p,q]=turned(face)?[h,w]:[w,h];return '<rect x="'+(u-p/2)+'" y="'+(Y(v)-q/2)+'" width="'+p+'" height="'+q+'" rx=".06"/>'}).join('')
  +(t?'<line x1="'+x+'" y1="'+Y(y)+'" x2="'+t[0]+'" y2="'+Y(t[1])+'"/><circle cx="'+t[0]+'" cy="'+Y(t[1])+'" r=".17" style="fill:var(--warn)"/>':'')+'<circle cx="'+x+'" cy="'+Y(y)+'" r=".17" style="fill:var(--accent)"/></svg><div class="legend"><span><b class="dot accent"></b>Robot</span>'+(t?'<span><b class="dot warn"></b>Estimated target</span>':'')+'</div>'
}
