"""Build a standalone comparison page from actual synchronized study samples."""
import json
import math
from pathlib import Path
import sys
import BrakeReport as br

def export(root):
    samples=root/'Samples'
    samples.mkdir()
    payload={}
    select={r['name'] for i,r in enumerate(br.read(root/'MatrixSummary.csv'))
            if i in [0,1,2,3,4,5,12,13,14,15,199,200,202,217,228,239,305,328,432,455,478,522,599]
            or (i<76 and ('M7' in r['name'] or 'M6E2' in r['name']))}
    for tag,ids in [('Matrix',select),('Differential',{'planeSlopeBrakeDiff_'+str(i) for i in (2,20,22,42,62,82,102)})]:
        raw={}
        for name in ['Motion','Pressure','Chassis','Dynamics']:
            rows={k:v for k,v in br.groups(root/tag/(name+'.csv')) if k in ids}
            raw[name]=rows
            br.write(samples/(tag+name+'.csv'),[r for group in rows.values() for r in group])
        for case,m in raw['Motion'].items():
            series={}
            def put(name,number):
                series.setdefault(name,[]).append(round(float(number),6))
            path=0
            for i,x in enumerate(m):
                prior=m[max(0,i-1)]
                dx=float(x['x'])-float(prior['x'])
                dz=float(x['z'])-float(prior['z'])
                if float(prior['t'])>=2:path+=math.hypot(dx,dz)
                ch=raw['Chassis'][case][i]
                for key in ['t','speed','yaw','inwardAcceleration','steer','roll','pitch']:
                    put(key,x[key])
                put('heading',ch['heading'])
                put('radial m',float(x['r'])-float(x['target']))
                put('x m',float(x['x'])-float(m[0]['x']))
                put('z m',float(x['z'])-float(m[0]['z']))
                put('path m',path)
                put('iterations',ch['iterations'])
                for a in raw['Dynamics'].get(case,[])[4*i:4*i+4]:
                    label=('F' if 'Front' in a['id'] else 'R')+a['id'][0]
                    for key in ['omega','rim','alpha','angle','N','fx','fy','brakeNm','brakeDemandNm','heatJ','peakGrip','dt','residualJ']:
                        put(key+' '+label,a[key])
                    put('lock '+label,int(abs(float(a['v']))>1 and abs(float(a['rim']))<.05))
                    for k in ['fx','fy']:put(k+'/cap '+label,float(a[k])/max(.00001,float(a['cap'])))
                for a in raw['Pressure'].get(case,[])[4*i:4*i+4]:
                    label=['FL','FR','RL','RR'][int(a['corner'])]
                    for key in ['sensed','reference','ratio','pressure','state','target','road','steering','period','pedal','cycles','locked']:
                        put(key+' '+label,a[key])
                    put('request Nm '+label,float(a['target'])*.125*1833.5*9.80665*.35577)
            payload[case]=series
    out=root/'Explorer.html'
    with out.open('x',encoding='utf8') as f:
        f.write(PAGE.replace('@DATA',json.dumps(payload,separators=(',',':'))))

PAGE="""<!doctype html><meta charset=utf-8><title>4F-G | Brake traces</title>
<style>body{background:#0e1926;color:#f1f7ff;font:16px system-ui;max-width:1120px;margin:3% auto}select,button{background:#20364c;color:white;border:1px solid #446581;padding:9px;margin:4px}button{cursor:pointer}canvas{width:100%;background:#142336}p{color:#b1c5d8}input{width:36%}pre{font-size:15px;color:#83ede8;white-space:pre-wrap}</style>
<h1>4F-G &nbsp; / &nbsp; Brake traces</h1>
<p>Solid A and dashed B. Select a measurement, then drag the time window or point to a sample. Vehicle motion is sampled at 10 Hz. Pressure states are snapshots. Missing channels remain blank.</p>
<select id=a></select><select id=b></select><select id=y></select><br>
<button onclick="range(0,16)">Full stop</button><button onclick="range(1.8,3)">Pedal & steering</button><button onclick="range(3,6)">Wheel recovery</button><button onclick="range(9,15)">Low speed</button>
<br>From <input type=range id=l min=0 max=38 step=.1 value=0> To <input type=range id=h min=.1 max=65 step=.1 value=16>
<canvas id=g width=1120 height=510></canvas><pre id=legend></pre>
<p>Teal FL · gold FR · red RL · lavender RR. States 0 inactive, 1 build, 2 hold, 3 release, 4 recovery. Positive ratio denotes braking. Torque in Nm, angle and yaw rate in radians and rad/s, heading in degrees. Force disk shows Fx and Fy divided by available grip. Trajectories use relative world x and z in metres. E1 fixed 58, E2 fixed 65, E3 axle, E4 wheel, E5 bank reserve. C0 actuator only, C1 independent, C2 paired.</p>
<script>
const data=@DATA, el=id=>document.getElementById(id), ctx=el('g').getContext('2d'), colors=['#5ae1dc','#f7c668','#ff8179','#c4aeff'];
for(let id of ['a','b'])for(let k in data)el(id).add(new Option(k,k));
el('a').value='ringBrake_M7E2C1';el('b').value='ringBrake_M7E2C0';
for(let k of new Set(['pressure','trajectory','force disk',...Object.values(data).flatMap(s=>Object.keys(s).map(q=>q.replace(/ [FR][LR]$/,'')))]))el('y').add(new Option(k,k));
function range(a,b){el('l').value=a;el('h').value=b;draw()}
function draw(cursor){
 let key=el('y').value,u=+el('l').value,v=Math.max(u+.11,+el('h').value),disk=key=='force disk',xy=key=='trajectory',lines=[];
 for(let j=0;j<2;j++){
  let s=data[el(j?'b':'a').value];
  for(let [i,w] of ['FL','FR','RL','RR'].entries()){
   let x=disk?s['fx/cap '+w]:xy?s['x m']:s.t,y=disk?s['fy/cap '+w]:xy?s['z m']:s[key]||s[key+' '+w];
   if(!y||!x||i&&(xy||s[key]))continue;
   let pts=s.t.map((t,n)=>[x[n],y[n],t]).filter(p=>p[2]>=u&&p[2]<=v);
   if(pts.length)lines.push({pts,i,j});
  }
 }
 let all=lines.flatMap(l=>l.pts),xs=all.map(p=>p[0]),ys=all.map(p=>p[1]),xmin=disk?-1.1:xy?Math.min(0,...xs):u,xmax=disk?1.1:xy?Math.max(0,...xs):v,ymin=disk?-1.1:Math.min(0,...ys),ymax=disk?1.1:Math.max(0,...ys);
 let width=disk?440:990,X=x=>92+width*(x-xmin)/(xmax-xmin||1),Y=y=>465-440*(y-ymin)/(ymax-ymin||1);
 ctx.clearRect(0,0,1120,510);ctx.font='15px monospace';ctx.fillStyle='#aec5db';ctx.setLineDash([]);ctx.strokeStyle='#354962';
 for(let i=0;i<=5;i++){let q=i/5;ctx.fillText((ymin+(ymax-ymin)*q).toPrecision(4),5,468-440*q);ctx.fillText((xmin+(xmax-xmin)*q).toFixed(2),78+width*q,492);ctx.fillRect(92,465-440*q,width,.35)}
 if(disk){ctx.beginPath();ctx.arc(X(0),Y(0),200,0,Math.PI*2);ctx.stroke()}
 let values=['',''];
 for(let {pts,i,j} of lines){
 ctx.strokeStyle=colors[i];ctx.lineWidth=2;ctx.setLineDash(j?[6,5]:[]);ctx.beginPath();for(let [x,y] of pts)ctx.lineTo(X(x),Y(y));ctx.stroke();
 let p=pts.reduce((a,b)=>Math.abs(X(a[0])-cursor)<Math.abs(X(b[0])-cursor)?a:b);values[j]+=p[1].toFixed(4)+'  ';
 }
 el('legend').textContent=key+'   '+u.toFixed(1)+' – '+v.toFixed(1)+' s'+(cursor&&!disk&&!xy?'   @ '+(u+(cursor-92)*(v-u)/width).toFixed(2)+' s':'')+'  A '+(values[0]||'unavailable')+'  B '+(values[1]||'unavailable');
}
for(let k of ['a','b','l','h','y'])el(k).oninput=()=>draw();
el('g').onmousemove=e=>draw(e.offsetX*1120/el('g').clientWidth);draw()</script>"""

if __name__=='__main__':
    export(Path(sys.argv[1]))
