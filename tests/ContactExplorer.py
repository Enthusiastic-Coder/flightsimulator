"""Create an offline trace viewer from a completed 4F-F raw directory."""
import csv
import json
import math
import sys
from pathlib import Path

root = Path(sys.argv[1])
series = {}


def collect(file, label, clock, select):
    with file.open() as f:
        for row in csv.DictReader(f):
            key = select(row)
            if not key:
                continue
            values = {"seconds": clock(row)}
            for k, v in row.items():
                try:
                    if math.isfinite(float(v)):
                        values[k] = float("%.9g" % float(v))
                except (ValueError, TypeError):
                    continue
            bucket = series.setdefault(label+key, {})
            for k, v in values.items():
                bucket.setdefault(k, []).append(v)


def road(r):
    return r["id"] if r["id"] in {
        m+s for m in ("6", "10", "11")
        for s in ("Original", "F2_100", "Sequence48", "Jump", "Loss")} else ""


collect(root/"Road/Motion.csv", "Road ", lambda r: float(r["t"]), road)
collect(root/"Rig.log", "Rig ", lambda r: float(r["time"]),
        lambda r: r["case"] if r["hz"] == "180" and float(r["time"]) < 3 else "")
for tag in ("BeforeA", "BeforeD", "FinalJ", "FinalS"):
    path = root/tag/"Telemetry"
    stem = "A380_350000_Bounce2Hz60P0_On"
    collect(path/(stem+"_Leaves.csv"), tag+" ", lambda r:
            float(r["t"])+int(r["leaf"])*float(r["dt"]),
            lambda r: r["name"] if 44 < float(r["t"]) < 48 else "")
    if tag.startswith("Final"):
        collect(path/(stem+"_Balance.csv"), tag+" ", lambda r: float(r["end"]),
                lambda r: "body" if 44 < float(r["end"]) < 48 else "")

html = """<!doctype html><meta charset=utf-8><title>Contact traces</title>
<style>body{background:#102135;color:#e1edf4;font:16px system-ui;margin:4%}
select,input,button{padding:8px;background:#233c52;color:white;margin:4px;border:1px solid #5c7799}
canvas{width:100%;background:#091625}#v{color:#44dacc}</style>
<h1>Contact traces · 4F-F</h1>
<label>Teal<select id=a></select></label><label>Gold<select id=b></select></label>
<select id=f></select><br>Seconds <input id=l type=number step=any> to
<input id=h type=number step=any><button id=reset>Fit</button>
<canvas id=c width=1320 height=480></canvas><p id=v>Move across the chart to read samples.</p>
<p>SI except peakG and branchG in g. Road wheel suffixes start at zero. Rig H is the magnitude of the chassis angular impulse. Rig Perror and Herror are impulse residuals.
Body deltaP and deltaL record changes in momentum. Leaves plot end times with pre-contact geometry.
A line spanning missing samples does not imply sustained contact. Inspect raw CSVs for discontinuities.</p>
<script>const data=DATA, $=id=>document.getElementById(id),ctx=$('c').getContext('2d')
const options=(id,items)=>$(id).replaceChildren(...items.map(x=>new Option(x,x)))
for(const id of ['a','b']) options(id,Object.keys(data))
$('a').value='Road 6F2_100';$('b').value='Road 11F2_100'
let x,y,k,lo,hi
function fit(){
 x=data[$('a').value];y=data[$('b').value]
 const last=$('f').value||'bottom'
 const fields=Object.keys(x).filter(p=>x[p].length==x.seconds.length&&y[p]?.length==y.seconds.length)
 options('f',fields);if(fields.includes(last))$('f').value=last
 $('l').value=Math.min(x.seconds[0],y.seconds[0]);$('h').value=Math.max(x.seconds.at(-1),y.seconds.at(-1));draw()
}
function draw(){
 k=$('f').value;lo=+$('l').value;hi=+$('h').value
 ctx.clearRect(0,0,1320,480);if(hi<=lo)return
 const pts=z=>z.seconds.map((t,i)=>[t,z[k][i]]).filter(p=>p[0]>=lo&&p[0]<=hi)
 const sets=[pts(x),pts(y)],all=sets.flat().map(p=>p[1]);if(!all.length)return
 let m=Math.min(...all),M=Math.max(...all);if(m==M)M++
 ctx.font='16px monospace';ctx.fillStyle='#a9cedd'
 for(let i=0;i<=8;i++){ctx.fillText((M-(M-m)*i/8).toPrecision(5),4,24+50*i)
 ctx.fillText((lo+(hi-lo)*i/8).toFixed(3),98+i*145,455);ctx.fillRect(120,18+50*i,1160,1)}
 sets.forEach((s,i)=>{ctx.strokeStyle=['#44dacc','#ffbd43'][i];ctx.lineWidth=2;ctx.beginPath()
 for(const [t,w] of s)ctx.lineTo(120+(t-lo)/(hi-lo)*1160,18+(M-w)/(M-m)*400);ctx.stroke()})
}
$('c').onmousemove=e=>{let t=lo+(hi-lo)*(1320*e.offsetX/$('c').clientWidth-120)/1160
 $('v').textContent=k+'  '+[x,y].map(z=>{let i=z.seconds.reduce((a,b,j)=>Math.abs(b-t)<Math.abs(z.seconds[a]-t)?j:a,0)
 return z[k][i]+' at '+z.seconds[i].toFixed(5)+' s'}).join('   /   ')}
for(const i of ['a','b'])$(i).onchange=fit
for(const i of ['l','h','f'])$(i).onchange=draw
$('reset').onclick=fit;fit()</script>"""
with (root/"Explorer.html").open("x", encoding="utf8") as output:
    output.write(html.replace("DATA", json.dumps(series, separators=(",", ":"))))
