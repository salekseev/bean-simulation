# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Self-contained two-view replay, without executing the study or loading a solver."""
import io
import json
from pathlib import Path

import numpy as np

from .scene import Scene
from .study import sha


def read_result(folder):
    folder = Path(folder)
    report = json.loads((folder / "result.json").read_text())
    if report["format"] != "beansim-study-1":
        raise ValueError("unknown report format")
    return report


def render(folder):
    folder = Path(folder)
    report = read_result(folder)

    def checked(name):
        data = (folder / f"{name}.npz").read_bytes()
        if sha(data) != report[name + "_sha256"]:
            raise ValueError(f"{name} does not match result")
        return io.BytesIO(data)

    scene = Scene.load(checked("scene"))
    scene.validate()
    with np.load(checked("trace"), allow_pickle=False) as trace:
        positions = trace["positions"]
    walls = {n: [v.round(5).tolist(), f.tolist(), p.tolist()] for n, (v, f, p) in scene.walls.items()}
    data = dict(walls=walls, positions=positions.round(4).tolist(), report=report,
                sensors=scene.summary()["sensors"])
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    path = folder / "replay.html"
    path.write_text(TEMPLATE.replace("/*DATA*/", payload), encoding="utf-8")
    return path


TEMPLATE = """<!doctype html><meta charset="utf-8"><title>Bean Simulation | replay</title>
<style>
body{margin:3vw auto;max-width:960px;background:#171d20;color:#f7ecd9;font:16px system-ui}
canvas{background:#202a30;width:100%;margin:1em 0}input[type=range]{width:50%}
button,input{accent-color:#ffbc6c;padding:.5em}output{color:#ffbc6c}
</style>
<h2>Bean Simulation · <span id="solver"></span></h2>
<button id="play">Play / pause</button> <input type="range" id="time" min="0" value="0">
<output id="phase"></output> · Bean ID <input type="number" min="0" value="0" id="bean">
<canvas id="plot" width="960" height="500"></canvas>
<div id="events"></div>
<p>Side projections (mm). White: collision mesh at commanded pose. Green: sensor disks.
Orange: selected centroid path. Projected overlaps are not evidence of contact.</p>
<script>
const {walls,positions,report,sensors}=/*DATA*/;
const $=id=>document.getElementById(id), ctx=$('plot').getContext('2d');
const t=$('time'), bean=$('bean'), p=report.parameters;
t.max=positions.length-1; bean.max=p.count-1;
$('solver').textContent=report.backend+' '+report.solver_version+(report.settling_suspect?' · suspect settling':'');
const lo=[Infinity,Infinity,Infinity], hi=lo.map(x=>-x);
function include(pt){pt.forEach((x,i)=>{lo[i]=Math.min(lo[i],x);hi[i]=Math.max(hi[i],x)})}
for(const [vs,,pivot] of Object.values(walls))for(const v of vs)include(v.map((x,i)=>x+pivot[i]));
positions[0].forEach(include); Object.values(sensors).forEach(([c])=>include(c));
function draw(){
 const ms=+t.value, id=+bean.value, elapsed=Math.max(0,Math.min(ms-p.settle_ms,p.drive_ms))/1000;
 $('phase').textContent=ms+' ms · '+(ms<=p.settle_ms?'settle':ms<=p.settle_ms+p.drive_ms?'drive':'hold');
 $('events').textContent=Object.entries(report.sensors).map(([name,s])=>{
   const i=s.arrival_ids.indexOf(id);return name+': '+(i<0?'no crossing':Math.round(s.arrival_s[i]*1000)+' ms')
 }).join(' · ');
 ctx.clearRect(0,0,960,500);
 for(const axis of [0,1]){
  ctx.save();ctx.translate(axis*480,0);ctx.beginPath();ctx.rect(0,0,480,500);ctx.clip();
  const scale=420/Math.max(hi[axis]-lo[axis],hi[2]-lo[2],1);
  const xy=v=>[240+(v[axis]-(hi[axis]+lo[axis])/2)*scale,250-(v[2]-(hi[2]+lo[2])/2)*scale];
  ctx.fillStyle='#eadcc6';ctx.fillText(axis?'Y / Z':'X / Z',20,20);
  for(const [name,[vs,fs,pivot]] of Object.entries(walls)){
   const d=p.motion[name], a=(d?.rpm||0)*Math.PI*elapsed/30, c=Math.cos(a),s=Math.sin(a);
   const shift=(d?.amplitude_mm||[0,0,0]).map(x=>x*(1-Math.cos(2*Math.PI*(d?.hz||0)*elapsed)));
   const pts=vs.map(([x,y,z])=>xy([x,y*c-z*s,y*s+z*c].map((v,i)=>v+pivot[i]+shift[i])));
   ctx.beginPath();ctx.strokeStyle='#c0d6da70';
   for(const [i,j,k] of fs){ctx.moveTo(...pts[i]);ctx.lineTo(...pts[j]);ctx.lineTo(...pts[k]);ctx.closePath()}
   ctx.stroke();
  }
  ctx.strokeStyle='#70dbac';
  for(const [center,r] of Object.values(sensors)){const [x,y]=xy(center);ctx.beginPath();ctx.moveTo(x-r*scale,y);ctx.lineTo(x+r*scale,y);ctx.stroke()}
  if(positions[0][id]){
   ctx.strokeStyle='#ffbc6c';ctx.beginPath();for(let j=0;j<=ms;j++)ctx.lineTo(...xy(positions[j][id]));ctx.stroke();
  }
  positions[ms].forEach((v,i)=>{ctx.fillStyle=i===id?'#ffbc6c':'#b07c54';ctx.beginPath();ctx.arc(...xy(v),i===id?5:3,0,7);ctx.fill()});
  ctx.restore();
 }
}
let timer;
$('play').onclick=()=>{if(timer){clearInterval(timer);timer=null;return}
 timer=setInterval(()=>{t.value=(+t.value+1)%positions.length;draw()},25)};
t.oninput=bean.oninput=draw;draw();
</script>"""
