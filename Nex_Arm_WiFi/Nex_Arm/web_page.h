// Control web page served by the ESP32 at http://192.168.4.1
// Stored in flash (PROGMEM). Edit the HTML/JS here to change the page.
#pragma once
#include <Arduino.h>

const char WEB_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>NexArm Control</title>
<style>
 *{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-tap-highlight-color:transparent}
 body{font-family:-apple-system,system-ui,sans-serif;margin:0;padding:12px;background:#f4f5f7;color:#222;max-width:560px;margin:auto}
 h1{font-size:20px;margin:4px 0 10px}
 .card{background:#fff;border-radius:12px;padding:12px;margin-bottom:12px;box-shadow:0 1px 3px rgba(0,0,0,.1)}
 h2{font-size:15px;margin:0 0 8px;color:#555}
 .grid{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}
 label{font-size:12px;color:#666;display:flex;flex-direction:column}
 input{font-size:16px;padding:6px;border:1px solid #ccc;border-radius:6px;width:100%;-webkit-user-select:text;user-select:text}
 button{font-size:16px;padding:10px;border:0;border-radius:8px;background:#2563eb;color:#fff;touch-action:manipulation}
 button:active{filter:brightness(.8)}
 button.gray{background:#64748b} button.red{background:#dc2626} button.green{background:#16a34a}
 .row{display:flex;gap:6px;margin-top:8px} .row>*{flex:1}
 .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-top:8px}
 .pad button{padding:18px 0;font-size:20px}
 #status{font-family:ui-monospace,Menlo,monospace;font-size:13px;white-space:pre-line}
 #log{font-family:ui-monospace,Menlo,monospace;font-size:12px;height:110px;overflow:auto;background:#111;color:#9f9;border-radius:8px;padding:6px;margin-top:8px;-webkit-user-select:text;user-select:text}
 .dot{display:inline-block;width:10px;height:10px;border-radius:50%;background:#aaa;margin-right:6px}
 .on{background:#16a34a}.off{background:#dc2626}
 small{color:#777}
</style></head><body>
<h1><span id="conn" class="dot"></span>NexArm Control</h1>

<div class="card"><h2>Status</h2><div id="status">connecting...</div></div>

<div class="card"><h2>Bed target (cm) <small>claw level, 30 cm above floor</small></h2>
 <div class="grid">
  <label>X across, arm (-2.7-35.3)<input id="bx" type="number" step="0.1" value="15"></label>
  <label>Y along, cart (0-203)<input id="bY" type="number" step="0.1" value="20" min="0" max="203"></label>
  <label>&nbsp;<button onclick="send(`go ${v('bx')} ${v('bY')}`)">GO</button></label>
  <label>&nbsp;<button class="gray" onclick="send('where')">Where</button></label>
 </div>
 <div class="grid" style="margin-top:6px">
  <label>Cart By (cm)<input id="by" type="number" step="0.1" value="19.7"></label>
  <label>&nbsp;<button class="gray" onclick="send(`by ${v('by')}`)">Set By</button></label>
 </div>
 <small>By = where the arm-box center is along the bed. Set it after placing the cart against the bed.</small>
</div>

<div class="card"><h2>Arm position</h2>
 <div class="grid">
  <label>X (100-400)<input id="x" type="number" value="200"></label>
  <label>Y (-450-450)<input id="y" type="number" value="0"></label>
  <label>Z (20-500)<input id="z" type="number" value="200"></label>
  <label>Pitch<input id="p" type="number" value="0"></label>
  <label>Roll<input id="r" type="number" value="0"></label>
  <label>Claw<input id="c" type="number" value="0"></label>
  <label>Time ms<input id="t" type="number" value="1500"></label>
  <label>&nbsp;<button class="gray" onclick="fillCurrent()">Read</button></label>
 </div>
 <div class="row">
  <button onclick="send(`arm ${v('x')} ${v('y')} ${v('z')} ${v('p')} ${v('r')} ${v('c')} ${v('t')}`)">MOVE</button>
  <button class="gray" onclick="send('home')">HOME</button>
 </div>
 <div class="row">
  <button class="green" onclick="send('claw 0')">Claw open</button>
  <button class="green" onclick="send('claw 60')">Claw close</button>
 </div>
 <h2 style="margin-top:12px">Jog arm <small>step <input id="js" type="number" value="10" style="width:60px;display:inline"> mm</small></h2>
 <div class="grid">
  <button onclick="jog(1,0,0)">X+</button><button onclick="jog(-1,0,0)">X&minus;</button>
  <button onclick="jog(0,1,0)">Y+</button><button onclick="jog(0,-1,0)">Y&minus;</button>
  <button onclick="jog(0,0,1)">Z+</button><button onclick="jog(0,0,-1)">Z&minus;</button>
 </div>
</div>

<div class="card"><h2>Chassis</h2>
 <div class="grid">
  <label>Speed (1-100)<input id="sp" type="number" value="30"></label>
  <label>Time ms<input id="dt" type="number" value="0"></label>
 </div>
 <small>Time 0 = hold button to move, release to stop. Time &gt; 0 = tap to move for that long.</small>
 <div class="pad">
  <button data-d="0,0,1">&#x21BA;</button><button data-d="1,0,0">&#x25B2;</button><button data-d="0,0,-1">&#x21BB;</button>
  <button data-d="0,1,0">&#x25C0;</button><button class="red" onclick="send('stop')">STOP</button><button data-d="0,-1,0">&#x25B6;</button>
  <span></span><button data-d="-1,0,0">&#x25BC;</button><span></span>
 </div>
</div>

<div class="card"><h2>Command</h2>
 <div class="row"><input id="cmd" placeholder="e.g. arm 250 0 120 -20   or   left 30 2000"><button style="flex:0 0 80px" onclick="sendBox()">SEND</button></div>
 <small>Commands: go, by, where, arm, claw, home, jog, drive, left, right, stop, pos, help</small>
 <div id="log"></div>
</div>

<script>
const $=id=>document.getElementById(id);
const v=id=>Number($(id).value)||0;
let last=null;

function log(s){const l=$('log');l.textContent+=s+'\n';l.scrollTop=l.scrollHeight;}

// Commands go out one at a time, in order, so a late "drive" can never arrive after "stop".
let chain=Promise.resolve(), inFlight=0;
function send(c,quiet){
  inFlight++;
  chain=chain.then(()=>fetch('/cmd?c='+encodeURIComponent(c))
    .then(r=>r.text()).then(t=>{if(!quiet){log('> '+c);if(t.trim())log(t.trim());}})
    .catch(()=>log('! failed: '+c))).finally(()=>inFlight--);
  return chain;
}
function sendBox(){const c=$('cmd').value.trim();if(c){send(c);$('cmd').value='';}}
$('cmd').addEventListener('keydown',e=>{if(e.key==='Enter')sendBox();});
function jog(dx,dy,dz){const s=v('js');send(`jog ${dx*s} ${dy*s} ${dz*s}`);}
function fillCurrent(){if(!last)return;['x','y','z','p','r','c'].forEach((k,i)=>$(k).value=Math.round([last.x,last.y,last.z,last.pitch,last.roll,last.claw][i]));}

// Chassis buttons: hold-to-move (repeats a short drive while held) or tap-for-time.
let holdTimer=null;
function driveCmd(b,ms){const s=Math.max(1,Math.min(100,v('sp')));const d=b.dataset.d.split(',').map(Number);
  return `drive ${d[0]*s} ${d[1]*s} ${d[2]*s} ${ms}`;}
function release(){if(holdTimer){clearInterval(holdTimer);holdTimer=null;send('stop',true);}}
document.querySelectorAll('[data-d]').forEach(b=>{
  b.addEventListener('pointerdown',e=>{
    e.preventDefault();
    const t=v('dt');
    if(t>0){send(driveCmd(b,t));return;}
    release();
    send(driveCmd(b,600),true);
    holdTimer=setInterval(()=>{if(inFlight<2)send(driveCmd(b,600),true);},250);
  });
  ['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,release));
});
window.addEventListener('blur',release);
document.addEventListener('visibilitychange',release);

// Status poll (also acts as the heartbeat the robot watches for).
function poll(){
  fetch('/status',{cache:'no-store'}).then(r=>r.json()).then(s=>{
    last=s;$('conn').className='dot on';
    $('status').textContent=
      `Bed   X=${s.bedX} Y=${s.bedY} Z=${s.bedZ} cm\n`+
      `Cart  By=${s.by} cm${s.byTracked?'':' (UNTRACKED - set By)'}${s.goPending?'  [go: strafing]':''}\n`+
      `Arm   x=${s.x} y=${s.y} z=${s.z}  pitch=${s.pitch} roll=${s.roll} claw=${s.claw}\n`+
      `Chassis ${s.driving?'MOVING':'stopped'}   Battery ${(s.bat/1000).toFixed(2)} V`;
  }).catch(()=>{$('conn').className='dot off';$('status').textContent='disconnected - check WiFi "NexArm"';})
  .finally(()=>setTimeout(poll,500));
}
poll();
</script>
</body></html>
)HTML";
