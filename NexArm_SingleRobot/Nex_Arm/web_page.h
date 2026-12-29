// Self-contained page for the left cart. No Internet assets or browser plugins.
#pragma once
#include <Arduino.h>
const char WEB_PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>NexArm · Left cart</title>
<style>
:root{--ink:#152a35;--quiet:#536973;--line:#d7e1e3;--bg:#eff3f4;--teal:#006d62;--light:#e4f3ef;--red:#b8312e;--amber:#844500}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.42 system-ui,-apple-system,sans-serif;font-variant-numeric:tabular-nums}
header{position:sticky;top:0;z-index:3;background:var(--ink);color:white}
.wrap,main{max-width:1100px;margin:auto;padding:0 20px}
.bar,.row,.heading,.line{display:flex;align-items:center;gap:10px;min-width:0}
.heading,.bar{justify-content:space-between}
.bar{min-height:68px}
.brand{display:flex;align-items:center;gap:10px;font-weight:710;font-size:21px;letter-spacing:-.6px}
#link{font-size:13px;color:#b9d0d4;display:flex;gap:7px;align-items:center}
#link:before{content:'';width:9px;height:9px;border-radius:50%;background:#ff947c}
#link.up:before{background:#5ce5bc}
#state{flex:1;text-align:center;font-weight:600}
#stop{background:#c3322e;color:white;border:1px solid #fc8b82;letter-spacing:.3px}
#stop span{display:inline-block;background:white;width:10px;height:10px;margin-right:8px;border-radius:1px}
#feedback{font-size:13px;padding:8px 0 10px;color:#e1eeef;border-top:1px solid #36505a;overflow-wrap:anywhere}
#feedback.bad{color:#ffbc99}
main{padding-top:18px;padding-bottom:24px}
h2{font-size:18px;letter-spacing:-.3px;margin:0}
small,p,.muted{color:var(--quiet);font-size:13px}
p{margin:7px 0 0}
section{background:white;border:1px solid var(--line);border-radius:15px;padding:18px;box-shadow:0 2px 3px #152a3505;min-width:0}
.cols{display:grid;grid-template-columns:1.16fr 1fr;gap:15px;margin-top:15px}
.col{display:flex;flex-direction:column;gap:15px;min-width:0}
.col section:last-child{flex:1}
button,input{font:inherit;color:inherit;border-radius:8px;min-width:0}
button{min-height:42px;font-weight:620;cursor:pointer;padding:8px 14px;touch-action:manipulation;border:1px solid var(--line);background:#f2f6f7;-webkit-user-select:none;user-select:none}
button:hover:enabled{filter:brightness(.96)}
button:active:enabled,button.active{background:#cfe8e2;transform:translateY(1px)}
:focus-visible{outline:3px solid #e09421;outline-offset:2px}
button.primary{background:var(--teal);color:white;border-color:var(--teal)}
button:disabled,input:disabled{opacity:.5;cursor:default}
button.sub{background:var(--light);color:var(--teal);font-size:14px;min-height:36px;border:0}
input:not([type=range]){padding:8px 9px;border:1px solid #b9cbd0;width:100%;background:#fbfcfd;font-size:16px}
input:user-invalid{border-color:var(--red)}
input[type=range]{width:100%;margin:0;height:36px;accent-color:var(--teal);cursor:pointer}
label{font-size:14px;font-weight:580}
label input:not([type=range]){display:block;margin-top:4px;font-weight:480}
.flex>*{flex:1;min-width:0}
.flex{align-items:end;margin-top:12px}
.bad,.warn{color:var(--amber)}
#lock,.warn{background:#fff1d8;padding:9px 12px;border-radius:8px;margin-top:10px;color:var(--amber);font-size:14px}
#readings{display:grid;grid-template-columns:1.15fr 1fr .8fr;gap:16px}
#readings>div+div{border-left:1px solid var(--line);padding-left:18px}
#readings strong{display:block;font-size:16px;margin-top:3px}
#reported,#byText,#bed{letter-spacing:.1px}
#lastCmd{font-size:13px;color:var(--quiet);margin-top:3px}
#bedRow{margin-top:14px}
#bedRow button,.go{flex:.78}
.placement{border-top:1px solid var(--line);margin-top:14px;padding-top:12px}
.placement label{flex:1}
.line{display:grid;grid-template-columns:78px minmax(50px,1fr) 88px;gap:14px;margin:8px 0}
.line small{font-weight:400}
.line input:not([type=range]){text-align:right;padding:6px}
#armFields{margin:16px 0}
#armFields .line:nth-child(4){padding-top:8px;border-top:1px solid var(--line)}
.motion{align-items:end}
.motion label{width:100px}
.motion button{flex:1}
.divider{border-top:1px solid var(--line);margin-top:18px;padding-top:16px}
#jogs{display:grid;grid-template-columns:repeat(6,1fr);gap:6px;margin-top:12px}
#jogs button{padding:6px;min-height:44px}
#step{width:72px;display:inline;margin:0 0 0 6px}
#mode{display:flex;background:var(--bg);border-radius:9px;padding:4px;flex:1}
#mode button{flex:1;border:0;padding:6px 8px;min-height:34px;background:transparent;font-size:14px}
#mode [aria-pressed=true]{background:white;box-shadow:0 1px 3px #10263425;color:var(--teal)}
#msLabel{width:112px;}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:14px 0}
.pad button{padding:8px 2px;touch-action:none;min-height:62px;-webkit-touch-callout:none;font-size:13px}
.pad b{display:block;font-size:23px;line-height:1.15}
#center{background:#ffebe9;color:var(--red);border-color:#f5c6c2}
#console{background:var(--ink);color:#d3f6ee;border-radius:9px;padding:12px;white-space:pre-wrap;overflow-y:auto;height:160px;overflow-wrap:anywhere;font:13px/1.55 ui-monospace,Menlo,monospace;margin:12px 0 0}
#console:empty:before{content:"Command replies will appear here.";color:#afc5cf}
#cmd{flex:1;font-family:ui-monospace,monospace}
footer{text-align:center;margin-top:16px;color:var(--quiet);font-size:13px}
@media(max-width:820px){.wrap,main{padding-left:12px;padding-right:12px}.cols{grid-template-columns:1fr}.col{display:contents}#readings{grid-template-columns:1fr 1fr}#readings>div:first-child{grid-column:1/-1}#readings>div:nth-child(2){border:0;padding:0}#readings{gap:10px}section{padding:15px}#state{font-size:13px}.bar{min-height:60px}.brand{font-size:18px}.brand svg{width:26px}}
@media(max-width:540px){.bar{display:grid;grid-template-columns:1fr auto;gap:2px 8px;padding:8px 0}.brand{gap:6px;grid-column:1;grid-row:1}#state{text-align:right;font-size:12px}#stop{grid-row:1/3;grid-column:2}#state{grid-column:1;text-align:left}#link{grid-column:1;grid-row:1;justify-self:end;font-size:12px}.brand svg{display:none}.line{gap:8px;grid-template-columns:67px 1fr 78px}.row{gap:7px}.motion button,.row button{padding:8px 9px}.placement{flex-wrap:wrap}.placement label{flex-basis:100px}#jogs{grid-template-columns:repeat(2,1fr)}#readings strong{font-size:14px}.heading h2{font-size:17px}#msLabel{width:95px}#feedback{font-size:12px}.cols{gap:12px}.motion label{width:84px}}
@media(max-width:365px){#link{font-size:0}.placement label{flex-basis:100%}.motion{flex-wrap:wrap}#mode button{padding:5px}.brand{font-size:17px}}
</style></head>
<body>
<header><div class="wrap">
<div class="bar"><div class="brand"><svg viewBox="0 0 36 36" fill="none" width="34" height="34" stroke="#78e4c9" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M4 31h19M8 31v-5h10v5M10 26l-4-12m10 12-4-13m0-5 12-4 2 6-13 5m14-5 2 5m-4 8-3-4 7-4 4 5-2 4"/><circle cx="9" cy="11" r="4.5"/></svg>NexArm</div>
<span id="link">Connecting</span><span id="state">Left cart</span>
<button id="stop"><span></span>STOP CART</button></div>
<div id="feedback" role="status">STOP cancels pending GO. An arm move already sent can continue.</div>
</div></header>
<main>
<section id="readings" aria-label="Controller status">
<div><small>AT32 report · X / Y / Z mm · P / R / C °</small><strong id="reported">Awaiting data</strong><div id="lastCmd"></div><small id="delta"></small></div>
<div><small>Bed estimate · XYZ cm</small><strong id="bed">—</strong><p id="age">Checking feedback</p></div>
<div><small>Left cart · center</small><strong id="byText">—</strong><p id="bat">Battery —</p></div>
</section>
<div class="cols">
<div class="col">
<section>
<div class="heading"><h2>Bed target</h2><button class="sub" data-c="where">Where</button></div>
<p>Level claw, 30 cm above the floor. The cart moves first for Y offsets over 2 cm.</p>
<div id="bedRow" class="row flex">
<label>X across <small>cm</small><input id="bx" type="number" step=".1" min="-2.7" max="35.3" required value="15"></label>
<label>Y along <small>cm</small><input id="byGoal" type="number" step=".1" min="0" max="203" required value="20"></label>
<button id="go" class="primary motionKey">GO</button></div>
<p>X −2.7 to 35.3 cm · Y 0 to 203 cm</p>
<div id="lock" hidden>GO locked. Realign the cart at the bed edge, measure the arm-box center along Y and set By.</div>
<div class="row placement"><label>Cart By <small>cm</small><input id="refY" type="number" step=".01" min="0" max="203" required placeholder="Measured Y"></label>
<button id="setBy" class="motionKey">Set By</button><small>Sets the reference.<br>Wheels stay still.</small></div>
</section>
<section>
<div class="heading"><h2>Arm position</h2><button id="read" class="sub">Read pose</button></div>
<p>Arm coordinates. Adjust the sliders, then press Move. Some combinations may be unreachable.</p>
<div id="armFields"></div>
<div class="row motion"><label>Time <small>ms</small><input id="armTime" type="number" value="1500" min="300" max="65535" required></label><button id="move" class="primary motionKey">Move</button><button id="home" class="motionKey">Home</button></div>
<div class="row flex"><button data-c="claw 0" class="relative">Open claw</button><button data-c="claw 60" class="relative">Close claw</button></div>
<p>Home moves to (200, 0, 200) mm and opens the claw.</p>
<div class="heading divider"><h2>Jog arm</h2><label>Step <small>mm</small><input id="step" type="number" min="1" max="100" value="5" required></label></div>
<div id="jogs"></div><p id="relativeNote">Jog and claw use the latest controller report.</p>
</section></div>
<div class="col">
<section>
<div class="heading"><h2>Chassis</h2><small>Mecanum drive</small></div>
<div class="line"><label for="speed">Speed</label><input type="range" id="speedSlider" min="1" max="100" value="30" aria-label="Speed slider"><input id="speed" type="number" min="1" max="100" value="30" required></div>
<div class="row motion"><div id="mode"><button id="holdMode" aria-pressed="true">Hold</button><button id="timedMode" aria-pressed="false">Timed</button></div>
<label id="msLabel">Time <small>ms</small><input id="driveTime" type="number" min="1" max="10000" value="300" disabled required></label></div>
<p id="hint">Press and hold a direction. Release to stop. Max 10 s.</p>
<div class="pad">
<button data-d="0,0,1"><b>↶</b>Turn left</button><button data-d="1,0,0"><b>↑</b>Forward</button><button data-d="0,0,-1"><b>↷</b>Turn right</button>
<button data-d="0,1,0"><b>←</b>Strafe left</button><button id="center">STOP<br>CART</button><button data-d="0,-1,0"><b>→</b>Strafe right</button>
<span></span><button data-d="-1,0,0"><b>↓</b>Reverse</button><span></span>
</div>
<p>Forward is toward the bed. Left decreases bed Y. Right increases it. Only strafing at speed 30 keeps the By estimate.</p>
<p class="warn">STOP only controls the cart and cancels pending GO. Keep a physical cutoff accessible.</p>
</section>
<section>
<div class="heading"><h2>Command station</h2><div class="row"><button class="sub" data-c="pos">Pos</button><button class="sub" data-c="help">Help</button></div></div>
<form id="box" class="row" style="margin-top:12px"><input id="cmd" placeholder="go 15 20" maxlength="95" aria-label="Command" autocomplete="off" autocapitalize="none" spellcheck="false"><button class="primary">Send</button></form>
<pre id="console" role="log"></pre>
<p id="notice"></p>
</section>
</div></div>
<footer>Left cart · Supervised bench testing only · Keep the arm and wheel paths clear.</footer>
</main>
<script>
'use strict';
const $=id=>document.getElementById(id), all=s=>document.querySelectorAll(s);
const client=Array.from(crypto.getRandomValues(new Uint32Array(2))).join('-');
const axes=[['x','X',100,480,1],['y','Y',-450,450,1],['z','Z',20,500,1],
 ['pitch','Pitch',-90,90,.1],['roll','Roll',-90,90,1],['claw','Claw',0,60,1]];
let last=null,online=false,dirty=false,editTarget='',timed=false,press=null,sending=false;
let timer=0,pollSequence=0,requestNumber=0,receivedAt=0;
function message(msg,error=false){
 $('feedback').textContent=msg;$('feedback').className=error?'bad':'';
}
function log(msg){
 const el=$('console');el.textContent=(el.textContent+msg+'\n').slice(-5000);
 el.scrollTop=el.scrollHeight;
}
function value(id){
 const el=$(id);
 if(!el.checkValidity()||!Number.isFinite(el.valueAsNumber)){
   el.reportValidity();throw Error('Check '+id+' ('+el.min+' to '+el.max+').');
 }
 return el.valueAsNumber;
}
function bind(id){
 const num=$(id),slider=$(id+'Slider');
 function change(){
   if(id!=='speed'){
     if(!dirty)editTarget=last?last.target.join():'';
     dirty=true;
   }
 }
 slider.oninput=()=>{num.value=slider.value;change();};
 num.oninput=()=>{if(num.checkValidity())slider.value=num.value;change();};
}
axes.forEach(([id,name,min,max,step],i)=>{
 const line=document.createElement('div');line.className='line';
 const attrs=' min="'+min+'" max="'+max+'" step="'+step+'"';
 line.innerHTML='<label for="'+id+'">'+name+' <small>'+(i<3?'mm':'°')+'</small></label>'+
  '<input type="range" aria-label="'+name+' slider" id="'+id+'Slider"'+attrs+'>'+
  '<input type="number" required id="'+id+'"'+attrs+'>';
 $('armFields').appendChild(line);bind(id);
 if(i<3)for(const sign of [1,-1]){
   const b=document.createElement('button');b.className='relative';
   b.textContent=name+(sign>0?' +':' −');
   b.onclick=()=>attempt(()=>{const d=[0,0,0];d[i]=sign*value('step');send('jog '+d.join(' '));});
   $('jogs').appendChild(b);
 }
});
bind('speed');
function fillPose(vals){
 axes.forEach(([id],i)=>{$(id).value=vals[i];$(id+'Slider').value=vals[i];});
 dirty=false;
}
function attempt(fn){try{fn();}catch(e){message(e.message,true);}}
function reported(s){return axes.map(([id])=>s[id]);}
function poseText(vals){return vals.slice(0,3).join(' / ')+' · '+vals.slice(3).join(' / ');}
function available(){return online&&last&&performance.now()-receivedAt<1000;}
function buttons(){
 const locked=!available()||sending||!!press||last.driving||last.goPending||last.armBusy||last.stopFailed;
 all('.motionKey').forEach(b=>b.disabled=locked);
 $('go').disabled=locked||!last.byTracked;
 all('.relative,#read').forEach(b=>b.disabled=locked||!last.fresh);
 all('[data-d]').forEach(b=>b.disabled=!!locked&&(!press||press.b!==b));
}
function draw(s){
 last=s;online=true;receivedAt=performance.now();
 $('link').textContent='Online';$('link').className='up';
 $('state').textContent='Left cart · '+(s.stopFailed?'STOP unconfirmed':s.goPending?
   (s.driving?'GO strafing':'GO settling'):s.driving?'Driving':s.armBusy?'Arm command active':'Cart idle');
 $('reported').textContent=s.fresh?poseText(reported(s)):'Awaiting fresh report';
 $('lastCmd').textContent='Last target  '+poseText(s.target);
 const diff=reported(s).slice(0,3).map((a,i)=>a-s.target[i]);
 $('delta').textContent=s.fresh&&diff.some(x=>x!==0)?'Report − target (XYZ mm)  '+diff.join(' / '):'';
 $('delta').className='bad';
 $('age').textContent=s.ageMs<0?'No AT32 response':'Last report '+s.ageMs+' ms ago';
 $('bed').textContent=s.byTracked&&s.fresh?[s.bedX,s.bedY,s.bedZ].join(' / '):'—';
 $('byText').textContent=s.byTracked?'By ≈ '+s.by+' cm':'By untracked';
 $('bat').textContent='Battery '+(s.bat>0?(s.bat/1000).toFixed(2)+' V':'—');
 $('lock').hidden=s.byTracked;$('notice').textContent=s.notice;
 $('relativeNote').textContent=s.fresh?'Jog and claw use the latest controller report.':'Read, jog and claw need a fresh AT32 report after motion.';
 if(!dirty)fillPose(s.target);
 if(press&&press.rev!==null&&(!s.driving||s.rev!==press.rev))clearPress();
 if(s.stopFailed)message(s.notice,true);
 buttons();
}
async function fetchWithLimit(url,options,timeout){
 const controller=new AbortController(),t=setTimeout(()=>controller.abort(),timeout);
 try{
   const r=await fetch(url,{...options,cache:'no-store',signal:controller.signal});
   return {ok:r.ok,text:(await r.text()).trim(),rev:r.headers.get('X-Revision')};
 }finally{clearTimeout(t);}
}
async function poll(){
 clearTimeout(timer);
 if(document.hidden)return;
 const seq=++pollSequence;
 try{
   const r=await fetchWithLimit('/status?client='+client,{},950);
   if(seq!==pollSequence)return;
   if(!r.ok)throw Error();
   const s=JSON.parse(r.text);
   if(!Array.isArray(s.target)||!Number.isInteger(s.rev))throw Error();
   draw(s);
 }catch(e){
   if(seq!==pollSequence)return;
   online=false;$('link').className='';$('link').textContent='Offline';
   $('state').textContent='Motion unknown';$('reported').textContent='No live data';
   $('bed').textContent=$('byText').textContent=$('bat').textContent='—';
   $('delta').textContent='';$('age').textContent='Check NexArm Wi-Fi';$('notice').textContent='';
   if(press)stopCart();
   message('Connection lost. Verify motion and use the physical cutoff if needed.',true);
   buttons();
 }finally{if(seq===pollSequence)timer=setTimeout(poll,400);}
}
function post(c,rev){
 const body=new URLSearchParams({c,client,rev:String(rev),stamp:String(last?last.stamp:0)});
 return fetchWithLimit('/cmd',{method:'POST',body,keepalive:c==='stop'},c==='keep'?340:1200);
}
function clearPress(){
 if(!press)return;
 clearTimeout(press.timer);press.b.classList.remove('active');press=null;buttons();
}
async function stopCart(){
 const id=++requestNumber;
 sending=true;clearPress();buttons();message('Requesting cart stop…');
 try{
   const r=await post('stop',0);
   if(id!==requestNumber)return;
   log('> stop\n'+r.text);message(r.text,!r.ok);
 }catch(e){
   if(id===requestNumber)message('Stop unconfirmed. Check the cart and use the physical cutoff.',true);
 }finally{if(id===requestNumber){sending=false;poll();}}
}
async function renew(p){
 if(press!==p)return;
 try{
   if(!available())throw Error();
   const r=await post('keep',p.rev);
   if(press!==p)return;
   if(!r.ok)throw Error();
   p.timer=setTimeout(()=>renew(p),170);
 }catch(e){if(press===p)stopCart();}
}
async function send(c,p=null){
 c=c.trim().toLowerCase();if(!c)return;
 if(c==='stop')return stopCart();
 if(!available()||sending||(press&&p!==press)){
   message('Wait for a live connection and the current request to finish.',true);
   if(p)clearPress();return;
 }
 if(!p&&/^(hold|keep)\b/.test(c)){message('Use the direction pad for hold mode.',true);return;}
 const id=++requestNumber;
 sending=true;buttons();
 try{
   const r=await post(c,last.rev);
   if(id!==requestNumber)return;
   log('> '+c+'\n'+r.text);
   const lines=r.text.split('\n');
   message(lines.find(x=>x.startsWith('[ERR]'))||lines.find(x=>x.startsWith('[WARN]'))||lines[0],!r.ok||r.text.includes('[WARN]'));
   if(r.ok&&/^(arm|move|home|go|jog|claw)\b/.test(c))dirty=false;
   if(p&&press===p){
     if(!r.ok||!r.rev){clearPress();}
     else{p.rev=Number(r.rev);p.timer=setTimeout(()=>renew(p),170);}
   }
 }catch(e){
   if(id!==requestNumber)return;
   log('! No reply for '+c);
   if(p||/^(go|drive|right|left)\b/.test(c))stopCart();
   else message('No reply. Verify the robot before retrying.',true);
 }finally{
   if(id===requestNumber){sending=false;poll();}
 }
}
$('stop').onclick=$('center').onclick=stopCart;
$('go').onclick=()=>attempt(()=>send('go '+value('bx')+' '+value('byGoal')));
$('setBy').onclick=()=>attempt(()=>send('by '+value('refY')));
$('read').onclick=()=>{if(available()&&last.fresh){fillPose(reported(last));message('Copied the AT32 report. No motion sent.');}};
$('move').onclick=()=>attempt(()=>{
 if(dirty&&editTarget!==last.target.join()){message('Arm target changed while editing. Read the pose before moving.',true);return;}
 send('arm '+axes.map(([id])=>value(id)).join(' ')+' '+value('armTime'));
});
$('home').onclick=()=>{if(confirm('Move home and OPEN the claw? Check that the arm path is clear and the claw is empty.'))send('home');};
all('[data-c]').forEach(b=>b.onclick=()=>send(b.dataset.c));
$('box').onsubmit=e=>{
 e.preventDefault();const c=$('cmd').value.trim();
 if(/^home$/i.test(c))$('home').click();else send(c);
};
function mode(t){
 if(press)stopCart();
 timed=t;$('holdMode').setAttribute('aria-pressed',String(!t));$('timedMode').setAttribute('aria-pressed',String(t));
 $('driveTime').disabled=!t;
 $('hint').textContent=t?'Tap once to drive for 1–10,000 ms. Release does not stop a timed move.':'Press and hold a direction. Release to stop. Max 10 s.';
}
$('holdMode').onclick=()=>mode(false);$('timedMode').onclick=()=>mode(true);
function start(b,pointer){
 if(press||sending||!available()||b.disabled)return;
 attempt(()=>{
   const speed=value('speed'),axes=b.dataset.d.split(',').map(v=>Number(v)*speed).join(' ');
   if(timed){send('drive '+axes+' '+value('driveTime'));return;}
   press={b,pointer,rev:null};b.classList.add('active');send('hold '+axes,press);
 });
}
function release(e){if(press&&press.pointer===e.pointerId)stopCart();}
all('[data-d]').forEach(b=>{
 b.oncontextmenu=e=>e.preventDefault();
 b.onpointerdown=e=>{
   if(e.button!==0||!e.isPrimary||press)return;
   e.preventDefault();
   if(!timed)b.setPointerCapture(e.pointerId);
   start(b,e.pointerId);
 };
 b.onlostpointercapture=release;
 b.onpointermove=e=>{
   if(!press||press.pointer!==e.pointerId)return;
   const r=b.getBoundingClientRect();
   if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)stopCart();
 };
 b.onkeydown=e=>{if(e.key===' '||e.key==='Enter'){e.preventDefault();if(!e.repeat)start(b,'key');}};
 b.onkeyup=e=>{if((e.key===' '||e.key==='Enter')&&press&&press.pointer==='key')stopCart();};
 b.onblur=()=>{if(press&&press.b===b&&press.pointer==='key')stopCart();};
});
window.addEventListener('pointerup',release,true);
window.addEventListener('pointercancel',release,true);
window.addEventListener('keydown',e=>{if(e.key==='Escape'&&!e.repeat)stopCart();});
window.addEventListener('blur',()=>{if(press)stopCart();});
function hidden(){
 if(press||sending||(last&&last.ownDrive))stopCart();
 ++pollSequence;clearTimeout(timer);online=false;buttons();
}
window.addEventListener('pagehide',hidden);
document.addEventListener('visibilitychange',()=>{if(document.hidden)hidden();else poll();});
window.addEventListener('pageshow',e=>{if(e.persisted)poll();});
buttons();poll();
</script></body></html>
)HTML";
