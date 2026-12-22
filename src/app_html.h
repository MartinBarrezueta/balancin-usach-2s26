// app_html.h : página de control que sirve el ESP32 (no necesita internet)
#pragma once
#include <Arduino.h>

static const char APP_HTML[] PROGMEM = R"=====(<!doctype html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Balancín USACH</title>
<style>
:root{--bg:#10151c;--card:#19212c;--ink:#e8edf3;--mut:#8b98a8;--ok:#2fbf8a;--warn:#e8a53a;--bad:#e5484d;--acc:#4c9aff}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px system-ui,sans-serif;-webkit-user-select:none;user-select:none}
header{position:sticky;top:0;z-index:5;background:var(--bg);padding:10px 12px;display:flex;gap:8px;align-items:center;border-bottom:1px solid #263142}
#badge{padding:4px 10px;border-radius:99px;font-weight:600;background:#334;font-size:13px}
.b0{background:#3a4658}.b1{background:var(--warn);color:#111}.b2{background:var(--ok);color:#06251a}.b3{background:var(--bad)}
#stop{margin-left:auto;background:var(--bad);color:#fff;border:0;border-radius:10px;padding:12px 16px;font-weight:800;font-size:16px}
main{padding:10px;max-width:760px;margin:auto;display:grid;gap:10px}
section{background:var(--card);border-radius:12px;padding:12px}
h2{margin:0 0 8px;font-size:13px;letter-spacing:.06em;text-transform:uppercase;color:var(--mut)}
button{background:#2a3647;color:var(--ink);border:0;border-radius:9px;padding:10px 12px;font-size:14px}
button.p{background:var(--acc);color:#04162e;font-weight:700}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.big{font-size:34px;font-weight:700;font-variant-numeric:tabular-nums}
.mut{color:var(--mut);font-size:12px}
input[type=range]{width:100%;height:36px}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(130px,1fr));gap:8px}
label{display:block;font-size:12px;color:var(--mut)}
input[type=number]{width:100%;background:#0f151d;color:var(--ink);border:1px solid #2b394d;border-radius:8px;padding:8px;font-size:15px}
canvas{width:100%;height:150px;background:#0f151d;border-radius:8px}
.bars{display:flex;gap:4px;height:46px;align-items:flex-end}.bars i{flex:1;background:var(--acc);min-height:2px;border-radius:3px}
</style></head><body>
<header><span id="badge" class="b0">…</span><span id="mode" class="mut"></span>
<button id="stop" onclick="cmd('stop')">PARADA</button></header>
<main>
<section><h2>Estado</h2>
<div class="row"><div><div class="mut">ángulo</div><div class="big" id="ang">–</div></div>
<div><div class="mut">u equilibrio</div><div class="big" id="u">–</div></div>
<div><div class="mut">error línea</div><div class="big" id="el">–</div></div>
<div><div class="mut">rumbo ψ / ref</div><div class="big" id="ps">–</div></div></div>
<canvas id="cv" width="700" height="300"></canvas>
<div class="mut" id="stats"></div></section>

<section><h2>Control</h2>
<div class="row"><button class="p" onclick="cmd('arm')">ARMAR</button><button onclick="cmd('disarm')">Desarmar</button>
<button id="bmode" onclick="toggleMode()">Modo: manual</button></div>
<div class="mut" style="margin:6px 0">Armar: sostén el robot vertical; arranca solo tras 0,5 s dentro de ±3°.</div>
<label>Avance <span id="avv">0</span></label><input type="range" id="av" min="-100" max="100" value="0">
<label>Giro (velocidad de guiñada pedida; en 0 mantiene el rumbo) <span id="giv">0</span></label><input type="range" id="gi" min="-100" max="100" value="0"></section>

<section><h2>Ganancias y parámetros</h2><div class="grid" id="params"></div>
<div class="row" style="margin-top:10px"><button class="p" onclick="apply()">Aplicar</button><button onclick="cmd('save')">Guardar en memoria</button><button onclick="loadP()">Releer</button></div>
<div class="row" style="margin-top:8px"><button onclick="nudge(-0.1)">θ0 −0,1°</button><button onclick="nudge(0.1)">θ0 +0,1°</button>
<span class="mut">Si el robot se va hacia adelante, baja θ0 en pasos de 0,1°; si se va hacia atrás, súbelo.</span></div></section>

<section><h2>Calibración</h2>
<div class="row"><button onclick="cmd('zero')">Fijar cero (θ0 = ángulo actual)</button><button onclick="cmd('gyrocal')">Calibrar giroscopio</button></div>
<div class="mut" style="margin:6px 0">Fijar cero: con el robot sostenido en su punto de equilibrio. Calibrar giroscopio: robot quieto, 2 s.</div>
<div class="row"><button onclick="cmd('linecal1')">Calibrar línea: iniciar</button><button onclick="cmd('linecal0')">terminar</button></div>
<div class="bars" id="bars" style="margin-top:8px"></div>
<h2 style="margin-top:12px">Prueba de motores (solo desarmado, ruedas en el aire)</h2>
<label>Izquierdo (PWM) <span id="tlv">0</span></label><input type="range" id="tl" min="-255" max="255" value="0">
<label>Derecho (PWM) <span id="trv">0</span></label><input type="range" id="tr" min="-255" max="255" value="0">
<div class="mut">Sube despacio hasta que la rueda empiece a girar: ese es el PWM de arranque (Tabla 14). La compensación recomendada es ≈ 0,75 × ese valor.</div></section>

<section><h2>Registro</h2>
<div class="row"><button class="p" onclick="cmd('rec')">Grabar 8 s</button><a href="/log" download="balancin_log.csv"><button>Descargar CSV</button></a><span class="mut" id="rec"></span></div>
<div class="mut">Columnas: t_ms, dt_us, ang, gyro, u_bal, u_giro, e_linea, psi, psi_ref, pwmL, pwmR</div></section>
</main>
<script>
const $=id=>document.getElementById(id);
const NAMES={kp:'Kp (PWM/°)',ki:'Ki (PWM/°·s)',kd:'Kd (PWM/°/s)',theta0:'θ0 (°)',tau:'τ filtro (s)',iMax:'tope integral',pwmMax:'PWM máx',dzL:'zona muerta izq',dzR:'zona muerta der',leanMax:'inclin. máx manual (°)',giroMax:'giro máx (PWM)',leanCrucero:'inclin. crucero (°)',kpLin:'Kp línea (°/s por canal)',kdLin:'Kd línea (°/s por canal/s)',kpH:'Kp rumbo (PWM/°)',kiH:'Ki rumbo (PWM/°·s)',kdH:'Kd rumbo (PWM/°/s)',yawRateMax:'giro máx manual (°/s)',yawLead:'adelanto máx rumbo (°)'};
const STN=['DESARMADO','ARMANDO','EN MARCHA','CAÍDO'];
let auto=false,hist=[],busy=false;
async function j(u){try{const r=await fetch(u,{cache:'no-store'});return await r.json()}catch(e){return null}}
async function cmd(c){await j('/c?c='+c)}
function toggleMode(){auto=!auto;j('/c?c='+(auto?'auto':'manual'));$('bmode').textContent='Modo: '+(auto?'autónomo':'manual')}
async function loadP(){const p=await j('/p');if(!p)return;const g=$('params');g.innerHTML='';
 for(const k in NAMES){const d=document.createElement('div');d.innerHTML='<label>'+NAMES[k]+'</label><input type="number" step="any" id="p_'+k+'" value="'+p[k]+'">';g.appendChild(d)}}
async function apply(){let q='';for(const k in NAMES){q+=k+'='+$('p_'+k).value+'&'}await j('/set?'+q);loadP()}
async function nudge(d){const v=parseFloat($('p_theta0').value)+d;$('p_theta0').value=v.toFixed(2);await j('/set?theta0='+v);}
function draw(){const c=$('cv'),x=c.getContext('2d');x.clearRect(0,0,c.width,c.height);const W=c.width,H=c.height;
 x.strokeStyle='#2b394d';x.beginPath();x.moveTo(0,H/2);x.lineTo(W,H/2);x.stroke();
 const line=(k,sc,col)=>{x.strokeStyle=col;x.lineWidth=2;x.beginPath();hist.forEach((h,i)=>{const X=i/150*W,Y=H/2-h[k]*sc;i?x.lineTo(X,Y):x.moveTo(X,Y)});x.stroke()};
 line(0,H/2/15,'#4c9aff');line(1,H/2/165,'#e8a53a');
 x.fillStyle='#8b98a8';x.font='18px sans-serif';x.fillText('azul: ángulo (±15°)   naranja: u (±165)',8,22)}
async function tick(){if(busy)return;busy=true;const t=await j('/t');busy=false;if(!t)return;
 $('badge').textContent=STN[t.st];$('badge').className='b'+t.st;$('mode').textContent=(t.au?'autónomo':'manual')+(t.imu?'':' · IMU SIN RESPUESTA');
 $('ang').textContent=t.a.toFixed(2)+'°';$('u').textContent=t.u.toFixed(0);$('el').textContent=t.f?t.e.toFixed(2):'sin línea';$('ps').textContent=t.ps.toFixed(1)+'° / '+t.pf.toFixed(1)+'°';
 $('stats').textContent='bucle '+t.hz+' Hz · dt máx '+t.dm+' µs · dt medio '+t.dd+' µs · PWM '+t.pl+' / '+t.pr;
 $('rec').textContent=t.rc?'grabando…':(t.rn?t.rn+' muestras listas':'');
 hist.push([t.a,t.u]);if(hist.length>150)hist.shift();draw();
 $('bars').innerHTML=t.ls.map(v=>'<i style="height:'+Math.max(2,v/10)+'%"></i>').join('')}
setInterval(tick,100);
function sendCtl(){if(!auto)j('/ctl?av='+$('av').value+'&gi='+$('gi').value)}
setInterval(sendCtl,100);
for(const id of['av','gi']){const e=$(id);e.oninput=()=>{$(id+'v').textContent=e.value};
 const rel=()=>{e.value=0;$(id+'v').textContent=0};e.addEventListener('pointerup',rel);e.addEventListener('touchend',rel)}
let tm=0;for(const id of['tl','tr']){const e=$(id);e.oninput=()=>{$(id+'v').textContent=e.value};
 const rel=()=>{e.value=0;$(id+'v').textContent=0};e.addEventListener('pointerup',rel);e.addEventListener('touchend',rel)}
setInterval(()=>{const l=+$('tl').value,r=+$('tr').value;if(l||r)j('/mt?l='+l+'&r='+r)},100);
loadP();
</script></body></html>)=====";
