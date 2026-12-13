// The control page served at http://192.168.4.1
#pragma once
#include <Arduino.h>

static const char PAGE_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Ottomon</title>
<style>
:root{--bg:#f4f7f6;--card:#fff;--ink:#17323a;--teal:#2bb3a3;--coral:#ff7a5c;--line:#d9e3e1}
@media(prefers-color-scheme:dark){:root{--bg:#10201f;--card:#1a2e2d;--ink:#e6f2ef;--line:#2c4442}}
*{box-sizing:border-box}body{margin:0;font:16px system-ui,sans-serif;background:var(--bg);color:var(--ink)}
main{max-width:420px;margin:0 auto;padding:16px}
h1{font-size:22px;margin:4px 0 2px}#st{font-size:13px;opacity:.75;min-height:18px;margin-bottom:12px}
.card{background:var(--card);border:1px solid var(--line);border-radius:16px;padding:14px;margin-bottom:14px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
button{font:inherit;font-weight:600;border:0;border-radius:14px;padding:16px 8px;background:var(--teal);color:#fff;touch-action:manipulation}
button:active{filter:brightness(.85)}button.stop{background:var(--coral)}button.soft{background:transparent;color:var(--ink);border:1px solid var(--line)}
.row{display:flex;align-items:center;gap:8px;margin:8px 0}.row span{flex:1}.row b{width:34px;text-align:center}
.row button{padding:8px 14px;border-radius:10px}label{font-size:14px}input[type=range]{width:100%}
summary{font-weight:600;cursor:pointer}p{font-size:13px;opacity:.8;margin:8px 0}
</style></head><body><main>
<h1>Ottomon</h1><div id="st">connecting</div>
<div class="card"><div class="pad">
<span></span><button data-c="forward 4">Forward</button><span></span>
<button data-c="left 4">Left</button><button class="stop" data-c="stop">Stop</button><button data-c="right 4">Right</button>
<span></span><button data-c="back 4">Back</button><span></span>
</div></div>
<div class="card"><div class="pad">
<button data-c="sway 3">Sway</button><button data-c="bounce 4">Bounce</button><button data-c="shimmy 6">Shimmy</button>
</div>
<div class="row"><label for="sp">Speed</label></div><input id="sp" type="range" min="0.6" max="1.6" step="0.1" value="1">
</div>
<details class="card"><summary>Setup</summary>
<p>1. Press Centre, then fit each horn so the feet point straight ahead and the soles are flat.
2. Press Toes out: both feet must turn outward. Press Lean: both soles must tip the same way, lifting the robot's right foot.
Tick Reverse for any joint that goes the wrong way. 3. Nudge the trims until it stands square, then Save.</p>
<div class="pad"><button class="soft" data-c="centre">Centre</button><button class="soft" data-c="pose 10 10 0 0">Toes out</button>
<button class="soft" data-c="pose 0 0 12 -12">Lean</button></div>
<div id="joints"></div>
<div class="pad" style="margin-top:10px"><button data-c="save">Save</button><button class="soft" data-c="relax">Relax</button>
<button class="soft" data-c="home">Stand</button></div>
</details>
</main><script>
const names=['hipL','hipR','ankleL','ankleR'],labels=['Left hip','Right hip','Left ankle','Right ankle'];
let state=null;const $=s=>document.querySelector(s);
async function cmd(c){try{const r=await fetch('/api/cmd?c='+encodeURIComponent(c),{method:'POST'});show(await r.json())}catch(e){$('#st').textContent='no connection'}}
function show(s){state=s;$('#st').textContent=(s.calibrating?'setup':s.move)+(s.servos?'':' (relaxed)');
 names.forEach((n,j)=>{$('#t'+j).textContent=s.trim[j];$('#r'+j).checked=!!s.reverse[j]});
 if(document.activeElement!==$('#sp'))$('#sp').value=s.speed}
$('#joints').innerHTML=names.map((n,j)=>`<div class="row"><span>${labels[j]}</span><button class="soft" data-t="${j},-1">-</button><b id="t${j}">0</b><button class="soft" data-t="${j},1">+</button><label><input type="checkbox" id="r${j}"> Reverse</label></div>`).join('');
document.addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;
 if(b.dataset.c)cmd(b.dataset.c);
 if(b.dataset.t&&state){const [j,d]=b.dataset.t.split(',').map(Number);cmd('trim '+names[j]+' '+(state.trim[j]+d))}});
document.addEventListener('change',e=>{if(e.target.id==='sp')cmd('speed '+e.target.value);
 if(e.target.id&&e.target.id[0]==='r')cmd('rev '+names[+e.target.id[1]]+' '+(e.target.checked?1:0))});
async function poll(){try{show(await(await fetch('/api/state')).json())}catch(e){$('#st').textContent='no connection'}}
poll();setInterval(poll,1500);
</script></body></html>)HTML";
