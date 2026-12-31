"""python show.py course2.json runs/a/best.pt out.html : a page that replays flights of a trained pilot, from above. Simulator only."""
import sys, json, torch
from whoop_env import Course, Env
from train import Pilot, priv, test
c = Course(sys.argv[1]); d = torch.load(sys.argv[2], weights_only=True); e = Env(c, 2); net = Pilot(e.nobs, e.nact, priv(e).shape[1]); net.load_state_dict(d['net'])
res = test(net, c, 2000, seed=77); _, tr, how, T = test(net, c, 12, seed=5, keep=12); F = []
for k in range(12):
    n = int(round(float(T[k])/Env.CTRL)); F.append(dict(how=how[k], t=round(float(T[k]), 2), p=[[round(float(v), 3) for v in (*t[k, :3], t[k, 5], t[k, 6:9].norm())] for t in tr[:n]]))
D = json.dumps(dict(loops=[[n, [[round(v, 3) for v in p] for p in q]] for n, q in zip(c.names, c.corner.tolist())], path=[[round(v, 3) for v in p] for p in c.pts.tolist()], flights=F, res=res, box=Env.BOX, dt=Env.CTRL))
open(sys.argv[3], 'w', encoding='utf-8').write('''<!DOCTYPE html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Practice flights</title>
<style>:root{color-scheme:light dark;--bg:#f7f7f5;--fg:#1d1f22;--mut:#6b7075;--line:#d5d7d9}@media(prefers-color-scheme:dark){:root{--bg:#15171a;--fg:#eceeef;--mut:#9aa0a6;--line:#33373c}}
body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.5 system-ui,sans-serif}main{max-width:820px;margin:auto;padding:20px 16px}h1{font-size:22px;margin:0 0 4px}p{margin:4px 0;color:var(--mut)}canvas{width:100%;display:block;margin:12px 0;touch-action:none}
.r{display:flex;gap:12px;align-items:center;flex-wrap:wrap}button,select{font:inherit;padding:6px 14px;min-height:40px;border-radius:8px;border:1px solid var(--line);background:none;color:inherit}input{flex:1;min-width:140px}option{color:#111;background:#fff}</style>
<main><h1>Practice flights, seen from above</h1><p id="s"></p><canvas id="c"></canvas><div class="r"><button id="b">Pause</button><select id="v" aria-label="Speed"><option value="1">Real speed</option><option value=".5" selected>Half speed</option><option value=".25">Quarter speed</option></select><select id="f" aria-label="Flight"></select><input id="t" type="range" min="0" max="1" step=".001" value="0" aria-label="Time"></div><p id="n"></p><p>Dashed line: the course as drawn. This is the simulator, not the real drone.</p></main>
<script>const D='''+D+''';const $=i=>document.getElementById(i),c=$('c'),x=c.getContext('2d'),col={red:'#d9413b',yellow:'#d9a514',blue:'#3b78d9'};let t=0,play=1,last=0;
const R=D.res;$('s').textContent=Math.round(R.clean*1000)/10+' % of 2,000 test flights got through without touching anything'+(R.time?', half of them in '+R.time.toFixed(1)+' s or less':'')+'.';
D.flights.forEach((f,i)=>$('f').add(new Option('Flight '+(i+1)+(f.how=='done'?': '+f.t.toFixed(1)+' s':': crashed'),i)));$('f').add(new Option('All 12 at once',-1));
const [X0,X1]=D.box[0],[Y0,Y1]=D.box[1];let S;function size(){const w=c.clientWidth,d=devicePixelRatio||1;S=w/(Y1-Y0+.2);c.style.height=S*(X1-X0+.2)+'px';c.width=w*d;c.height=S*(X1-X0+.2)*d;x.setTransform(d,0,0,d,0,0)}
const P=(a,b)=>[(b-Y0+.1)*S,(X1+.1-a)*S],css=n=>getComputedStyle(document.documentElement).getPropertyValue(n);
function draw(){const all=$('f').value==-1,fs=all?D.flights:[D.flights[$('f').value]],T=Math.max(...fs.map(f=>f.p.length-1))*D.dt;x.clearRect(0,0,c.width,c.height);x.lineCap='round';x.lineJoin='round';
x.strokeStyle=css('--line');x.lineWidth=1;const q=P(X1,Y0);x.strokeRect(q[0],q[1],(Y1-Y0)*S,(X1-X0)*S);x.fillStyle=css('--mut');x.font='13px system-ui';x.fillText('wall side',q[0]+8,q[1]+18);x.fillText('room side',q[0]+8,P(X0,Y0)[1]-8);
x.setLineDash([4,6]);x.beginPath();D.path.forEach((p,i)=>x[i?'lineTo':'moveTo'](...P(p[0],p[1])));x.strokeStyle=css('--mut');x.stroke();x.setLineDash([]);
for(const f of fs){const i=Math.min(t/D.dt,f.p.length-1),k=Math.floor(i),w=i-k,a=f.p[k],b=f.p[Math.min(k+1,f.p.length-1)];x.lineWidth=all?1.5:3;x.globalAlpha=all?.4:.8;for(let j=1;j<=k;j++){const v=Math.min(f.p[j][4]/3.5,1);x.strokeStyle=`hsl(${210-190*v} 75% 50%)`;x.beginPath();x.moveTo(...P(f.p[j-1][0],f.p[j-1][1]));x.lineTo(...P(f.p[j][0],f.p[j][1]));x.stroke()}x.globalAlpha=1;
const m=P(a[0]+(b[0]-a[0])*w,a[1]+(b[1]-a[1])*w),r=.055*S;x.fillStyle=f.how!='done'&&k>=f.p.length-1?'#d9413b':css('--fg');x.beginPath();x.arc(m[0],m[1],r,0,7);x.fill();x.strokeStyle=x.fillStyle;x.lineWidth=2;x.beginPath();x.moveTo(...m);x.lineTo(m[0]+Math.sin(a[3])*r*2.2,m[1]-Math.cos(a[3])*r*2.2);x.stroke();
if(!all)$('n').textContent='Speed '+a[4].toFixed(1)+' m/s, '+Math.round(-a[2]*100)+' cm above the floor, '+Math.min(t,T).toFixed(1)+' s'}if(all)$('n').textContent=Math.min(t,T).toFixed(1)+' s';
for(const [n,p] of D.loops){const y=p.map(q=>q[1]),i=y.indexOf(Math.min(...y)),j=y.indexOf(Math.max(...y));x.strokeStyle=col[n]||'#888';x.lineWidth=5;x.beginPath();x.moveTo(...P(p[i][0],p[i][1]));x.lineTo(...P(p[j][0],p[j][1]));x.stroke()}$('t').value=t/T;return T}
function go(n){const dt=Math.min((n-last)/1000,.1);last=n;if(play){t+=dt*$('v').value;const T=draw();if(t>T+.8)t=0}requestAnimationFrame(go)}
$('b').onclick=()=>{play=!play;$('b').textContent=play?'Pause':'Play'};$('f').onchange=()=>{t=0;draw()};$('t').oninput=()=>{play=0;$('b').textContent='Play';t=$('t').value*Math.max(...($('f').value==-1?D.flights:[D.flights[$('f').value]]).map(f=>f.p.length-1))*D.dt;draw()};addEventListener('resize',()=>{size();draw()});size();requestAnimationFrame(go);</script></html>''')
print(res)
