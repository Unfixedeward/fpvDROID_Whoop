"""Teaches a small network to fly a drawn course as fast as it can without a crash. Simulator only.
python train.py course2.json --out runs/a --hours 8        (run it again to go on where it stopped; a file named STOP in --out ends it)"""
import argparse, json, math, os, time, torch, torch.nn as nn
from whoop_env import Course, Env

class Pilot(nn.Module):
    def __init__(self, nobs, nact, npriv):
        super().__init__(); f = lambda a, b: nn.Sequential(nn.Linear(a, 128), nn.ELU(), nn.Linear(128, 128), nn.ELU(), nn.Linear(128, b))
        self.pi, self.vf = f(nobs, nact), f(nobs+npriv, 1); self.logs = nn.Parameter(torch.full((nact,), -.7))
        self.register_buffer('m', torch.zeros(nobs)); self.register_buffer('s', torch.ones(nobs)); self.register_buffer('cnt', torch.tensor(1e-3))
        with torch.no_grad(): self.pi[-1].weight *= .05; self.pi[-1].bias *= 0
    def norm(self, o): return ((o-self.m)/self.s).clamp(-8, 8)
    def learn_norm(self, o):
        k = float(o.shape[0]); w = k/(float(self.cnt)+k); m, v = o.mean(0), o.var(0); d = m-self.m; self.s.copy_((((1-w)*self.s**2+w*v+w*(1-w)*d*d).sqrt()).clamp(min=.02)); self.m += w*d; self.cnt.copy_((self.cnt+k).clamp(max=2e7))
    def act(self, o): return self.pi(self.norm(o))
    def value(self, o, p): return self.vf(torch.cat([self.norm(o), p], 1))[:, 0]

def priv(e): return torch.cat([e.err*3, e.V-e.old[:, 0, 3:6], e.drift, e.kang[:, None]/14-1, e.kdrag, (e.hov[:, None]-1)*5, e.gain[:, None]-1, e.late[:, None]*10, e.wind, e.age[:, None]/10, e.s[:, None]/3], 1)

@torch.no_grad()
def test(net, course, n=1000, seed=123, hard=1., radius=.055, keep=0):
    e = Env(course, n, hard, seed, train=False); live = torch.ones(n, dtype=torch.bool); T = torch.zeros(n); how = [''] * n; vmax = torch.zeros(n); tr = []; near = torch.full((n,), 9.)
    for _ in range(int(e.max_t/e.CTRL)+1):
        if keep: tr.append(torch.cat([e.x, e.ang, e.V], 1)[:keep].clone())
        r, end, i = e.step(net.act(e.obs()), radius); vmax = torch.where(live, torch.maximum(vmax, i['speed']), vmax); near = torch.where(live, torch.minimum(near, i['near']), near)
        for k in (end & live).nonzero()[:, 0].tolist(): how[k] = 'done' if i['done'][k] else 'loop' if i['tube'][k] else 'wall' if i['crash'][k] else 'slow'; T[k] = i['time'][k]
        live &= ~end; e.reset(end.nonzero()[:, 0])
        if not live.any(): break
    ok = torch.tensor([h == 'done' for h in how]); t = T[ok]; q = lambda x, p: round(float(torch.quantile(x, p)), 2) if len(x) else None
    out = dict(clean=round(float(ok.float().mean()), 4), loop=how.count('loop')/n, wall=how.count('wall')/n, slow=how.count('slow')/n, time=q(t, .5), time90=q(t, .9), top_speed=q(vmax[ok], .5), nearest_cm=q(near[ok]*100, .5))
    return (out, tr, how, T) if keep else out

def main():
    a = argparse.ArgumentParser(); a.add_argument('course'); a.add_argument('--out', default='run'); a.add_argument('--hours', type=float, default=.2); a.add_argument('--n', type=int, default=2048); a.add_argument('--threads', type=int, default=0); a.add_argument('--seed', type=int, default=1); a.add_argument('--margin', type=float, default=.075); a.add_argument('--speed', type=float, default=99., help='m/s it should not go over'); a.add_argument('--rough', type=float, default=1., help='how far the drone, the air and its idea of its place may be off; 1: as measured or guessed'); a = a.parse_args()
    if a.threads: torch.set_num_threads(a.threads)
    torch.manual_seed(a.seed); os.makedirs(a.out, exist_ok=True); P = lambda f: os.path.join(a.out, f); t0 = time.time(); course = Course(a.course); H = 32
    e = Env(course, a.n, .15, a.seed); net = Pilot(e.nobs, e.nact, priv(e).shape[1]); opt = torch.optim.Adam(net.parameters(), 3e-4); st = dict(it=0, steps=0, hard=.15, rad=.03, best=-9., lr=5e-4, spent=0.)
    if os.path.exists(P('last.pt')):
        d = torch.load(P('last.pt'), weights_only=True); net.load_state_dict(d['net']); opt.load_state_dict(d['opt']); st = d['st']
    log = open(P('log.txt'), 'a', buffering=1); say = lambda s: (print(s, flush=True), log.write(s+'\n')); say(f'course: {course.describe()}; {course.length:.1f} m drawn; {a.n} drones; from round {st["it"]}')
    def save(f): torch.save(dict(net=net.state_dict(), opt=opt.state_dict(), st=st), P(f+'.tmp')); os.replace(P(f+'.tmp'), P(f))
    e.hard = st['hard']; e.reset(torch.arange(a.n)); o, p = e.obs(), priv(e); gam, lam = .985, .95; base = st['spent']; ends = dones = 0
    while time.time()-t0 < a.hours*3600 and not os.path.exists(P('STOP')):
        O, Q, A, L, Re, D, Va = [], [], [], [], [], [], []; e.hard = st['hard']
        with torch.no_grad():
            if st['it'] < 300 or st['it'] % 10 == 0: net.learn_norm(o)
            for _ in range(H):
                mu = net.act(o); sd = net.logs.exp(); x = mu+sd*torch.randn_like(mu); lp = (-.5*((x-mu)/sd)**2-net.logs).sum(1); v = net.value(o, p)
                r, end, i = e.step(x, st['rad']); r = r-.3*(i['speed']-a.speed).clamp(min=0); no, np_ = e.obs(), priv(e)
                if i['late'].any(): r = r+gam*net.value(no, np_)*(i['late'] & ~i['crash'] & ~i['done']).float()
                O.append(o); Q.append(p); A.append(x); L.append(lp); Re.append(r); D.append(end.float()); Va.append(v); ends += int(end.sum()); dones += int(i['done'].sum())
                k = end.nonzero()[:, 0]
                if len(k): e.reset(k); no, np_ = e.obs(), priv(e)
                o, p = no, np_
            nv = net.value(o, p); g = 0; ad = [None]*H
            for t in reversed(range(H)):
                nx = nv if t == H-1 else Va[t+1]; g = Re[t]+gam*nx*(1-D[t])-Va[t]+gam*lam*(1-D[t])*g; ad[t] = g
            O, Q, A, L, Va, ad = map(torch.cat, (O, Q, A, L, Va, ad)); ret = ad+Va; ad = (ad-ad.mean())/(ad.std()+1e-6)
        kl = 0
        for _ in range(4):
            for b in torch.randperm(len(O)).split(8192):
                mu = net.act(O[b]); lp = (-.5*((A[b]-mu)/net.logs.exp())**2-net.logs).sum(1); ra = (lp-L[b]).exp(); vl = ((net.value(O[b], Q[b])-ret[b])**2).mean()
                loss = -torch.minimum(ra*ad[b], ra.clamp(.8, 1.2)*ad[b]).mean()+.5*vl-.002*net.logs.sum()+.002*((mu.abs()-1).clamp(min=0)**2).sum(1).mean(); opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(net.parameters(), 1.); opt.step(); kl = .9*kl+.1*float((L[b]-lp).mean().detach())
            if kl > .03: break
        with torch.no_grad(): net.logs.clamp_(-2.5, 0)
        st['lr'] = min(max(st['lr']*(1/1.3 if kl > .015 else 1.15 if kl < .006 else 1), 5e-5), 1.5e-3); [g_.update(lr=st['lr']) for g_ in opt.param_groups]
        st['it'] += 1; st['steps'] += a.n*H; st['spent'] = base+time.time()-t0
        if st['it'] % 25 == 0:
            rate = dones/max(ends, 1); ends = dones = 0
            if rate > .75: st['hard'] = min(a.rough, st['hard']+.05); st['rad'] = min(a.margin, st['rad']+.003)
            m = test(net, course, 400, seed=st['it'], hard=a.rough); score = m['clean']*10-(m['time'] or 20)*.6 if m['clean'] > .5 else m['clean']; save('last.pt')
            if m['clean'] >= .7:
                m2 = test(net, course, 1500, seed=9, hard=a.rough); score = m2['clean']*30-m2['time']  # one more clean run in 30 is worth a second
                if score > st['best']: st['best'] = score; save('best.pt'); json.dump(m2, open(P('best.json'), 'w')); say(f'  best so far: {m2}')
            say(f"{st['it']} {st['steps']/1e6:.1f}M {st['spent']/60:.1f}min practice {rate:.2f} hard {st['hard']:.2f} rad {st['rad']:.3f} sd {float(net.logs.exp().mean().detach()):.2f} lr {st['lr']:.1e} test {m}")
    save('last.pt'); say('stopped')
if __name__ == '__main__': main()
