"""Thousands of simulated whoops at once, flying a drawn course (positions only, no pictures). Simulator only: it talks to
no radio and no drone. Axes: x away from the room, y right, z down, metres. Physics as desktop/pilot/sim.cpp."""
import json, math, torch
G = 9.81

def rot(roll, lean, yaw):  # maths.h body_to_world; lean = nose down
    cr, sr, cp, sp, cy, sy = roll.cos(), roll.sin(), lean.cos(), -lean.sin(), yaw.cos(), yaw.sin()
    return torch.stack([torch.stack([cp*cy, sr*sp*cy-cr*sy, cr*sp*cy+sr*sy], -1),
                        torch.stack([cp*sy, sr*sp*sy+cr*cy, cr*sp*sy-sr*cy], -1),
                        torch.stack([-sp, sr*cp, cr*cp], -1)], -2)

class Course:
    def __init__(self, file):
        d = json.load(open(file)); L = d['loops']
        if d.get('version') != 1 or not L or len(d['path']) < 2: raise ValueError('not a course file with loops and a path')
        self.names = [l['name'] for l in L]
        c = torch.tensor([l['corners'] for l in L], dtype=torch.float64); self.corner = c; self.tube = torch.tensor([l['tube_r'] for l in L], dtype=torch.float64)
        self.mid = c.mean(1); U, S, V = torch.linalg.svd(c - self.mid[:, None]); self.n = V[:, 2]
        self.n = self.n * torch.where(self.n[:, :1] < 0, -1., 1.)
        self.half = ((c + c.roll(-1, 1))/2 - self.mid[:, None]).norm(dim=-1).min(1).values  # middle to the nearest side
        self.u, self.v = V[:, 0], V[:, 1]
        p = torch.tensor(d['path'], dtype=torch.float64); keep = torch.cat([torch.tensor([True]), (p[1:]-p[:-1]).norm(dim=1) > 1e-4]); p = p[keep]
        p = self.tidy(p)
        s = torch.cat([torch.zeros(1, dtype=torch.float64), (p[1:]-p[:-1]).norm(dim=1).cumsum(0)])
        self.length = float(s[-1]); n = max(int(self.length/.04), 8); q = torch.linspace(0, self.length, n+1, dtype=torch.float64)
        i = torch.searchsorted(s, q, right=True).clamp(1, len(s)-1); w = ((q-s[i-1])/(s[i]-s[i-1]))[:, None]
        self.pts, self.s = p[i-1]*(1-w)+p[i]*w, q
        g = []  # the loops the path goes through, in order
        for k in range(len(p)-1):
            for j in range(len(L)):
                a, b = ((p[k]-self.mid[j])@self.n[j]).item(), ((p[k+1]-self.mid[j])@self.n[j]).item()
                if (a < 0) == (b < 0): continue
                t = a/(a-b); x = p[k]+(p[k+1]-p[k])*t - self.mid[j]
                if x.norm() < self.half[j]*1.05: g.append((float(s[k]+(s[k+1]-s[k])*t), j, 1 if b > a else -1))
        g.sort(); self.gates = g
        if not g: raise ValueError('the path goes through no loop')
    def tidy(self, p):
        """A drawn line may touch the middle of a loop, step back and go on: a wiggle within 30 cm of a loop is one pass, or none."""
        for j in range(len(self.mid)):
            a = ((p-self.mid[j])@self.n[j]); near = (p-self.mid[j]).norm(dim=1) < self.half[j]; x = [k for k in range(len(p)-1) if (a[k] < 0) != (a[k+1] < 0) and (near[k] or near[k+1])]; k = 0
            drop = set()
            while k < len(x)-1:
                if x[k+1]-x[k] <= 4 and float((p[x[k]+1:x[k+1]+1]-p[x[k]]).norm(dim=1).max()) < .3: drop |= set(range(x[k]+1, x[k+1]+1)); k += 2
                else: k += 1
            p = p[[k for k in range(len(p)) if k not in drop]]
        return p
    def describe(self): return ', '.join(f"{self.names[j]} {'out' if w > 0 else 'back'}" for _, j, w in self.gates)

class Env:
    CTRL, SUB = .05, 10  # the radio takes a command each 50 ms
    # the space really flown in on 2026-12-30, a little rounded: outside of it counts as a crash
    BOX = ((-1.75, 1.2), (-1.35, 1.35), (-1.6, -.12))
    LEAN, YAW = math.radians(35), math.radians(200)
    def __init__(self, course, n, hard=1., seed=0, train=True):
        self.c, self.n, self.hard, self.train = course, n, hard, train; self.g = torch.Generator().manual_seed(seed)
        f = lambda x: x.float(); c = course
        self.corner, self.mid, self.nrm, self.tube, self.half = f(c.corner), f(c.mid), f(c.n), f(c.tube), f(c.half)
        self.u, self.v = f(c.u), f(c.v); self.cu = ((self.corner-self.mid[:, None])*self.u[:, None]).sum(-1); self.cv = ((self.corner-self.mid[:, None])*self.v[:, None]).sum(-1)
        self.A = self.corner.reshape(-1, 3); self.E = (self.corner.roll(-1, 1)-self.corner).reshape(-1, 3); self.EE = (self.E**2).sum(-1); self.TR = self.tube.repeat_interleave(8)
        self.pts, self.ps = f(c.pts), f(c.s); self.K = len(c.gates)
        self.gs = torch.tensor([g[0] for g in c.gates]+[c.length]); self.gj = torch.tensor([g[1] for g in c.gates]); self.gw = torch.tensor([g[2] for g in c.gates]).float()
        # what the pilot is told of each target: middle, direction, size; the finish last, twice
        end = self.pts[-1]; self.tm = torch.cat([self.mid[self.gj], end[None], end[None]]); self.tn = torch.cat([self.nrm[self.gj]*self.gw[:, None], torch.zeros(2, 3)]); self.th = torch.cat([self.half[self.gj], torch.tensor([.3, .3])])
        self.max_t = max(20., c.length*4); self.zero(n); self.reset(torch.arange(n)); self.nobs = self.obs().shape[1]; self.nact = 4
    def zero(self, n):
        z = lambda *s: torch.zeros(n, *s)
        self.x, self.V, self.ang, self.rate, self.motor, self.wind = z(3), z(3), z(3), z(3), z()+1, z(3)
        self.hist = z(3, 4); self.age = z(); self.s = z(); self.gate = z().long(); self.err, self.drift, self.blind = z(4), z(4), z()
        self.kang, self.kdrag, self.hov, self.gain, self.late, self.off, self.sag, self.tm_ = z(), z(3), z(), z(), z(), z(2), z(), z(); self.late_obs = z(); self.old = z(3, 9); self.gust = z()
    def U(self, k, a, b, *s): return torch.rand(k, *s, generator=self.g)*(b-a)+a
    def N(self, k, *s): return torch.randn(k, *s, generator=self.g)
    def reset(self, i):
        k = len(i); h = self.hard
        if not k: return
        far = (self.U(k, 0, 1) < .7) & self.train; s0 = torch.where(far, self.U(k, 0, self.c.length*.95), torch.zeros(k)); j = (s0/self.ps[1]).long().clamp(max=len(self.ps)-2)
        d = self.pts[j+1]-self.pts[j]; d = d/d.norm(dim=1, keepdim=True)
        self.x[i] = self.pts[j]+self.N(k, 3)*.04; self.V[i] = d*(self.U(k, 0, 1.5)*far)[:, None]+self.N(k, 3)*.05
        self.ang[i] = torch.cat([self.N(k, 2)*.05, (torch.atan2(d[:, 1], d[:, 0])+self.N(k)*.25)[:, None]], 1); self.rate[i] = 0; self.motor[i] = 1; self.wind[i] = 0
        self.hist[i] = 0; self.age[i] = 0; self.s[i] = self.ps[j]; self.gate[i] = (self.gs[None, :-1] <= self.ps[j][:, None]).sum(1)
        self.err[i] = self.N(k, 4)*.02; self.drift[i] = 0; self.blind[i] = 0
        self.kang[i] = 14*(1+self.U(k, -.3, .4)*h); self.kdrag[i] = torch.tensor([.45, .45, .5])*(1+self.U(k, -.5, .9, 3)*h); self.hov[i] = 1+self.U(k, -.1, .1)*h
        self.gain[i] = 1+self.U(k, -.18, .05)*h; self.late[i] = .057+self.U(k, -.02, .05)*h; self.late_obs[i] = (self.U(k, 0, 1)*h); self.off[i] = self.N(k, 2)*math.radians(1.2)*h; self.sag[i] = self.U(k, 0, .006)*h; self.gust[i] = .4*self.U(k, .5, 1.6)
        self.old[i] = self.seen()[i][:, None]
    def seen(self):  # place, speed, angles, as the PC would believe them
        e = self.err; return torch.cat([self.x+e[:, :3], self.V+self.drift[:, :3], self.ang[:, :2]+self.off, self.ang[:, 2:]+e[:, 3:]], 1)
    def believed(self):  # 30 to 80 ms ago: between this one and the last
        w = (.6+self.late_obs[:, None]); o = self.old; return torch.where(w <= 1, o[:, 0]*(1-w)+o[:, 1]*w, o[:, 1]*(2-w)+o[:, 2]*(w-1))
    def obs(self):
        b = self.believed(); x, V, rl, yaw = b[:, :3], b[:, 3:6], b[:, 6:8], b[:, 8]; c, s = yaw.cos(), yaw.sin()
        turn = lambda d: torch.stack([d[:, 0]*c+d[:, 1]*s, -d[:, 0]*s+d[:, 1]*c, d[:, 2]], 1); g = self.gate.clamp(max=self.K)
        o = [turn(V), rl*2, x, c[:, None], s[:, None], self.hist.flatten(1), self.blind[:, None].clamp(max=2), (g[:, None] == torch.arange(self.K+1)).float()]
        for q in (g, (g+1).clamp(max=self.K+1)): o += [turn(self.tm[q]-x), turn(self.tn[q]), self.th[q][:, None]]
        return torch.cat(o, 1)
    def near_tube(self, p):  # p: n x 3; to the tubes' skin
        w = p[:, None]-self.A; t = ((w*self.E).sum(-1)/self.EE).clamp(0, 1); return ((w-self.E*t[..., None]).norm(dim=-1)-self.TR).min(1).values
    def inside(self, p, j):
        d = p-self.mid[j]; a, b = (d*self.u[j]).sum(-1), (d*self.v[j]).sum(-1); U, W = self.cu[j], self.cv[j]; U2, W2 = U.roll(-1, 1), W.roll(-1, 1)
        q = (U2-U)*(b[:, None]-W)-(W2-W)*(a[:, None]-U); return (q > 0).all(1) | (q < 0).all(1)
    def step(self, act, radius=.075):
        """act: n x 4 in -1..1: roll, lean, turn, climb. radius: of the drone, with some room to spare (it is about .055)"""
        act = act.clamp(-1, 1); n, dt = self.n, self.CTRL/self.SUB; self.hist = torch.cat([act[:, None], self.hist[:, :-1]], 1)
        near = torch.full((n,), 9.); crash = torch.zeros(n, dtype=torch.bool); passed = crash.clone(); wrong = crash.clone(); vis = 0
        for k in range(self.SUB):
            t = (k+1)*dt; i = torch.ceil((self.late-t)/self.CTRL).long().clamp(0, 2); a = self.hist[torch.arange(n), i]
            want = a[:, :2]*self.LEAN*self.gain[:, None]+self.off; kk = self.kang[:, None]
            self.rate[:, :2] += (kk*(want-self.ang[:, :2])-self.rate[:, :2])*dt/.03; self.rate[:, 2] += (a[:, 2]*self.YAW*.92-self.rate[:, 2])*dt/.04
            self.ang = self.ang+self.rate*dt
            self.motor += (1+.45*a[:, 3]-self.motor)*dt/.04
            up = G*(self.motor*self.hov*(1-self.sag*self.age)).clamp(min=0)**1.25; self.wind = self.wind*(1-dt/.8)+self.N(n, 3)*self.gust[:, None]*1.3*math.sqrt(dt)
            R = rot(*self.ang.unbind(1)); vb = (R*self.V[:, :, None]).sum(1); acc = -R[:, :, 2]*up[:, None]+self.wind-(R*(vb*self.kdrag)[:, None]).sum(2); acc[:, 2] += G
            x0 = self.x; self.V = self.V+acc*dt; self.x = x0+self.V*dt
            if k % 2: near = torch.minimum(near, self.near_tube(self.x))
            j = self.gj[self.gate.clamp(max=self.K-1)]; nn = self.nrm[j]; d0, d1 = ((x0-self.mid[j])*nn).sum(1), ((self.x-self.mid[j])*nn).sum(1); hit = (d0 < 0) != (d1 < 0)
            if hit.any():
                w = self.gw[self.gate.clamp(max=self.K-1)]; ins = hit & self.inside(self.x, j) & (self.gate < self.K); ok = ins & ((d1 > d0) == (w > 0)) & ~passed
                wrong |= ins & ~ok & ~passed; passed |= ok; self.gate = self.gate+ok.long()
        self.age += self.CTRL
        lo, hi = torch.tensor([b[0] for b in self.BOX]), torch.tensor([b[1] for b in self.BOX]); wall = torch.minimum(self.x-lo, hi-self.x).min(1).values
        crash = (near < radius) | (wall < radius) | (self.ang[:, :2].abs().max(1).values > 1.3)
        # progress along the drawn path: only a guide, how far to the side does not matter much; never past a loop not yet flown through
        d = (self.x[:, None]-self.pts).norm(dim=-1); ds = self.ps-self.s[:, None]; d = d+torch.where((ds < -.3) | (ds > .7) | (self.ps > self.gs[self.gate.clamp(max=self.K)][:, None]), 99., 0.)
        m, i = d.min(1); s1 = torch.where(m < 1.2, self.ps[i], self.s); s1 = torch.where(passed, torch.maximum(s1, self.gs[(self.gate-1).clamp(min=0)]), s1); prog = s1-self.s; self.s = s1
        done = (self.gate == self.K) & ((self.x-self.pts[-1]).norm(dim=1) < .3) & ~crash; late = self.age > self.max_t
        self.look()
        r = 1.0*prog + 1.*passed.float() - .02 - 3.*crash.float() - 1.*wrong.float() + 3.*done.float() - .15*((radius+.05-near).clamp(0, .05)/.05) - .1*((radius+.1-wall).clamp(0, .1)/.1) - .004*((act-self.hist[:, 1])**2).sum(1) - .01*(self.blind > .4).float()
        info = dict(crash=crash, done=done, late=late, time=self.age.clone(), speed=self.V.norm(dim=1), near=near, gate=self.gate.clone(), tube=near < radius)
        self.old = torch.cat([self.seen()[:, None], self.old[:, :-1]], 1); end = crash | done | late
        return r, end, info
    def look(self):  # is a whole loop's middle in the picture? then the place is known to 2 cm; else it wanders off
        R = rot(*self.ang.unbind(1)); t = math.radians(15); f = R[:, :, 0]*math.cos(t)-R[:, :, 2]*math.sin(t); d = self.mid-self.x[:, None]; r = d.norm(dim=-1)
        see = ((d*f[:, None]).sum(-1)/r > math.cos(math.radians(45))) & (r > .45) & (r < 3.5) & (((d/r[..., None])*self.nrm).sum(-1).abs() > .3); see = see.any(1) & (self.rate[:, 2].abs() < math.radians(260)) & (self.U(self.n, 0, 1) > .05)
        start = ~see & (self.blind == 0); q = self.N(self.n, 4)*torch.tensor([.25, .25, .1, .03])*self.hard
        self.drift = torch.where(see[:, None], self.N(self.n, 4)*torch.tensor([.08, .08, .08, 0.]), torch.where(start[:, None], q, self.drift))
        self.err = torch.where(see[:, None], self.err*.5+self.N(self.n, 4)*torch.tensor([.013, .013, .013, .013]), self.err+self.drift*self.CTRL); self.blind = torch.where(see, torch.zeros(self.n), self.blind+self.CTRL)
