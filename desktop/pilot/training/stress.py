import sys, torch
from whoop_env import *; from train import *
c = Course(sys.argv[1]); d = torch.load(sys.argv[2], weights_only=True); e = Env(c, 2); net = Pilot(e.nobs, e.nact, priv(e).shape[1]); net.load_state_dict(d['net'])
def go(name, hard=1., f=None, radius=.055, **k):
    R = Env.reset
    def r2(self, i): R(self, i); f and f(self, i)
    Env.reset = r2; m = test(net, c, 1000, seed=5, hard=hard, radius=radius); Env.reset = R; print(f"{name:34s} clean {m['clean']:.1%} time {m['time']} loop {m['loop']:.1%} wall {m['wall']:.1%}")
go('as measured or guessed'); go('all of it 1.5 times as rough', 1.5); go('drone 3 cm wider', radius=.07)
go('commands 50 ms later', f=lambda s, i: s.late.__setitem__(i, s.late[i].add(.045).clamp(max=.149)))
go('hover point 15 % off', f=lambda s, i: s.hov.__setitem__(i, .85)); go('no blind drift', f=lambda s, i: s.__setattr__('hard', 0.))
