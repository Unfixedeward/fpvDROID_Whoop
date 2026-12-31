"""The overnight run: a fast and a slow pilot for each course, side by side, on two processor cores each. python night.py course.json course2.json --hours 9
Simulator only. Writes runs/<name>/log.txt, last.pt and best.pt; started again, it goes on where it stopped. A file named STOP beside this one ends it."""
import argparse, os, subprocess, sys, time
a = argparse.ArgumentParser(); a.add_argument('course', nargs='+'); a.add_argument('--hours', type=float, default=9); a = a.parse_args(); here = os.path.dirname(os.path.abspath(__file__))
KIND = dict(fast=['--margin', '.08', '--rough', '1.2'], slow=['--margin', '.085', '--rough', '1.2', '--speed', '1.2'])
RUNS = {f'{os.path.splitext(os.path.basename(c))[0]}-{k}': [os.path.abspath(c), *v] for c in a.course for k, v in KIND.items()}
end = time.time()+a.hours*3600; stop = os.path.join(here, 'STOP'); low = dict(creationflags=0x4000) if os.name == 'nt' else {}  # 0x4000: below normal priority
def begin(k):
    out = os.path.join(here, 'runs', k); os.makedirs(out, exist_ok=True)
    return subprocess.Popen([sys.executable, os.path.join(here, 'train.py'), RUNS[k][0], '--out', out, '--threads', '2', '--seed', str(len(k)), '--hours', str(max(end-time.time(), 0)/3600), *RUNS[k][1:]], cwd=here, stdout=subprocess.DEVNULL, stderr=open(os.path.join(out, 'errors.txt'), 'a'), **low)
P = {k: begin(k) for k in RUNS}; again = {k: 0 for k in RUNS}
while time.time() < end+120 and any(p.poll() is None for p in P.values()):
    time.sleep(5)
    if os.path.exists(stop):
        for k in RUNS: open(os.path.join(here, 'runs', k, 'STOP'), 'w').close()
    for k, p in P.items():
        if p.poll() not in (None, 0) and again[k] < 5 and time.time() < end-60: again[k] += 1; P[k] = begin(k)
