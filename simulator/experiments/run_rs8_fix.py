"""RS8 drop-out grid with the member timeout (runtime.member_timeout_s).

RS8 (Oct 29 campaign): drone 2's radio goes off for good at 40 s of a 120 s
run, known start. With fixed membership it failed in 0/360 runs (the silent
drone's drifting estimate dominated the common-rotation generator). This
reruns the grid with member_timeout_s (default 1 s), plus a control without
drop-out (option on) to show the option costs nothing when everyone stays:

    cells      ring:6 / ring:8 / ring:10  x  spacing 3 m / 1.2 m  x  silent / lands
               30 seeds each (360 runs)
    controls   the same structures and spacings without drop-out, 10 seeds (60 runs)

Jobs of 5 seeds run in parallel (one process each, OMP_NUM_THREADS=1); a job
whose output file already has all its seeds is skipped, so the script can be
restarted after an interruption. Output layout as the Oct 29 campaign:
<out>/RS8/<cell>__s<a>-<b>.jsonl, summarised by summarize_add1029.py into
<out>/summary.md (+ .json).

    python -m simulator.experiments.run_rs8_fix --out results/rs8_fix [--jobs N] [--timeout 1.0]
        [--seeds 30] [--control-seeds 10] [--structures ring:6,ring:8,ring:10] [--spacings 3,1.2]
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed


def jobs_for(args) -> list[tuple[str, list[str], str, int, int]]:
    jobs = []
    for st in args.structures.split(','):
        for sp in args.spacings.split(','):
            base = f"{st.replace(':', '')}_{sp.replace('.', 'p')}m"
            cells = [(f"{base}_{mode}", ['--dropout', '2@40', '--dropout-mode', mode], args.seeds)
                     for mode in ('silent', 'lands')]
            cells.append((f"{base}_none", [], args.control_seeds))
            for cell, extra, nseeds in cells:
                for a in range(1, nseeds + 1, 5):
                    b = min(a + 4, nseeds)
                    path = os.path.join(args.out, 'RS8', f'{cell}__s{a}-{b}.jsonl')
                    cmd = [sys.executable, '-m', 'simulator.experiments.random_start', '--tag', 'RS8',
                           '--structure', st, '--spacing', sp, '--seeds', f'{a}-{b}', '--duration', '120',
                           '--fixed-start', '--out', path, *extra, f'member_timeout_s={args.timeout}']
                    jobs.append((cell, cmd, path, a, b))
    return jobs


def done_seeds(path: str) -> set[int]:
    if not os.path.exists(path):
        return set()
    seeds = set()
    for line in open(path, encoding='utf-8'):
        try:
            seeds.add(int(json.loads(line)['seed']))
        except (ValueError, KeyError):
            pass
    return seeds


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='results/rs8_fix')
    ap.add_argument('--jobs', type=int, default=os.cpu_count() or 2)
    ap.add_argument('--timeout', type=float, default=1.0, help='member_timeout_s')
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--control-seeds', type=int, default=10)
    ap.add_argument('--structures', default='ring:6,ring:8,ring:10')
    ap.add_argument('--spacings', default='3,1.2')
    args = ap.parse_args()
    os.makedirs(os.path.join(args.out, 'RS8'), exist_ok=True)
    todo = []
    for cell, cmd, path, a, b in jobs_for(args):
        have = done_seeds(path)
        if set(range(a, b + 1)) <= have:
            continue
        if have and os.path.exists(path):
            os.replace(path, path + '.partial')        # a broken job reruns from scratch
        todo.append((cell, cmd, path))
    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    print(f'{len(todo)} jobs to run on {args.jobs} workers', flush=True)
    t0 = time.time()

    def run(job):
        cell, cmd, path = job
        r = subprocess.run(cmd, env=env, capture_output=True, text=True)
        return cell, path, r.returncode, r.stderr[-400:]

    n_done = 0
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for fut in as_completed([pool.submit(run, j) for j in todo]):
            cell, path, rc, err = fut.result()
            n_done += 1
            conv = sum(bool(json.loads(l).get('converged')) for l in open(path)) if os.path.exists(path) else 0
            seeds = len(done_seeds(path))
            print(f'[{n_done}/{len(todo)} {time.time() - t0:.0f}s] {os.path.basename(path)}: '
                  f'{conv}/{seeds} converged' + (f' rc={rc} {err}' if rc else ''), flush=True)
    summary = os.path.join(args.out, 'summary.md')
    subprocess.run([sys.executable, '-m', 'simulator.experiments.summarize_add1029', args.out, summary],
                   stdout=subprocess.DEVNULL)
    print('summary:', summary)
    return 0


if __name__ == '__main__':
    sys.exit(main())
