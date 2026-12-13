#!/usr/bin/env python3
"""Worst-case stack depth from GCC -fcallgraph-info=su (.ci, VCG) files.
usage: stack_depth.py BUILD_DIR ROOT_FUNC...
Static frames only; recursion and calls into libraries without .ci (newlib,
libm) are reported, not counted. Indirect calls are not followed."""
import re, sys, os
from collections import defaultdict
frames, names, edges = {}, defaultdict(set), defaultdict(set)
nodes_re = re.compile(r'node:\s*\{\s*title:\s*"([^"]+)"\s*label:\s*"([^"]*)"')
edge_re = re.compile(r'edge:\s*\{\s*sourcename:\s*"([^"]+)"\s*targetname:\s*"([^"]+)"')
for d, _, fs in os.walk(sys.argv[1]):
    for f in fs:
        if not f.endswith('.ci'):
            continue
        t = open(os.path.join(d, f), errors='replace').read()
        for title, label in nodes_re.findall(t):
            m = re.search(r'(\d+) bytes \((\w+)', label)
            if m:
                frames[title] = (int(m.group(1)), m.group(2))
            names[title.split(':')[-1]].add(title)
        for a, b in edge_re.findall(t):
            edges[a].add(b)
def resolve(t):
    if t in frames:
        return t
    cands = [x for x in names.get(t.split(':')[-1], ()) if x in frames]
    return cands[0] if len(cands) == 1 else t
memo, unknown = {}, set()
def depth(n, stack=()):
    n = resolve(n)
    if n in stack:
        unknown.add('recursion:' + n); return 0, [n]
    if n in memo:
        return memo[n]
    own = frames.get(n, (0, ''))[0]
    if n not in frames:
        unknown.add(n.split(':')[-1])
    best, path = 0, []
    for c in edges.get(n, ()):
        d, p = depth(c, stack + (n,))
        if d > best:
            best, path = d, p
    memo[n] = (own + best, [n] + path)
    return memo[n]
for root in sys.argv[2:]:
    unknown.clear()
    cands = [t for t in names.get(root, ()) if t in frames] or [root]
    d, p = depth(cands[0])
    print(f"{root}: worst static path {d} bytes")
    for x in p:
        print(f"    {frames.get(x,(0,''))[0]:5d} {frames.get(x,(0,''))[1]:8s} {x}")
    print("    not counted (no .ci / recursion):", ", ".join(sorted(unknown)[:25]))
