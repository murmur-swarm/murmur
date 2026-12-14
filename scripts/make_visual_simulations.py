#!/usr/bin/env python3
"""Build Murmur's visual simulations: self-explaining interactive 3-D replays in
docs/simulations/, from both simulators.

* Python simulator (P1-P7) and follow-the-leader (L1-L3, replay_leader.py): one run each with the paper preset
  (simulator/experiments/campaign.py, PRESETS["paper"]), recorded by
  simulator/experiments/replay_export.py.
* Drone simulator (C1-C4): CrazySim with the real Crazyflie firmware on every
  drone (sim/crazysim/run_swarm.py, IMU + barometer + UWB only), converted by
  sim/crazysim/replay_crazysim.py. Needs the CrazySim build
  (srv-baseline/setup_crazysim.sh or sim/crazysim/build_cf2_swarm.sh) and
  CF2_SWARM_BIN pointing at its cf2.

Every page is self-contained (open it in a browser, no server) and narrates
the run: a caption box explains what happens at each stage. The index page
docs/simulations/index.html links them all.

Usage (from the repository root):
    python scripts/make_visual_simulations.py                 # everything
    python scripts/make_visual_simulations.py P1 P4           # some scenarios
    python scripts/make_visual_simulations.py --python-only --jobs 2
    python scripts/make_visual_simulations.py C2 --crazysim-runs /tmp/csruns   # reuse a flight
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "simulations"
CRAZYSIM = ROOT / "sim" / "crazysim"

# Common narration -----------------------------------------------------------
HOW = ("No drone has a position source. Every UWB cycle each pair of drones measures its "
       "distance (double-sided two-way ranging), and the drones broadcast these ranges and their "
       "IMU accelerations. Every drone runs an identical copy of one swarm-wide EKF on the same data, "
       "so all copies agree on the relative positions.")
DITHER = ("Each drone flies a small known circle (5 cm dither). Without it, a rotation of the whole "
          "formation would be invisible to distance measurements; with it, the estimate stays aligned.")
DRIFT = ("There is no absolute reference, so the formation as a whole drifts slowly. "
         "The view follows the swarm; what is controlled is the shape.")
EST = ("Coloured × = where drone 1 (white ring) believes each drone is. Most of the offset is a "
       "common rotation of the whole estimate by a few degrees: it changes no distance, so the "
       "shape is still controlled to centimetres.")

# Python simulator scenarios ------------------------------------------------
# id, file stem, title, description, replay_export arguments, story [(t, text)]
PYTHON = [
    ("P1", "p1_ring6_hold", "Converge and hold: 6 drones, 3-m ring",
     "Six drones start from a perturbed ring and converge to the target shape using UWB "
     "ranges and shared IMU data only. Drone 1's estimate is shown.",
     ["--structure", "ring:6", "--duration", "60", "--events", "--show", "est"],
     [(0, "Six drones start about 30 cm away from a 3-m hexagon (dashed circles = target places). " + HOW),
      (8, "The formation error (top left) falls from tens of centimetres to a few. " + EST),
      (20, DITHER),
      (40, "Steady state: the shape is held to a few centimetres. " + DRIFT)]),
    ("P2", "p2_ring10_swap", "Swap places: 10 drones, 3-m ring",
     "Ten drones hold a ring; at 20 s drones 1 and 6 exchange places across the formation "
     "while collision avoidance keeps the pairs apart.",
     ["--structure", "ring:10", "--duration", "100", "--events", "20:swap:1,6"],
     [(0, "Ten drones converge to a 3-m decagon. " + HOW),
      (20, "New target: drones 1 and 6, on opposite sides, exchange places. They cross the formation on paths chosen "
           "by the distance controller, using only estimated relative positions."),
      (24, "Collision avoidance acts on the estimated distances with a margin for their uncertainty. "
           "Dashed rings of radius d_s/2 turn orange when two drones come within the safety distance."),
      (55, "The swap is complete and the ring is restored around the new assignment. " + DRIFT)]),
    ("P3", "p3_ring12_shrink", "Shrink: 12 drones, ring from 3 m to 1.5 m",
     "Twelve drones (the largest swarm in the study) hold a ring; at 20 s the target "
     "shrinks to half its size.",
     ["--structure", "ring:12", "--duration", "100", "--events", "20:shrink:0.5"],
     [(0, "Twelve drones, the largest swarm in the study, converge to a 3-m ring. One UWB cycle "
          "now ranges all 66 pairs, so each estimate update takes longer than with 6 drones. " + HOW),
      (20, "New target: the same ring at half the size (1.5 m between neighbours). Every drone "
           "moves inward at once."),
      (35, "The smaller ring is held. Neighbours are now 1.5 m apart, still outside the safety distance. "
           + DRIFT)]),
    ("P4", "p4_layers8_shrink", "3-D formation: 8 drones in two layers, shrink",
     "A three-dimensional formation of two staggered layers converges and, at 30 s, shrinks "
     "to half its size. Drone 1's estimate is shown.",
     ["--structure", "layers:8", "--duration", "80", "--events", "30:shrink:0.5", "--show", "est"],
     [(0, "Eight drones in two staggered layers. Horizontal geometry comes from UWB ranges; relative "
          "heights also use each drone's barometer, shared like the IMU data. " + HOW),
      (12, EST + " Drag to rotate the view, or use Side view."),
      (30, "The whole 3-D formation shrinks to half its size: every drone moves inward and the layers "
           "close up, keeping the shape."),
      (45, "Holding the smaller 3-D formation. " + DRIFT)]),
    ("P5", "p5_ring6_loss10", "Lossy radio: 6 drones, 10 % of UWB frames lost",
     "The convergence scenario with one UWB frame in ten lost at random. The success ratio "
     "in the panel counts the rangings that completed.",
     ["--structure", "ring:6", "--duration", "60", "--events", "--set", "ranging_frame_loss=0.1",
      "--show", "links"],
     [(0, "The same six drones, but every UWB frame (beacon, poll, response, final, report) is lost with "
          "probability 10 %. A ranging needs several frames, so far fewer than 90 % of the rangings complete."),
      (5, "Blue lines = ranges that reached drone 1's filter in this frame. Missing lines are lost "
          "rangings. The filter predicts through the gaps with the shared IMU data."),
      (30, "Loss slows convergence and raises the steady error. In the study, the firmware model "
           "is more sensitive to loss than the schedule alone: at 10 % its error stays above 5 cm.")]),
    ("P6", "p6_ring8_dropout", "Member drop-out: drone 3's radio goes silent",
     "Eight drones hold a ring; at 30 s drone 3 stops transmitting and flies on blind. The others "
     "remove it from their filters after a 1-s timeout and keep their formation.",
     ["--structure", "ring:8", "--duration", "90", "--events", "--silence", "3@30",
      "--set", "member_timeout_s=1.0"],
     [(0, "Eight drones converge to a 3-m ring. " + HOW),
      (30, "Drone 3's radio goes silent (grey, dashed red ring). It no longer ranges or reports, "
           "and it keeps flying on its last commands without any feedback."),
      (31, "After the 1-s member timeout the other seven drop drone 3 from their swarm filters. "
           "From here the formation error is computed over the remaining drones."),
      (45, "The remaining seven keep their shape. The silent drone drifts away. It is no longer "
           "tracked, so the others cannot avoid it either: a drone that loses its radio must land.")]),
    ("P7", "p7_ring6_swap_1p2m", "Tight swap: 6 drones at 1.2 m",
     "A swap in a tight 1.2-m ring, where the crossing drones must pass inside the safety "
     "distance of their neighbours. Drone bodies are drawn to scale.",
     ["--structure", "ring:6", "--spacing", "1.2", "--duration", "60", "--events", "15:swap:1,4",
      "--show", "body"],
     [(0, "Six drones in a tight 1.2-m ring. White circles are the drone bodies to scale. " + HOW),
      (15, "Drones 1 and 4, on opposite sides, exchange places through the middle of the formation."),
      (17, "Collision avoidance pushes the crossing pair apart (and sideways) when their estimated "
           "distance, minus an uncertainty margin, comes inside the safety distance."),
      (35, "Swap complete without contact. " + DRIFT)]),
]

# Follow-the-leader scenarios (Python simulator, simulator/experiments/leader_follow.py) --------
GNSS = ("Only drone 1 has GNSS (position error of about 0.5 m that wanders over tens of seconds). "
        "Its path tracker is added to its formation command; the other drones have no GNSS and "
        "follow through the formation controller, using UWB and IMU only.")
# id, file stem, title, description, replay_leader arguments, story
LEADER = [
    ("L1", "l1_leader_ring6_1mps", "Follow the leader: 6 drones, leader at 1 m/s",
     "Drone 1 has GNSS and flies a 20-m leg, a 90-degree turn and another 20-m leg at 1 m/s; "
     "the other five follow with UWB and IMU only and keep the ring.",
     ["--structure", "ring:6", "--speed", "1.0", "--seed", "1"],
     [(0, "Six drones converge to a 3-m ring while the leader (gold ring) hovers. " + GNSS),
      (30, "The leader starts along its path (dashed gold line). The followers are pulled along "
           "only because their distances to the leader and to each other are controlled."),
      (51, "The turn: the whole formation turns with the leader, keeping its shape. While the swarm "
           "accelerates, the formation error rises to several centimetres."),
      (82, "The leader stops at the end of the path and the formation settles again. Without the leader, "
           "the same formation drifts tens of metres in two minutes (see L3).")]),
    ("L2", "l2_leader_ring10_0p5mps", "Follow the leader: 10 drones, leader at 0.5 m/s",
     "A ten-drone ring follows the GNSS leader along the same path at 0.5 m/s.",
     ["--structure", "ring:10", "--speed", "0.5", "--seed", "1"],
     [(0, "Ten drones form a 3-m ring around the hovering leader. " + GNSS),
      (30, "The leader moves off at 0.5 m/s. The other nine follow with no position source of their own."),
      (71, "The turn, then the second leg. Larger swarms respond more slowly, so the shape error while moving is a little "
           "higher than with six drones."),
      (130, "Leader stopped; the ring settles at its end of the path.")]),
    ("L3", "l3_no_leader_ring6_drift", "No leader: the formation drifts",
     "The control case: six drones hold a ring with no GNSS at all. The shape is held to "
     "centimetres, but the whole formation drifts away from where it started.",
     ["--structure", "ring:6", "--mode", "none", "--seed", "2"],
     [(0, "Six drones, no GNSS on any of them. The grey × marks where the formation started. " + HOW),
      (20, "The shape is held to a few centimetres, but nothing ties the formation to the ground: "
           "small common errors in the shared velocity estimate move the whole ring."),
      (60, "Watch 'Formation drift from start' in the panel grow. A single GNSS leader (L1, L2) "
           "is enough to anchor and steer the whole swarm.")]),
]

# Drone simulator (CrazySim + Crazyflie firmware) scenarios -------------------
FIRMWARE = ("Each drone runs the real Crazyflie firmware with Murmur's UWB deck driver and swarm "
            "application, in MuJoCo physics. Sensors: IMU, barometer and the simulated UWB radio only.")
CRAZY = [
    ("C1", "c1_crazysim_n6_hold", "Take-off and hold: 6 Crazyflies, 3-m ring",
     "Six simulated Crazyflies take off from the ground and form a 3-m hexagon, GNSS-denied.",
     dict(n=6, spacing=3, seconds=60), ["--show", "est"],
     [(0, "Six Crazyflies on the ground. " + FIRMWARE),
      (1, "Take-off on the barometer: the drones climb to 0.5 m. UWB ranging and the swarm filter "
          "start at once, before any formation control."),
      (6, "Murmur's formation controller takes over (roll and pitch setpoints from the estimated "
          "relative positions). " + EST),
      (25, "Holding the hexagon to a few centimetres. " + DRIFT)]),
    ("C2", "c2_crazysim_n10_swap", "Swap places: 10 Crazyflies",
     "Ten simulated Crazyflies hold a 3-m ring; at 30 s neighbours 1 and 2 exchange places.",
     dict(n=10, spacing=3, seconds=100, scenario="swap", switch=30), [],
     [(0, "Ten Crazyflies take off and form a 3-m decagon. " + FIRMWARE),
      (6, "Formation control starts. Every pair is ranged once per UWB cycle."),
      (30, "Neighbours 1 and 2 exchange places, passing each other; the firmware's collision avoidance works on the "
           "estimated distances."),
      (65, "The ring is restored around the new assignment. " + DRIFT)]),
    ("C3", "c3_crazysim_n12_shrink", "Shrink: 12 Crazyflies, 3 m to 1.5 m",
     "Twelve simulated Crazyflies hold a ring and shrink it to half its size at 30 s.",
     dict(n=12, spacing=3, seconds=100, scenario="shrink", param=0.5, switch=30), [],
     [(0, "Twelve Crazyflies take off. " + FIRMWARE + " This size runs only in the simulator "
          "build: the flight controller's memory holds the filter for up to 10 drones."),
      (6, "Formation control starts: a 3-m ring of 12."),
      (30, "New target: the same ring at half the size."),
      (60, "Holding the 1.5-m ring. " + DRIFT)]),
    ("C4", "c4_crazysim_layers6_shrink", "3-D: 6 Crazyflies in two layers",
     "Six simulated Crazyflies form a two-layer 3-D formation and shrink it at 40 s.",
     dict(structure="layers", n=6, spacing=3, start=10, seconds=70, scenario="shrink", param=0.6,
          switch=40), ["--show", "est"],
     [(0, "Six Crazyflies take off to two different heights. " + FIRMWARE),
      (10, "3-D formation control starts. Relative heights come from the barometers, shared over UWB; "
           "horizontal geometry from the ranges. Use Side view to see the layers."),
      (40, "The 3-D formation shrinks to 60 % of its size."),
      (55, "Holding the smaller 3-D formation. " + DRIFT)]),
]


def story_args(story) -> list[str]:
    out = []
    for t, text in story:
        out += ["--story", f"{t:g}|{text}"]
    return out


def page_stats(page: Path) -> dict:
    text = page.read_text(encoding="utf-8")
    data = json.loads(text.split("const DATA = ", 1)[1].split(";\n</script>", 1)[0])
    meta, frames = data["meta"], data["frames"]
    last = frames[int(0.8 * len(frames)):]
    rms = sorted(f["rms"] for f in last)[len(last) // 2]
    return dict(n=meta["n"], duration=frames[-1]["t"], rms_cm=round(100 * rms, 1),
                min_sep=meta["min_sep"], collisions=meta["collisions"], cycle_ms=meta.get("cycle_ms"))


def run_python(sc, seed: int) -> dict:
    sid, stem, title, _, extra, story = sc
    page = OUT / f"{stem}.html"
    cmd = [sys.executable, "-m", "simulator.experiments.replay_export", "--preset", "paper",
           "--lang", "en", "--seed", str(seed), "--title", f"{sid}: {title}",
           "--out", str(page), *extra, *story_args(story)]
    started = time.perf_counter()
    log = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if log.returncode:
        raise RuntimeError(f"{sid} failed:\n{log.stderr[-2000:]}")
    print(f"{sid}: {page.name} in {time.perf_counter() - started:.0f} s", flush=True)
    return dict(id=sid, file=page.name, title=title, seed=seed, sim="python", **page_stats(page))


def run_leader(sc) -> dict:
    sid, stem, title, _, extra, story = sc
    page = OUT / f"{stem}.html"
    cmd = [sys.executable, "-m", "simulator.experiments.replay_leader", "--title", f"{sid}: {title}",
           "--out", str(page), *extra, *story_args(story)]
    started = time.perf_counter()
    log = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if log.returncode:
        raise RuntimeError(f"{sid} failed:\n{log.stderr[-2000:]}")
    seed = int(extra[extra.index("--seed") + 1])
    print(f"{sid}: {page.name} in {time.perf_counter() - started:.0f} s", flush=True)
    return dict(id=sid, file=page.name, title=title, seed=seed, sim="leader", **page_stats(page))


def run_crazysim(sc, seed: int, runs: Path, reuse: bool) -> dict:
    sid, stem, title, _, spec, extra, story = sc
    flags = []
    for key, value in spec.items():
        flags += [f"--{key}", str(value)]
    flags += ["--seed", str(seed)]
    tag = stem
    run_dir = runs / tag
    started = time.perf_counter()
    if not (reuse and (run_dir / "traj.csv").exists()):
        subprocess.run([sys.executable, "run_swarm.py", "--out", str(runs), "--tag", tag, *flags],
                       cwd=CRAZYSIM, check=True)
    conv = []
    for key, value in spec.items():
        if key != "seconds":
            conv += [f"--{key}", str(value)]
    page = OUT / f"{stem}.html"
    subprocess.run([sys.executable, "replay_crazysim.py", str(run_dir), *conv, "--seed", str(seed),
                    "--title", f"{sid}: {title}", "--out", str(page), *extra, *story_args(story)],
                   cwd=CRAZYSIM, check=True)
    print(f"{sid}: {page.name} in {time.perf_counter() - started:.0f} s", flush=True)
    return dict(id=sid, file=page.name, title=title, seed=seed, sim="crazysim", **page_stats(page))


TEMPLATE = ROOT / "simulator" / "experiments" / "templates" / "replay_template_en.html"


def rewrap() -> None:
    """Put the data of every existing page into the current template (after a template edit)."""
    template = TEMPLATE.read_text(encoding="utf-8")
    for sc in PYTHON + CRAZY + LEADER:
        page = OUT / f"{sc[1]}.html"
        if not page.exists():
            continue
        data = page.read_text(encoding="utf-8").split("const DATA = ", 1)[1].split(";\n</script>", 1)[0]
        page.write_text(template.replace("/*DATA*/null", data), encoding="utf-8")
        print("rewrapped", page.name)


INDEX = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Murmur — visual simulations</title>
<meta name="claude:search" content="Index of interactive 3-D replays of simulated drone swarms that keep a formation using UWB ranging only. Each card opens a dark-themed replay with a timeline, a narration box and a stats panel. Also: swarm simulation gallery, formation-flight demo.">
<style>
  :root {{ --bg: #0e1116; --panel: #161b22; --line: #2a313c; --text: #e6edf3;
          --muted: #8b949e; --accent: #58a6ff; --good: #3fb950; }}
  body {{ background: var(--bg); color: var(--text); margin: 0;
         font: 14px/1.5 system-ui, "Segoe UI", Arial, sans-serif; }}
  main {{ max-width: 1040px; margin: 0 auto; padding: 32px 20px 60px; }}
  h1 {{ font-size: 22px; margin: 0 0 6px; }} h2 {{ font-size: 16px; margin: 28px 0 4px; }}
  p {{ color: var(--muted); margin: 6px 0; }}
  .grid {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(310px, 1fr)); gap: 12px; }}
  .card {{ background: var(--panel); border: 1px solid var(--line); border-radius: 8px;
          padding: 14px 16px; display: flex; flex-direction: column; gap: 6px; }}
  .card:hover {{ border-color: var(--accent); }}
  .card a {{ color: var(--text); font-weight: 600; text-decoration: none; font-size: 15px; }}
  .card a::before {{ content: attr(data-id); color: var(--accent); margin-right: 8px; }}
  .card a:hover {{ color: var(--accent); }}
  .desc {{ color: var(--text); opacity: .85; }}
  .stats {{ color: var(--muted); font-size: 12px; font-variant-numeric: tabular-nums; margin-top: auto; }}
  .ok {{ color: var(--good); }}
  code {{ color: var(--text); }}
</style></head><body><main>
<h1>Murmur — visual simulations</h1>
<p>Interactive 3-D replays of GNSS-denied drone formations that localize each other with UWB
ranging only. Each page narrates its run in a caption box; drag to rotate, wheel to zoom,
space to play. Pages are self-contained and work offline.</p>
<h2>Drone simulator — CrazySim with the real Crazyflie firmware</h2>
<p>Every drone runs the Crazyflie firmware with Murmur's UWB deck driver and swarm application in
MuJoCo physics, with IMU, barometer and simulated UWB only. The drones take off from the ground.</p>
<div class="grid">{crazysim}</div>
<h2>Follow the leader — one drone with GNSS steers the swarm</h2>
<p>Python simulator, paper preset. Drone 1 alone has GNSS and flies a path; the others follow using
UWB and IMU only. The third run is the control without a leader.</p>
<div class="grid">{leader}</div>
<h2>Python simulator — the study's main campaign model</h2>
<p>Paper preset: firmware timing, physical UWB link model, IMU in reports, 0.5 % frame loss unless
stated. The simulator models relative motion; heights above the ground are for display.</p>
<div class="grid">{python}</div>
<p style="margin-top:24px">Single runs (seed {seed}) chosen to show each behaviour; the statistics over
many seeds are in the paper. Regenerate with <code>python scripts/make_visual_simulations.py</code>.</p>
</main></body></html>
"""
CARD = """<div class="card"><a data-id="{id}" href="{file}">{title}</a>
<div class="desc">{desc}</div>
<div class="stats">N = {n} · {duration:.0f} s · formation error, last 20 %: median
<span class="{cls}">{rms_cm} cm</span> · closest approach {min_sep:.2f} m · contacts {collisions}</div></div>"""


def write_index(seed: int) -> None:
    summary = json.loads((OUT / "summary.json").read_text(encoding="utf-8"))
    desc = {s[0]: s[3] for s in PYTHON + CRAZY + LEADER}
    cards = {"python": [], "crazysim": [], "leader": []}
    order = [s[0] for s in CRAZY + LEADER + PYTHON]
    for r in sorted(summary, key=lambda r: order.index(r["id"]) if r["id"] in order else 99):
        if r["id"] in desc:
            cards[r["sim"]].append(CARD.format(desc=desc[r["id"]], cls="ok" if r["rms_cm"] <= 5 else "",
                                               **r))
    (OUT / "index.html").write_text(INDEX.format(seed=seed, python="\n".join(cards["python"]),
                                                 crazysim="\n".join(cards["crazysim"]),
                                                 leader="\n".join(cards["leader"])),
                                    encoding="utf-8")


LATEX_SCENARIO = {
    "C1": "Take-off and hold, ring", "C2": "Swap of two neighbors, ring", "C3": "Shrink to 0.5, ring",
    "C4": "Two layers, shrink to 0.6", "P1": "Hold, ring", "P2": "Swap across the ring",
    "P3": "Shrink to 0.5, ring", "P4": "Two layers, shrink to 0.5", "P5": "Hold, 10\\% frame loss",
    "P6": "Drop-out: drone 3 silent at 30~s",
    "L1": "GNSS leader at 1~m/s, ring", "L2": "GNSS leader at 0.5~m/s, ring", "L3": "No leader (drift), ring", "P7": "Hold without excitation", "P7": "Swap at 1.2~m spacing",
}


def write_latex(path: Path) -> None:
    """Table of the visual simulations for the paper's supplement (one row per page)."""
    summary = {r["id"]: r for r in json.loads((OUT / "summary.json").read_text(encoding="utf-8"))}
    rows = []
    for sc in CRAZY + PYTHON + LEADER:
        r = summary.get(sc[0])
        if r is None:
            continue
        spacing = "1.2" if sc[0] == "P7" else "3"
        sim = "FIL" if r["sim"] == "crazysim" else "Py"
        rows.append(f"{sc[0]} & {sim} & {LATEX_SCENARIO[sc[0]]} & {r['n']} & {spacing} & "
                    f"{r['duration']:.0f} & {r['rms_cm']:.1f} & {r['min_sep']:.2f} \\\\")
    body = "\n".join(rows)
    path.write_text(
        "% generated by scripts/make_visual_simulations.py --latex in the code repository (do not edit)\n"
        "\\begin{tabular}{@{}llp{2.7cm}rrrrr@{}}\n\\toprule\n"
        "ID & Sim. & Scenario & $N$ & Sp.\\,[m] & $T$\\,[s] & Err.\\,[cm] & $d_{\\min}$\\,[m] \\\\\n\\midrule\n"
        + body + "\n\\bottomrule\n\\end{tabular}\n", encoding="utf-8")
    print("wrote", path)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("ids", nargs="*", help="scenario ids (default: all)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--jobs", type=int, default=2, help="parallel Python runs")
    ap.add_argument("--python-only", action="store_true")
    ap.add_argument("--crazysim-only", action="store_true")
    ap.add_argument("--crazysim-runs", type=Path, default=Path("/tmp/murmur_visual_runs"),
                    help="where CrazySim flights are written (and reused if present)")
    ap.add_argument("--rerun", action="store_true", help="fly CrazySim scenarios again even if present")
    ap.add_argument("--index-only", action="store_true")
    ap.add_argument("--latex", type=Path, default=None,
                    help="write the supplement table (LaTeX tabular) to this file and stop")
    ap.add_argument("--rewrap", action="store_true",
                    help="only re-embed the recorded data of existing pages in the current template")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    results = []
    if args.latex is not None:
        write_latex(args.latex)
        return
    if args.rewrap:
        rewrap()
        return
    if not args.index_only:
        py = [s for s in PYTHON if (not args.ids or s[0] in args.ids) and not args.crazysim_only]
        ld = [s for s in LEADER if (not args.ids or s[0] in args.ids) and not args.crazysim_only]
        cs = [s for s in CRAZY if (not args.ids or s[0] in args.ids) and not args.python_only]
        with ThreadPoolExecutor(args.jobs) as pool:
            results += list(pool.map(lambda s: run_python(s, args.seed), py))
            results += list(pool.map(run_leader, ld))
        for s in cs:      # one at a time: a flight runs N firmware processes plus MuJoCo
            results.append(run_crazysim(s, args.seed, args.crazysim_runs, not args.rerun))
    path = OUT / "summary.json"
    old = {r["id"]: r for r in json.loads(path.read_text())} if path.exists() else {}
    old.update({r["id"]: r for r in results})
    path.write_text(json.dumps([old[k] for k in sorted(old)], indent=1) + "\n", encoding="utf-8")
    write_index(args.seed)
    print(f"wrote {OUT / 'index.html'}")


if __name__ == "__main__":
    main()
