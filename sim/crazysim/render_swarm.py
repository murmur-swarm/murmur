#!/usr/bin/env python3
"""Render a run_swarm.py run to an mp4 (offscreen MuJoCo, same scene and
Crazyflie model as CrazySim, replayed from the run's traj.csv).

Overlays: the UWB ranging mesh (every pair is ranged every cycle), short
trails, a halo per drone (a Crazyflie is 9 cm; formations are metres wide)
and a caption with swarm time and the formation error (as run_swarm.py
scores it, dither removed).

Usage (WSL on the lab PC, GPU via EGL; MUJOCO_GL=osmesa as fallback):
    python3 render_swarm.py RUN_DIR --structure ring --n 12 --spacing 3 \
        --out swarm.mp4 [--start 6] [--switch 20 --scenario shrink --param 0.5]
"""
from __future__ import annotations

import argparse
import math
import os
import re
import subprocess
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_swarm as rs  # noqa: E402

CRAZYSIM = os.environ.get('CRAZYSIM_MUJOCO', os.path.join(
    HERE, '../../../CrazySim/crazyflie-firmware/tools/crazyflie-simulation/simulator_files/mujoco'))
sys.path.insert(0, os.path.abspath(CRAZYSIM))

PALETTE = np.array([
    [0.90, 0.33, 0.25], [0.20, 0.55, 0.85], [0.30, 0.70, 0.35], [0.95, 0.65, 0.15],
    [0.60, 0.40, 0.80], [0.10, 0.70, 0.70], [0.85, 0.40, 0.65], [0.55, 0.55, 0.20],
    [0.40, 0.45, 0.95], [0.95, 0.45, 0.10], [0.25, 0.80, 0.55], [0.75, 0.25, 0.35],
])


def load_traj(run_dir: str, n: int):
    data = np.genfromtxt(os.path.join(run_dir, 'traj.csv'), delimiter=',', names=True)
    ts = np.unique(data['t'])
    pose = np.full((ts.size, n, 7), np.nan)
    idx = np.searchsorted(ts, data['t'])
    ag = data['agent'].astype(int)
    for k, name in enumerate(('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz')):
        pose[idx, ag, k] = data[name]
    ok = ~np.isnan(pose).any(axis=(1, 2))
    return ts[ok], pose[ok]


def swarm_time_origin(run_dir: str) -> float:
    pat = re.compile(r'^MU CYC .* t_ms=(\d+)$')
    for line in open(os.path.join(run_dir, '0', 'out.log')):
        line = line.strip()
        if line.startswith('MU CYC') and ' id=0 ' in f' {line} ':
            m = pat.match(line)
            if m:
                return int(m[1]) / 1000.0
    return 0.5


def build_model(n: int):
    import crazysim as cs
    model_path = os.path.join(os.path.abspath(CRAZYSIM), cs.MODEL_PATHS['cf2x_L250'])
    model = cs._build_spec_multi_safe(model_path, [(0.0, 0.0)] * n, cs.MOTOR_PARAMS['cf2x_L250'])
    return model


def add_line(scene, a, b, rgba, width):
    if scene.ngeom >= scene.maxgeom:
        return
    g = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3), np.zeros(9),
                        np.asarray(rgba, dtype=np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, width, np.asarray(a, float), np.asarray(b, float))
    scene.ngeom += 1


def add_sphere(scene, p, r, rgba):
    if scene.ngeom >= scene.maxgeom:
        return
    g = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([r, r, r]), np.asarray(p, float),
                        np.eye(3).flatten(), np.asarray(rgba, dtype=np.float32))
    scene.ngeom += 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--structure', default='ring', choices=['ring', 'layers'])
    ap.add_argument('--n', type=int, required=True)
    ap.add_argument('--spacing', type=float, default=3.0)
    ap.add_argument('--scenario', default='hold')
    ap.add_argument('--param', type=float, default=0.5)
    ap.add_argument('--switch', type=float, default=20.0)
    ap.add_argument('--start', type=float, default=6.0)
    ap.add_argument('--dither', type=float, default=0.05)
    ap.add_argument('--out', required=True)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--speed', type=float, default=1.0, help='playback speed (2 = twice real time)')
    ap.add_argument('--width', type=int, default=1920)
    ap.add_argument('--height', type=int, default=1080)
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=None)
    ap.add_argument('--title', default='')
    ap.add_argument('--crf', type=int, default=20)
    args = ap.parse_args()

    n = args.n
    ts, pose = load_traj(args.run_dir, n)
    t_sw0 = swarm_time_origin(args.run_dir)
    targets, three_d = rs.structure_targets(args.structure, n, args.spacing)
    targets2 = rs.targets_after(args.scenario, targets, args.param)

    model = build_model(n)
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, args.width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, args.height)
    model.vis.quality.shadowsize = 4096
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=args.height, width=args.width, max_geom=4000)
    # free-joint qpos addresses, one per drone (cf<i>_ prefix)
    qadr = []
    for i in range(n):
        body = model.body(f'cf{i}_drone')
        qadr.append(model.jnt_qposadr[model.body_jntadr[body.id]])

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    t1 = ts[-1] if args.t1 is None else min(args.t1, ts[-1])
    frames = np.arange(args.t0, t1, args.speed / args.fps)

    try:
        from PIL import Image, ImageDraw, ImageFont
        try:
            font = ImageFont.truetype('DejaVuSans.ttf', max(18, args.height // 36))
            small = ImageFont.truetype('DejaVuSans.ttf', max(14, args.height // 50))
        except OSError:
            font = small = ImageFont.load_default()
    except ImportError:
        Image = None

    import shutil
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        import imageio_ffmpeg            # pip install imageio-ffmpeg (bundled binary)
        ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    ff = subprocess.Popen(
        [ffmpeg, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
         '-s', f'{args.width}x{args.height}', '-r', str(args.fps), '-i', '-',
         '-c:v', 'libx264', '-preset', 'veryfast', '-crf', str(args.crf), '-pix_fmt', 'yuv420p',
         '-movflags', '+faststart', args.out], stdin=subprocess.PIPE)

    look = None
    dist = None
    trail_s = 3.0
    iu, ju = np.triu_indices(n, 1)
    title = args.title or (f'Murmur: {n} Crazyflies, GNSS-denied '
                           f'({"3-D two layers" if three_d else "ring"}) - IMU + barometer + UWB ranges only')
    for fi, t in enumerate(frames):
        k = min(int(np.searchsorted(ts, t)), ts.size - 1)
        P = pose[k]
        for i in range(n):
            data.qpos[qadr[i]:qadr[i] + 7] = P[i]
        mujoco.mj_kinematics(model, data)
        centroid = P[:, :3].mean(axis=0)
        spread = float(np.max(np.linalg.norm(P[:, :2] - centroid[:2], axis=1)))
        want_dist = max(2.0, 2.0 * spread + 1.2)
        look = centroid if look is None else 0.97 * look + 0.03 * centroid
        dist = want_dist if dist is None else 0.98 * dist + 0.02 * want_dist
        cam.lookat[:] = look
        cam.distance = dist
        cam.azimuth = 120.0 + 6.0 * t            # slow orbit
        cam.elevation = -28.0
        renderer.update_scene(data, camera=cam)
        scn = renderer.scene
        flying = P[:, 2] > 0.15
        # UWB mesh
        for a, b in zip(iu, ju):
            if flying[a] and flying[b]:
                add_line(scn, P[a, :3], P[b, :3], (0.35, 0.85, 1.0, 0.22), 2.0)
        # trails
        k0 = int(np.searchsorted(ts, t - trail_s))
        step = max(1, (k - k0) // 30)
        for i in range(n):
            c = PALETTE[i % len(PALETTE)]
            pts = pose[k0:k + 1:step, i, :3]
            for s in range(len(pts) - 1):
                alpha = 0.15 + 0.6 * s / max(1, len(pts) - 1)
                add_line(scn, pts[s], pts[s + 1], (*c, alpha), 3.0)
            add_sphere(scn, P[i, :3], 0.12, (*c, 0.35))
            if flying[i]:                      # drop line + floor dot: height cue
                add_line(scn, P[i, :3], (P[i, 0], P[i, 1], 0.002), (*c, 0.25), 1.0)
                add_sphere(scn, (P[i, 0], P[i, 1], 0.0), 0.04, (*c, 0.5))
        img = renderer.render()
        if Image is not None:
            im = Image.fromarray(img)
            dr = ImageDraw.Draw(im)
            tau = t - t_sw0
            sub = f'swarm time {tau:5.1f} s'
            if tau >= args.start:
                rel = P[:, :3].copy()
                if args.dither > 0:
                    kk = np.arange(n, dtype=float)
                    w = 2.0 * np.pi * (0.25 + 0.02 * kk)
                    phi = 2.0 * np.pi * kk / n
                    td = tau - args.start
                    rel[:, 0] -= args.dither * (np.cos(w * td + phi) - np.cos(phi))
                    rel[:, 1] -= args.dither * (np.sin(w * td + phi) - np.sin(phi))
                tg = targets2 if (targets2 is not None and tau >= args.switch) else targets
                rms, _ = rs.formation_errors(rel[None], tg, three_d)
                phase = 'formation' if targets2 is None or tau < args.switch else f'{args.scenario}'
                sub += f'   |   {phase}   |   formation error {100 * float(rms[0]):5.1f} cm'
            else:
                sub += '   |   take-off'
            pad = args.height // 40
            dr.text((pad, pad), title, fill=(255, 255, 255), font=font, stroke_width=2, stroke_fill=(0, 0, 0))
            dr.text((pad, pad + int(1.6 * font.size)), sub, fill=(230, 230, 230), font=small,
                    stroke_width=2, stroke_fill=(0, 0, 0))
            dr.text((pad, args.height - pad - small.size),
                    'CrazySim (MuJoCo) with the real Crazyflie firmware in lockstep; '
                    'cyan lines: UWB ranging pairs', fill=(220, 220, 220), font=small,
                    stroke_width=2, stroke_fill=(0, 0, 0))
            img = np.asarray(im)
        ff.stdin.write(np.ascontiguousarray(img).tobytes())
        if fi % (args.fps * 10) == 0:
            print(f'frame {fi}/{len(frames)} t={t:.1f}', flush=True)
    ff.stdin.close()
    ff.wait()
    renderer.close()
    print(args.out)
    return ff.returncode


if __name__ == '__main__':
    sys.exit(main())
