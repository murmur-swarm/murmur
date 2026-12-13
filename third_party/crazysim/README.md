# CrazySim modifications used by Murmur

Murmur's firmware-in-the-loop runs (`sim/crazysim/run_swarm.py`) need a CrazySim
build with the changes below. CrazySim and its submodules are third-party open-source
projects, so only the changes are stored here, as `git am` patches, not full copies.

| Folder | Upstream repository | Base commit | Patches |
|---|---|---|---|
| `crazysim/` | https://github.com/gtfactslab/CrazySim | `3ec8b55` | 3 (submodule pointer bumps only, kept for the record) |
| `crazyflie-firmware/` | https://github.com/llanesc/crazyflie-firmware (CrazySim submodule) | `aa6571d` | 5: lockstep tick, device channel and out-of-tree sources, SITL barometer, cf2 build fix, stabilizer wake-time type (64-bit TickType_t in SITL; without it lockstep can hang at step 1) |
| `crazyflie-simulation/` | `crazyflie-firmware/tools/crazyflie-simulation` submodule | `89d8cf7` | 3: lockstep, seed, fast mode, trajectory log; plugin interface and device channel; `--no-pose` and `--baro-offset` |

Exact base hashes are in each folder's `BASE_COMMIT`. The original local branches were
`murmur/lockstep` and `murmur/devices`; the patched tips are firmware `c1cf0c5`,
simulation `769ca85` and CrazySim `1255f34`.

## Rebuilding

```bash
git clone --recursive https://github.com/gtfactslab/CrazySim.git
cd CrazySim && git checkout 3ec8b55 && git submodule update --init --recursive

cd crazyflie-firmware
git checkout -b murmur/devices aa6571d
git am /path/to/murmur/third_party/crazysim/crazyflie-firmware/*.patch
# do not run "git submodule update" here: the patched firmware points
# tools/crazyflie-simulation at the old local tip, which is not upstream

cd tools/crazyflie-simulation
git checkout -b murmur/devices 89d8cf7
git am /path/to/murmur/third_party/crazysim/crazyflie-simulation/*.patch
```

Then build the SITL firmware as described in CrazySim's README and in this repo's docs.
A script that does all of this (and a lockstep self-test) is `setup_crazysim.sh` in
the companion baseline repository (srv-baseline). On Ubuntu the firmware build needs `python` (`python-is-python3`).
